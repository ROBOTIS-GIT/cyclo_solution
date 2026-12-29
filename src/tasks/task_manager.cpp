#include "demo_1f/tasks/task_manager.hpp"
#include <algorithm>
#include <stdexcept>
#include <utility>

namespace demo_1f {
TaskManager::TaskManager(rclcpp::Node & node,
    RobotContext & context,
    HandoverMotion & motion,
    std::vector<CupMotionRegistration> cup_motions, InitialPoseMotion * initial_motion,
    HeadCommandPort * head, SideMotionPort * side, ExecutorPort * executor)
    : fault_(node.get_logger()), head_port_(head),
      side_(node, side, SideSlot::Hooks{[this] { return fault_.latched(); },
          [this] { return fault_.code(); },
          [this](const std::string & code, const std::string & detail) { fault_.latch(code, detail); }}),
      executor_(executor), node_(node), context_(context), motion_(motion), initial_motion_(initial_motion),
      cup_motions_(std::move(cup_motions)) {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  const auto action_name =
      node.declare_parameter<std::string>("handover_action", "/handover", descriptor);
  status_publisher_ =
      node.create_publisher<demo_1f::msg::DemoStatus>("~/status", rclcpp::QoS(1).transient_local());
  capture_service_ = node.create_service<std_srvs::srv::Trigger>("~/capture_targets",
      [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
          std_srvs::srv::Trigger::Response::SharedPtr response) {
        std::string reason;
        const auto targets = context_.capture_targets(reason);
        response->success = targets.has_value();
        response->message = targets ? *targets : reason;
      });

  head_ = std::make_unique<HeadDirector>(node, context_, head_port_, [this] { return fault_.latched(); });
  server_ = make_handover_server(action_name, false);
  prepare_server_ = make_handover_server("/prepare_handover", true);
  if (!cup_motions_.empty()) {
    setup_cup_servers();
  }
  demo_ = std::make_unique<DemoRunner>(node, context_, motion_, cup_motions_, initial_motion_, *head_,
      side_, fault_, DemoRunner::Hooks{
          [this](std::string & reason) { return others_busy(reason); },
          [this] { return cup_motion_blocked(); },
          [this](bool pending) { set_start_pending(pending); },
          [this] { return shutting_down(); },
          [this](const std::string & direction, std::string & reason) {
            return start_handover(direction, reason);
          },
          [this](const CupMotion & module) { publish_cup_target(module); },
          [this] { publish_status(); },
          [this] { return feedback_due(); }});
  timer_ = node.create_wall_timer(std::chrono::milliseconds(20), [this]() {
    tick();
  });
  publish_status();
}

void TaskManager::watch_side() {
  // After the demo already ended: no demo stage reports it, so the saved checkpoint is dropped.
  if (side_.watch() && !demo_->active() && !side_.failure->before_motion) demo_->drop_checkpoint();
}

SideCallbacks TaskManager::side_callbacks() {
  return {
      [this](const std::string & sequence, const Step & release) {
        if (side_.port()) side_.port()->prepare_sequence(sequence, release);
      },
      [this](const std::string & sequence, std::string & reason) {
        return side_.start(reason, sequence);
      },
      [this]() {
        watch_side(); // The main executor can also finish the side in this tick.
        const auto outcome = side_.port()->result();
        if (outcome.retryable_before_motion && side_.failure && side_.failure->before_motion) {
          side_.failure.reset();
        }
        return outcome;
      },
      [this]() { side_.cancel(); },
      [this]() { if (side_.port()) side_.port()->discard_prepared(); },
      [this](const std::string & step) { return side_.passed_step(step); },
  };
}

bool TaskManager::start_handover(
    const std::string & direction, std::string & reason, bool prepare_only) {
  return motion_.start(direction, reason, prepare_only, side_callbacks());
}

rclcpp_action::Server<TaskManager::Action>::SharedPtr TaskManager::make_handover_server(
    const std::string & action_name, bool prepare_only) {
  return rclcpp_action::create_server<Action>(
      &node_,
      action_name,
      [this, prepare_only](
          const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> request) {
        std::string reason;
        if (demo_->demo_busy() || side_.active() || shutdown_requested_ || goal_start_pending_ ||
            active_goal_handle_ != nullptr || cup_goal_ != nullptr || cup_motion_blocked() ||
            !motion_.is_ready_to_start(request->direction, reason, prepare_only)) {
          if (reason.empty()) {
            reason = "Task manager is busy or shutting down";
          }
          RCLCPP_WARN(node_.get_logger(), "Rejected handover: %s", reason.c_str());
          if (!active_goal_handle_ && !cup_goal_ && !goal_start_pending_ && !motion_.running()) {
            context_.set_task("REJECTED", request->direction, "NOT_READY", reason);
          }
          return rclcpp_action::GoalResponse::REJECT;
        }
        goal_start_pending_ = true;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<GoalHandle> handle) {
        const bool side_running =
            (motion_.side_return_started() || handover_fallback_return_started_) && side_.active();
        if (handle != active_goal_handle_ || (!motion_.running() && !side_running)) {
          return rclcpp_action::CancelResponse::REJECT;
        }
        motion_.cancel();
        if (side_running) side_.cancel();
        head_->cancel();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this, prepare_only](const std::shared_ptr<GoalHandle> handle) {
        goal_start_pending_ = false;
        std::string reason;
        if (shutdown_requested_ ||
            !start_handover(handle->get_goal()->direction, reason, prepare_only)) {
          auto result = std::make_shared<Action::Result>();
          result->error_code = "NOT_READY";
          result->message = reason.empty() ? "Shutting down" : reason;
          handle->abort(result);
          return;
        }
        head_->command("HANDOVER");
        context_.begin_steps(prepare_only ? StepProgress{} : StepProgress("HANDOVER"));
        demo_->drop_checkpoint(); // Manual motions invalidate a saved automatic checkpoint.
        handover_fallback_return_started_ = false;
        active_goal_handle_ = handle;
        context_.set_task("RUNNING", handle->get_goal()->direction);
        RCLCPP_INFO(node_.get_logger(), "Starting %s", handle->get_goal()->direction.c_str());
      });
}

void TaskManager::request_shutdown() {
  if (shutdown_requested_) {
    return;
  }
  shutdown_requested_ = true;
  demo_->request_stop();
  head_->cancel();
  side_.cancel();
  side_.cancel_deferred_left();
  motion_.cancel();
  for (const auto & module : cup_motions_) {
    module.motion.cancel();
  }
}

bool TaskManager::main_motion_active() const {
  if (!executor_) return false;
  const auto state = executor_->main_result().state;
  return state == ExecutionState::Running || state == ExecutionState::Cancelling;
}

void TaskManager::stop_untracked_motion() {
  // After an unconfirmed side stop, result() reports it and the modules stop following the main
  // operation, which may still move: under a fault, stop it and tick it to its own cancel_timeout.
  if (!fault_.latched() || !main_motion_active() || motion_.running() ||
      (initial_motion_ && initial_motion_->running()) ||
      std::any_of(cup_motions_.begin(), cup_motions_.end(),
          [](const auto & module) { return module.motion.running(); })) {
    return;
  }
  executor_->cancel("CANCELLED", "Fault latched (" + fault_.code() + "): untracked main motion");
  executor_->tick();
}

bool TaskManager::others_busy(std::string & reason) const {
  // The pick backend cannot see this executor's state and never checks the left arm.
  if (executor_ && executor_->result().state == ExecutionState::StopUnconfirmed) {
    reason = "An arm's stop is unconfirmed: inspect the robot, then restart this node";
    return true;
  }
  return goal_start_pending_ || active_goal_handle_ || cup_goal_ || motion_.running() ||
         cup_motion_blocked();
}

bool TaskManager::cup_motion_blocked() const {
  return std::any_of(cup_motions_.begin(), cup_motions_.end(), [](const auto & module) {
    return module.motion.blocks_other_motion();
  });
}

bool TaskManager::can_shutdown() const {
  // A fault does not wait for pick or release requests (remote, unbounded), only for the arms to
  // stop: the executor's cancel_timeout ends each wait as StopUnconfirmed.
  if (fault_.latched() && !demo_->active()) return !side_.active() && !main_motion_active();
  return !demo_->active() && !demo_->unsettled() && !goal_start_pending_ && !active_goal_handle_ &&
         !motion_.running() && !side_.active() &&
         (!initial_motion_ || !initial_motion_->running()) && !cup_goal_ &&
         std::none_of(cup_motions_.begin(), cup_motions_.end(), [](const auto & module) {
           return module.motion.running();
         });
}

void TaskManager::tick() {
  demo_->maintain();
  side_.tick(); // Progresses even when no module runs.
  watch_side();
  if (fault_.latched()) side_.cancel(); // Fault latch: everything stops.
  stop_untracked_motion();
  // Before tick_demo: a waiting stage must not start in the gap between the two returns.
  side_.start_deferred_left(!shutdown_requested_ && !demo_->stopping());
  if (demo_->active()) {
    demo_->tick_demo();
  } else if (cup_goal_) {
    tick_cup_action();

  } else {
    motion_.tick();
  }
  if (active_goal_handle_) tick_handover_action();
  if (elapsed(last_publish_) >= 0.2) {
    publish_status();
    if (active_goal_handle_) {
      const auto state = context_.snapshot();
      auto feedback = std::make_shared<Action::Feedback>();
      feedback->direction = state.direction;
      feedback->phase = state.phase;
      feedback->execution_state = to_string(state.execution.state);
      feedback->holding_state = "UNVERIFIED";
      active_goal_handle_->publish_feedback(feedback);
    }
    last_publish_ = Clock::now();
  }
}

void TaskManager::tick_handover_action() {
  watch_side();
  auto outcome = motion_.result();
  const auto direction = active_goal_handle_->get_goal()->direction;
  const bool cancelling = active_goal_handle_->is_canceling();
  const bool stopping = cancelling || shutdown_requested_;
  bool owns_side = motion_.side_return_started() || handover_fallback_return_started_;
  if (motion_.running()) {
    context_.set_task(outcome.state, direction, outcome.code, outcome.detail);
    return;
  }
  if (outcome.sequence_completed && motion_.continuous_return_enabled() && !owns_side &&
      !stopping) {
    std::string reason;
    owns_side = handover_fallback_return_started_ = side_.start(reason);
    if (!owns_side) {
      outcome.sequence_completed = false;
      outcome.state = "FAILED";
      outcome.code = "SIDE_BEFORE_MOTION";
      outcome.detail = reason;
    }
  }
  if (owns_side && side_.active() && (outcome.sequence_completed || stopping)) {
    context_.set_phase("WAIT_RIGHT_RETURN", outcome.last_completed_step);
    context_.set_task(stopping ? "CANCELLING" : "RUNNING", direction,
        {}, "Waiting for the right arm return");
    return;
  }
  if (owns_side && side_.failure) {
    outcome.sequence_completed = false;
    outcome.state = side_.failure->code == "STOP_UNCONFIRMED" ? "FAULT" : "FAILED";
    outcome.code = side_.failure->code;
    outcome.detail = side_.failure->detail;
    side_.failure.reset();
  } else if (stopping && (owns_side ||
                            (motion_.continuous_return_enabled() && outcome.sequence_completed))) {
    outcome.sequence_completed = false;
    outcome.state = "CANCELLED";
    outcome.code = "CANCELLED";
    outcome.detail = owns_side ? "Right arm return stopped" : "Stopped before right arm return";
  }
  if (outcome.sequence_completed) context_.set_phase("COMPLETE", outcome.last_completed_step);
  context_.set_task(outcome.state, direction, outcome.code, outcome.detail);
  auto result = std::make_shared<Action::Result>();
  result->sequence_completed = outcome.sequence_completed;
  result->handover_confirmed = outcome.handover_confirmed;
  result->error_code = outcome.code;
  result->message = outcome.detail;
  result->last_completed_step = outcome.last_completed_step;
  if (cancelling) {
    active_goal_handle_->canceled(result);
  } else if (outcome.sequence_completed) {
    active_goal_handle_->succeed(result);
  } else {
    active_goal_handle_->abort(result);
  }
  RCLCPP_INFO(node_.get_logger(), "Handover %s: %s", outcome.state.c_str(), outcome.detail.c_str());
  active_goal_handle_.reset();
  publish_status();
}

void TaskManager::publish_status() {
  const auto state = context_.snapshot();
  demo_1f::msg::DemoStatus status;
  status.task_state = state.task_state;
  status.direction = state.direction;
  status.phase = state.phase;
  status.last_completed_step = state.last_completed_step;
  status.execution_state = to_string(state.execution.state);
  status.holding_state = "UNVERIFIED";
  status.error_code = state.error_code;
  status.detail = state.detail;
  status.next_cells_per_cycle = node_.get_parameter("demo.cells_per_basket").as_int();
  if (demo_->active()) {
    demo_->describe_progress(status);
  } else if (state.task_state == "RUNNING" && (active_goal_handle_ || cup_goal_)) {
    status.steps = context_.steps();
  }
  std::string reason;
  status.robot_state_fresh = context_.ready(reason);
  if (!status.robot_state_fresh && status.detail.empty()) {
    status.detail = reason;
  }
  status_publisher_->publish(status);
}
} // namespace demo_1f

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
    : head_(head), side_(side), executor_(executor), node_(node), context_(context), motion_(motion), initial_motion_(initial_motion),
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

  load_head_poses();
  server_ = make_handover_server(action_name, false);
  prepare_server_ = make_handover_server("/prepare_handover", true);
  if (!cup_motions_.empty()) {
    setup_cup_servers();
  }
  setup_grasp_check();
  setup_demo_server();
  timer_ = node.create_wall_timer(std::chrono::milliseconds(20), [this]() {
    tick();
  });
  publish_status();
}

void TaskManager::load_head_poses() {
  const std::string prefix = "demo.head_poses.";
  for (const auto & entry : node_.get_node_parameters_interface()->get_parameter_overrides()) {
    const auto & name = entry.first;
    if (name.rfind(prefix, 0) != 0) continue;
    const auto pose = name.substr(prefix.size());
    for (const auto & task : node_.declare_parameter(name, std::vector<std::string>{})) {
      if (!head_poses_.emplace(task, pose).second) {
        throw std::invalid_argument("demo.head_poses lists " + task + " under two poses");
      }
    }
  }
  if (head_poses_.empty()) {
    RCLCPP_WARN(node_.get_logger(), "demo.head_poses is empty: the head stays at look_middle");
  }
}

std::string TaskManager::head_pose_for_task(const std::string & task) const {
  const auto found = head_poses_.find(task);
  return found == head_poses_.end() ? "look_middle" : found->second;
}

void TaskManager::command_head(const std::string & task) {
  const auto name = head_pose_for_task(task);
  if (!head_ || demo_faulted_ || name == head_last_sent_) return; // Fault: no new head motion.
  if (head_->command(name)) head_last_sent_ = name;
  else head_last_sent_.clear(); // Not sent: the next task tries again.
}

void TaskManager::command_head_at_phase(const std::string & phase) {
  const auto key = to_string(demo_stage_) + "/" + phase;
  if (key == head_phase_key_) return;
  head_phase_key_ = key;
  if (head_poses_.count(key)) command_head(key);
}

bool TaskManager::head_settling() {
  if (demo_stage_ != Stage::InitializeRobot && demo_stage_ != Stage::ReturnInitial) return false;
  std::string moving;
  for (const auto & [name, joint] : context_.snapshot().joints) {
    std::string reason;
    // Stale feedback is left to the start check; only a moving head is waited for.
    if (name.rfind("head_", 0) == 0 && !context_.joint_stationary(name, joint, reason) &&
        reason.rfind("Missing fresh", 0) != 0) {
      moving = reason;
      break;
    }
  }
  if (moving.empty() || (head_settle_started_ && elapsed(*head_settle_started_) > 3.0)) {
    head_settle_started_.reset(); // Stopped, or the start check reports it.
    return false;
  }
  if (!head_settle_started_) {
    head_settle_started_ = Clock::now();
    cancel_head();
    RCLCPP_INFO(node_.get_logger(), "%s waits for the head to stop: %s", to_string(demo_stage_).c_str(),
        moving.c_str());
  }
  demo_detail_ = "Waiting for the head to stop before " + to_string(demo_stage_);
  return true;
}

void TaskManager::cancel_head() {
  if (head_) head_->cancel();
  head_last_sent_.clear();
}

bool TaskManager::waits_for_side(Stage stage) {
  // Stages that move the side arm or both arms start only after the side has arrived.
  // PICK_DYNAMIXEL moves only the right arm: it waits for a right side return (tick_demo).
  return stage == Stage::Handover || stage == Stage::PickCup || stage == Stage::HandoverCup || stage == Stage::PourCup || stage == Stage::HandoverCupBack ||
         stage == Stage::InitializeRobot || stage == Stage::ReturnInitial;
}

bool TaskManager::side_active() const {
  if (!side_) return false;
  const auto state = side_->result().state;
  return state == ExecutionState::Running || state == ExecutionState::Cancelling;
}

bool TaskManager::b2_return_ready(std::string & reason, const CupMotion * handover_back) const {
  if (!side_ || side_->sequence_arm(place_return_sequence_) != "right") {
    reason = "Independent cup return requires a configured right-arm side port" +
        (place_return_sequence_.empty() ? std::string() : " running " + place_return_sequence_);
    return false;
  }
  if (handover_back) {
    const auto sequence = handover_back->side_return_sequence();
    if (!sequence.empty() && side_->sequence_arm(sequence) != "right") {
      reason = "Cup handover back requires a right-arm side sequence: " + sequence;
      return false;
    }
  } else if (active_side_sequence_ == "cup_back_right_return" && !cup_back_exit_confirmed_) {
    const auto outcome = side_->result();
    if (outcome.motion_sent && !outcome.retryable_before_motion) {
      reason = "Cup handover back has not confirmed cup_exit";
      return false;
    }
  }
  return true;
}

bool TaskManager::start_place_return(std::string & reason) {
  if (!b2_return_ready(reason)) return false;
  if (active_side_sequence_ == "cup_back_right_return" && cup_back_exit_confirmed_) {
    const auto outcome = side_->result();
    if (outcome.state == ExecutionState::Running) return true;
    if (outcome.state == ExecutionState::Succeeded && side_->at_goal()) {
      RCLCPP_INFO(node_.get_logger(), "Side right: Already at giver_home from cup_back_right_return");
      return true;
    }
  }
  return start_side_return(reason, place_return_sequence_);
}

bool TaskManager::start_side_return(std::string & reason, const std::string & sequence) {
  if (demo_faulted_) {
    reason = "Fault latched (" + demo_fault_code_ + "): no new arm return";
    RCLCPP_WARN(node_.get_logger(), "%s", reason.c_str());
    return false;
  }
  if (!side_) {
    reason = "Side return port missing";
    return false;
  }
  const bool named = !sequence.empty();
  const auto arm = side_->sequence_arm(sequence);
  if (arm.empty()) {
    reason = "Side sequence " + (named ? sequence : std::string("(default)")) + " has no arm";
    RCLCPP_WARN(node_.get_logger(), "%s", reason.c_str());
    return false;
  }
  const bool left = arm == "left"; // The sequence's arm, not the name, picks the failure rules.
  if (side_active()) {
    if (side_left_return_ == left) return true; // A stage retry keeps the return already under way.
    reason = "Side slot busy with the " + side_->active_arm() + " arm return";
    RCLCPP_WARN(node_.get_logger(), "%s", reason.c_str());
    return false;
  }
  side_failure_.reset();
  active_side_sequence_.clear();
  cup_back_exit_confirmed_ = false;
  side_cancel_requested_ = side_stage_stop_sent_ = false;
  side_left_return_ = left;
  if (!(named ? side_->start_sequence(sequence, reason) : side_->start(reason))) {
    RCLCPP_WARN(node_.get_logger(), "%s arm return not started: %s", arm.c_str(), reason.c_str());
    return false;
  }
  active_side_sequence_ = sequence;
  side_started_at_ = Clock::now();
  if (!left) side_return_seconds_ = -1;
  side_watching_ = true;
  watch_side(); // Already home: done at once.
  return true;
}

bool TaskManager::start_left_return(const std::string & sequence) {
  std::string reason;
  if (start_side_return(reason, sequence)) return true;
  RCLCPP_WARN(node_.get_logger(), "Left arm return %s skipped; the left arm stays: %s",
      sequence.c_str(), reason.c_str());
  return false;
}

void TaskManager::cancel_side_return() {
  if (!side_active()) return;
  side_cancel_requested_ = true;
  side_->cancel();
}

void TaskManager::watch_side() {
  if (!side_watching_ || side_active()) return;
  side_watching_ = false;
  const auto outcome = side_->result();
  if (outcome.state == ExecutionState::Succeeded) {
    (side_left_return_ ? left_return_seconds_ : side_return_seconds_) = elapsed(side_started_at_);
    RCLCPP_INFO(node_.get_logger(), "%s arm return done in %.1f s", side_->active_arm().c_str(),
        elapsed(side_started_at_));
    return;
  }
  if (outcome.state == ExecutionState::StopUnconfirmed) {
    latch_fault("STOP_UNCONFIRMED",
        side_->active_arm() + " arm return " + outcome.code + ": " + outcome.detail);
  }
  if (side_cancel_requested_ && outcome.state == ExecutionState::Cancelled) return;
  const bool before_motion = outcome.retryable_before_motion;
  if (side_left_return_ && before_motion) {
    // Nothing moved: the left arm stays where REFINE_CUP left it and the demo continues.
    RCLCPP_WARN(node_.get_logger(), "Left arm return failed before motion; the left arm stays: "
        "%s: %s", outcome.code.c_str(), outcome.detail.c_str());
    return;
  }
  const auto code = before_motion ? std::string("SIDE_BEFORE_MOTION") :
      outcome.state == ExecutionState::StopUnconfirmed ? std::string("STOP_UNCONFIRMED") :
      std::string("SIDE_ARM_FAILED");
  side_failure_ = SideFailure{code, side_->active_arm() + " arm return " + outcome.code + ": " +
      outcome.detail, before_motion};
  RCLCPP_WARN(node_.get_logger(), "%s: %s", code.c_str(), side_failure_->detail.c_str());
  // After the demo already ended: no demo stage reports it, so the saved checkpoint is dropped.
  if (!demo_goal_ && !before_motion) demo_resumable_ = false;
}

bool TaskManager::side_blocks_cup(const std::string & name, const std::string & arm) const {
  if (!side_active()) return false;
  // Only one-arm cup actions on the other arm may run beside the side return.
  const bool one_arm = name == "/approach_cup" || name == "/refine_cup" || name == "/pick_cup" ||
                       name == "/place_cup";
  return !one_arm || arm == "both" || arm == side_->active_arm();
}

SideCallbacks TaskManager::side_callbacks() {
  return {
      [this](const std::string & sequence, const Step & release) {
        if (side_) side_->prepare_sequence(sequence, release);
      },
      [this](const std::string & sequence, std::string & reason) {
        return start_side_return(reason, sequence);
      },
      [this]() {
        watch_side(); // The main executor can also finish the side in this tick.
        const auto outcome = side_->result();
        if (outcome.retryable_before_motion && side_failure_ && side_failure_->before_motion) {
          side_failure_.reset();
        }
        return outcome;
      },
      [this]() { cancel_side_return(); },
      [this]() { if (side_) side_->discard_prepared(); },
      [this](const std::string & step) {
        if (!side_ || !side_->passed_step(step)) return false;
        if (active_side_sequence_ == "cup_back_right_return" && step == "cup_exit") {
          cup_back_exit_confirmed_ = true;
        }
        return true;
      },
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
        if (demo_busy() || side_active() || shutdown_requested_ || goal_start_pending_ ||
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
            (motion_.side_return_started() || handover_fallback_return_started_) && side_active();
        if (handle != active_goal_handle_ || (!motion_.running() && !side_running)) {
          return rclcpp_action::CancelResponse::REJECT;
        }
        motion_.cancel();
        if (side_running) cancel_side_return();
        cancel_head();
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
        command_head("HANDOVER");
        demo_resumable_ = false; // Manual motions invalidate a saved automatic checkpoint.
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
  demo_cancel_requested_ = true;
  cancel_demo_motion();
  cancel_head();
  cancel_side_return();
  left_return_deferred_ = false;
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
  if (!demo_faulted_ || !main_motion_active() || motion_.running() ||
      (initial_motion_ && initial_motion_->running()) ||
      std::any_of(cup_motions_.begin(), cup_motions_.end(),
          [](const auto & module) { return module.motion.running(); })) {
    return;
  }
  executor_->cancel("CANCELLED", "Fault latched (" + demo_fault_code_ + "): untracked main motion");
  executor_->tick();
}

bool TaskManager::cup_motion_blocked() const {
  return std::any_of(cup_motions_.begin(), cup_motions_.end(), [](const auto & module) {
    return module.motion.blocks_other_motion();
  });
}

bool TaskManager::can_shutdown() const {
  // A fault does not wait for pick or release requests (remote, unbounded), only for the arms to
  // stop: the executor's cancel_timeout ends each wait as StopUnconfirmed.
  if (demo_faulted_ && !demo_goal_) return !side_active() && !main_motion_active();
  return !demo_goal_ && !pick_client_->unsettled() && !goal_start_pending_ && !active_goal_handle_ &&
         !motion_.running() && !side_active() &&
         (!initial_motion_ || !initial_motion_->running()) && !cup_goal_ &&
         std::none_of(cup_motions_.begin(), cup_motions_.end(), [](const auto & module) {
           return module.motion.running();
         });
}

void TaskManager::tick() {
  pick_client_->maintain();
  tick_grasp_check();
  if (side_) side_->tick(); // Progresses even when no module runs.
  watch_side();
  if (demo_faulted_) cancel_side_return(); // Fault latch: everything stops.
  stop_untracked_motion();
  if (left_return_deferred_ && !side_active()) {
    // Before tick_demo: a waiting stage must not start in the gap between the two returns.
    left_return_deferred_ = false;
    if (side_->result().state == ExecutionState::Succeeded && !demo_faulted_ &&
        !shutdown_requested_ && !(demo_goal_ && demo_cancel_requested_)) {
      start_left_return(left_return_sequence_);
    } else {
      RCLCPP_WARN(node_.get_logger(), "Left arm return skipped: the right arm return did not "
          "succeed or the demo is stopping");
    }
  }
  if (demo_goal_) {
    tick_demo();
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
    owns_side = handover_fallback_return_started_ = start_side_return(reason);
    if (!owns_side) {
      outcome.sequence_completed = false;
      outcome.state = "FAILED";
      outcome.code = "SIDE_BEFORE_MOTION";
      outcome.detail = reason;
    }
  }
  if (owns_side && side_active() && (outcome.sequence_completed || stopping)) {
    context_.set_phase("WAIT_RIGHT_RETURN", outcome.last_completed_step);
    context_.set_task(stopping ? "CANCELLING" : "RUNNING", direction,
        {}, "Waiting for the right arm return");
    return;
  }
  if (owns_side && side_failure_) {
    outcome.sequence_completed = false;
    outcome.state = side_failure_->code == "STOP_UNCONFIRMED" ? "FAULT" : "FAILED";
    outcome.code = side_failure_->code;
    outcome.detail = side_failure_->detail;
    side_failure_.reset();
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
  std::string reason;
  status.robot_state_fresh = context_.ready(reason);
  if (!status.robot_state_fresh && status.detail.empty()) {
    status.detail = reason;
  }
  status_publisher_->publish(status);
}
} // namespace demo_1f

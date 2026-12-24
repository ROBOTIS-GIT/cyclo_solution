#include "demo_1f/tasks/task_manager.hpp"
#include <cctype>

namespace demo_1f {
namespace {
// HANDOVER_CUP_BACK brings its own right-arm return sequence; other modules use PLACE_CUP's.
std::optional<std::string> back_sequence(bool handover_back, const CupMotion & module) {
  if (!handover_back) return std::nullopt;
  return module.side_return_sequence();
}
} // namespace

void TaskManager::setup_cup_servers() {
  approach_target_publisher_ = node_.create_publisher<geometry_msgs::msg::PoseStamped>(
      "~/approach_target", rclcpp::QoS(1).transient_local());
  cup_estimate_publisher_ = node_.create_publisher<geometry_msgs::msg::PoseStamped>(
      "~/cup_estimate", rclcpp::QoS(1).transient_local());
  for (const auto & module : cup_motions_) {
    if (module.action_name == "/handover_cup_back") module.motion.set_side_callbacks(side_callbacks());
    cup_servers_.push_back(make_cup_server(module.action_name, module.motion));
  }
}

rclcpp_action::Server<TaskManager::ApproachAction>::SharedPtr TaskManager::make_cup_server(
    const std::string & name, CupMotion & module) {
  return rclcpp_action::create_server<ApproachAction>(
      &node_,
      name,
      [this, &module, name](
          const rclcpp_action::GoalUUID &, std::shared_ptr<const ApproachAction::Goal> request) {
        std::string reason;
        const bool handover_back = name == "/handover_cup_back" && request->arm == "right";
        if (demo_->demo_busy() || side_.blocks_cup(name, request->arm) || shutdown_requested_ ||
            goal_start_pending_ || active_goal_handle_ || cup_goal_ ||
            motion_.running() || cup_motion_blocked() ||
            !module.is_ready_to_start(request->arm, request->cup_id, reason, request->execute) ||
            (request->execute && demo_->independent_return() &&
                (handover_back || (name == "/place_cup" && request->arm == "left")) &&
                !side_.cup_return_ready(reason, back_sequence(handover_back, module)))) {
          RCLCPP_WARN(node_.get_logger(),
              "Rejected cup approach: %s",
              reason.empty() ? "Task manager busy/shutting down" : reason.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
        goal_start_pending_ = true;
        module.request_accepted(Clock::now());
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this, &module](const std::shared_ptr<ApproachGoalHandle> handle) {
        const bool running = module.running();
        const bool back_return = module.side_return_started() && side_.active();
        if (handle != cup_goal_ || (!running && !back_return)) {
          return rclcpp_action::CancelResponse::REJECT;
        }
        module.cancel();
        head_->cancel();
        if (cup_side_ || (!running && back_return)) side_.cancel();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this, &module, name](const std::shared_ptr<ApproachGoalHandle> handle) {
        goal_start_pending_ = false;
        const auto request = handle->get_goal();
        std::string reason;
        const bool place_return = name == "/place_cup" && request->arm == "left" &&
                                  request->execute && demo_->independent_return();
        const bool handover_back = name == "/handover_cup_back" && request->arm == "right";
        const bool approach_return = name == "/approach_cup" && request->execute && side_.port() &&
                                     demo_->independent_return();
        if (shutdown_requested_ ||
            !module.is_ready_to_start(request->arm, request->cup_id, reason, request->execute) ||
            (request->execute && demo_->independent_return() &&
                (place_return || handover_back) &&
                !side_.cup_return_ready(reason, back_sequence(handover_back, module)))) {
          auto result = std::make_shared<ApproachAction::Result>();
          result->error_code = "NOT_READY";
          result->message = reason.empty() ? "Shutting down" : reason;
          handle->abort(result);
          return;
        }
        if (approach_return && !side_.start(reason)) {
          auto result = std::make_shared<ApproachAction::Result>();
          result->error_code = "SIDE_BEFORE_MOTION";
          result->message = reason;
          handle->abort(result);
          return;
        }
        auto stage = name.substr(name.find('/') == 0 ? 1 : 0);
        for (auto & ch : stage) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
        context_.begin_steps(request->execute ?
            StepProgress(stage, StepProgress::Entry::Standalone) : StepProgress{});
        if (shutdown_requested_ ||
            !module.start(request->arm, request->cup_id, reason, request->execute)) {
          auto result = std::make_shared<ApproachAction::Result>();
          result->error_code = "NOT_READY";
          result->message = reason.empty() ? "Shutting down" : reason;
          handle->abort(result);
          return;
        }
        // start() only prepares the cup module; its first tick sends the first arm movement.
        if (place_return && !side_.start_place(reason)) {
          module.cancel();
          auto result = std::make_shared<ApproachAction::Result>();
          result->error_code = "SIDE_BEFORE_MOTION";
          result->message = reason;
          handle->abort(result);
          return;
        }
        if (request->execute) head_->command(name); // Preview leaves the head alone.
        cup_side_ = approach_return || place_return;
        side_.stage_stop_sent = false;
        demo_->drop_checkpoint();
        active_cup_motion_ = &module;
        cup_goal_ = handle;
        context_.set_task("RUNNING", request->arm);
        RCLCPP_INFO(node_.get_logger(),
            "Cup %s %s: %s",
            name.c_str(),
            request->execute ? "execute" : "preview",
            request->arm.c_str());
      });
}

void TaskManager::publish_cup_target(const CupMotion & motion) {
  if (!motion.approach_target().header.frame_id.empty()) {
    approach_target_publisher_->publish(motion.approach_target());
  }
  if (!motion.estimated_cup_pose().header.frame_id.empty()) {
    cup_estimate_publisher_->publish(motion.estimated_cup_pose());
  }
}

void TaskManager::tick_cup_action() {
  const bool back_before_motion = active_cup_motion_->side_return_started() && side_.failure &&
                                  side_.failure->before_motion && active_cup_motion_->running();
  if ((cup_side_ || active_cup_motion_->side_return_started()) && side_.failure &&
      !back_before_motion && !side_.stage_stop_sent) {
    side_.stage_stop_sent = true; // The cup action stops; its result reports the side failure.
    active_cup_motion_->cancel();
  }
  active_cup_motion_->tick();
  watch_side();
  auto outcome = active_cup_motion_->result();
  const bool back_return = active_cup_motion_->side_return_started();
  const bool stopping = cup_goal_->is_canceling() || shutdown_requested_;
  const bool wait_for_home = back_return && side_.active() &&
                             (outcome.sequence_completed || stopping);
  if (wait_for_home && !active_cup_motion_->running()) {
    context_.set_phase("WAIT_RIGHT_RETURN", outcome.last_completed_step);
    outcome.state = stopping ? "CANCELLING" : "RUNNING";
    outcome.detail = "Waiting for the right arm return";
  }
  if (active_cup_motion_->running() || wait_for_home) {
    context_.set_task(outcome.state, cup_goal_->get_goal()->arm, outcome.code, outcome.detail);
    if (elapsed(last_publish_) >= .2) {
      auto feedback = std::make_shared<ApproachAction::Feedback>();
      feedback->phase = context_.snapshot().phase;
      feedback->detail = outcome.detail;
      feedback->target_pose = active_cup_motion_->approach_target();
      cup_goal_->publish_feedback(feedback);
      publish_cup_target(*active_cup_motion_);
    }
    return;
  }
  const bool side_failed = (cup_side_ || back_return) && side_.failure;
  if (side_failed) {
    outcome.sequence_completed = false;
    outcome.state = side_.failure->code == "STOP_UNCONFIRMED" ? "FAULT" : "FAILED";
    outcome.code = side_.failure->code;
    outcome.detail = side_.failure->detail;
    side_.failure.reset();
  } else if (back_return && stopping) {
    outcome.sequence_completed = false;
    outcome.state = "CANCELLED";
    outcome.code = "CANCELLED";
    outcome.detail = "Right arm return stopped";
  } else if (back_return && outcome.sequence_completed) {
    context_.set_phase("CUP_HANDOVER_COMPLETE", outcome.last_completed_step);
  }
  context_.set_task(outcome.state, cup_goal_->get_goal()->arm, outcome.code, outcome.detail);
  auto result = std::make_shared<ApproachAction::Result>();
  result->success = outcome.sequence_completed;
  result->reached_observation_pose = active_cup_motion_->at_observation_pose();
  result->target_pose = active_cup_motion_->approach_target();
  result->estimated_cup_pose = active_cup_motion_->estimated_cup_pose();
  result->error_code = outcome.code;
  result->message = outcome.detail;
  cup_side_ = false;
  const bool refined = active_cup_motion_ == demo_->demo_cup_module("/refine_cup") &&
                       cup_goal_->get_goal()->execute && !cup_goal_->is_canceling() &&
                       outcome.sequence_completed && !side_failed;
  if (cup_goal_->is_canceling()) {
    cup_goal_->canceled(result);
  } else if (outcome.sequence_completed && !side_failed) {
    cup_goal_->succeed(result);
  } else {
    cup_goal_->abort(result);
  }
  // Standalone menu 5: the result does not wait for the left return.
  if (refined && demo_->left_return() && side_.port() && !shutdown_requested_) {
    side_.request_left_return("left_return");
  }
  publish_cup_target(*active_cup_motion_);
  RCLCPP_INFO(
      node_.get_logger(), "ApproachCup %s: %s", outcome.state.c_str(), outcome.detail.c_str());
  cup_goal_.reset();
  active_cup_motion_ = nullptr;
  publish_status();
}
} // namespace demo_1f

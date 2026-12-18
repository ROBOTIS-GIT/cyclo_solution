#include "demo_1f/motions/handover/handover_motion.hpp"
#include "demo_1f/runtime/config.hpp"
#include <utility>

namespace demo_1f {
namespace {
const auto logger = rclcpp::get_logger("handover_demo.handover");

MotionSequence select_sequence(const MotionSequence & full, bool prepare_only) {
  auto selected = full;
  if (prepare_only && !selected.steps.empty()) {
    selected.steps.resize(1);
    selected.steps.front().blend_with_next = false;
  }
  return selected;
}
} // namespace

bool HandoverMotion::is_ready_to_start(const std::string & direction,
    std::string & reason, bool prepare_only) const {
  const auto it = config_.motion_sequences.find(direction);
  if ((direction != "left_to_right" && direction != "right_to_left") || it == config_.motion_sequences.end()) {
    reason = "Direction must be left_to_right or right_to_left";
    return false;
  }
  const auto selected = select_sequence(it->second, prepare_only);
  if (prepare_only && (selected.steps.empty() || selected.steps.front().name != "face_each_other" ||
                          selected.steps.front().type != "dual_joint")) {
    reason = "Preparation requires a face_each_other dual_joint step; no gripper commands allowed";
    return false;
  }
  if (!prepare_only && direction == "right_to_left" && !config_.handover_return_sequence.empty()) {
    const auto & steps = selected.steps;
    if (steps.size() < 2 || steps.back().name != "retreat_together" ||
        steps.back().type != "dual_joint" || steps[steps.size() - 2].name != "giver_release" ||
        steps[steps.size() - 2].type != "gripper" || steps[steps.size() - 2].arm != "right") {
      reason = "Continuous handover requires right giver_release followed by retreat_together";
      return false;
    }
    if (const auto error = handover_return_error(config_, true); !error.empty()) {
      reason = error;
      return false;
    }
  }
  return SequenceMotion::is_ready_to_start(selected, reason);
}

bool HandoverMotion::prepare(
    const std::string & direction, const std::map<std::string, double> & start) {
  const auto it = config_.motion_sequences.find(direction);
  if ((direction != "left_to_right" && direction != "right_to_left") ||
      it == config_.motion_sequences.end()) {
    return false;
  }
  return prepare_first(select_sequence(it->second, false), start);
}

bool HandoverMotion::start(const std::string & direction, std::string & reason, bool prepare_only,
    SideCallbacks side) {
  if (!is_ready_to_start(direction, reason, prepare_only)) return false;
  if (!SequenceMotion::start(select_sequence(config_.motion_sequences.at(direction), prepare_only),
          reason, prepare_only ? "Preparation pose only; grippers unchanged"
                               : "Scripted sequence; physical object transfer is not verified")) {
    return false;
  }
  continuous_return_ =
      !prepare_only && direction == "right_to_left" && !config_.handover_return_sequence.empty();
  side_ = std::move(side);
  side_return_started_ = side_goal_sent_ = side_start_timed_out_ = false;
  return true;
}

void HandoverMotion::tick() {
  SequenceMotion::tick();
  if (!running()) discard_side_preparation();
}

void HandoverMotion::cancel() {
  discard_side_preparation();
  SequenceMotion::cancel();
}

void HandoverMotion::discard_side_preparation() {
  if (!prepare_requested_) return;
  prepare_requested_ = false;
  if (side_.discard) side_.discard();
}

void HandoverMotion::step_started(const Step & step) {
  if (!continuous_return_) return;
  if (step.name == "giver_release" && side_.prepare) {
    prepare_requested_ = true;
    side_.prepare(config_.handover_return_sequence, step);
  } else if (step.name == "left_retreat") {
    RCLCPP_INFO(logger, "Handover left retreat started %.3f s after giver_release",
        elapsed(release_completed_at_));
  }
}

void HandoverMotion::step_completed(const Step & step) {
  if (!continuous_return_ || step.name != "giver_release") return;
  release_completed_at_ = Clock::now();
  std::string reason;
  if (!side_.start || !side_.result || !side_.cancel) {
    fallback("side return callbacks unavailable");
  } else if (!side_.start(config_.handover_return_sequence, reason)) {
    fallback(reason);
  } else {
    side_return_started_ = true;
  }
  discard_side_preparation();
}

void HandoverMotion::fallback(const std::string & reason) {
  side_return_started_ = false;
  RCLCPP_WARN(logger, "Handover using retreat_together: %s", reason.c_str());
}

bool HandoverMotion::before_step(Step & step) {
  if (!side_return_started_ || step.name != "retreat_together") return true;
  const auto outcome = side_.result();
  if (outcome.motion_sent && !side_goal_sent_) {
    side_goal_sent_ = true;
    RCLCPP_INFO(logger, "Handover giver_release complete to right goal sent: %.3f s",
        elapsed(release_completed_at_));
  }
  const bool moving = outcome.state == ExecutionState::Running;
  if (!side_start_timed_out_ && (outcome.state == ExecutionState::Succeeded ||
          (moving && outcome.motion_sent && !outcome.goal_response_pending))) {
    step = config_.motion_sequences.at("handover_left_retreat").steps.front();
    return true;
  }
  if (moving) {
    if (!side_start_timed_out_ && elapsed(release_completed_at_) >= config_.planning_time) {
      side_start_timed_out_ = true;
      side_.cancel();
    }
    return false;
  }
  if (outcome.state == ExecutionState::Cancelling) return false;
  if (outcome.retryable_before_motion || (side_start_timed_out_ && !side_goal_sent_ &&
                                           outcome.state == ExecutionState::Cancelled)) {
    fallback(side_start_timed_out_ ? "right goal wait timed out before dispatch"
                                   : outcome.code + ": " + outcome.detail);
    return true;
  }
  fail(outcome.state == ExecutionState::StopUnconfirmed ? "STOP_UNCONFIRMED" : "SIDE_ARM_FAILED",
      side_start_timed_out_ ? "Timed out waiting for the right goal: " + outcome.detail
                            : outcome.code + ": " + outcome.detail);
  return false;
}
} // namespace demo_1f

#include "demo_1f/tasks/side_slot.hpp"
#include <utility>

namespace demo_1f {
SideSlot::SideSlot(rclcpp::Node & node, SideMotionPort * port, Hooks hooks)
    : node_(node), port_(port), hooks_(std::move(hooks)) {}

bool SideSlot::active() const {
  if (!port_) return false;
  const auto state = port_->result().state;
  return state == ExecutionState::Running || state == ExecutionState::Cancelling;
}

bool SideSlot::start(std::string & reason, const std::string & sequence) {
  if (hooks_.faulted()) {
    reason = "Fault latched (" + hooks_.fault_code() + "): no new arm return";
    RCLCPP_WARN(node_.get_logger(), "%s", reason.c_str());
    return false;
  }
  if (!port_) {
    reason = "Side return port missing";
    return false;
  }
  const bool named = !sequence.empty();
  const auto arm = port_->sequence_arm(sequence);
  if (arm.empty()) {
    reason = "Side sequence " + (named ? sequence : std::string("(default)")) + " has no arm";
    RCLCPP_WARN(node_.get_logger(), "%s", reason.c_str());
    return false;
  }
  const bool left = arm == "left"; // The sequence's arm, not the name, picks the failure rules.
  if (active()) {
    if (left_ == left) return true; // A stage retry keeps the return already under way.
    reason = "Side slot busy with the " + port_->active_arm() + " arm return";
    RCLCPP_WARN(node_.get_logger(), "%s", reason.c_str());
    return false;
  }
  failure.reset();
  sequence_.clear();
  exit_confirmed_ = false;
  cancel_requested_ = stage_stop_sent = false;
  left_ = left;
  if (!(named ? port_->start_sequence(sequence, reason) : port_->start(reason))) {
    RCLCPP_WARN(node_.get_logger(), "%s arm return not started: %s", arm.c_str(), reason.c_str());
    return false;
  }
  sequence_ = sequence;
  started_at_ = Clock::now();
  if (!left) right_seconds = -1;
  watching_ = true;
  watch(); // Already home: done at once.
  return true;
}

bool SideSlot::start_left(const std::string & sequence) {
  std::string reason;
  if (start(reason, sequence)) return true;
  RCLCPP_WARN(node_.get_logger(), "Left arm return %s skipped; the left arm stays: %s",
      sequence.c_str(), reason.c_str());
  return false;
}

bool SideSlot::request_left_return(const std::string & sequence) {
  left_deferred_ = active(); // The running return keeps the slot first.
  if (!left_deferred_) return start_left(sequence);
  left_sequence_ = sequence;
  return true;
}

void SideSlot::start_deferred_left(bool may_start) {
  if (!left_deferred_ || active()) return;
  // Before tick_demo: a waiting stage must not start in the gap between the two returns.
  left_deferred_ = false;
  if (port_->result().state == ExecutionState::Succeeded && !hooks_.faulted() && may_start) {
    start_left(left_sequence_);
  } else {
    RCLCPP_WARN(node_.get_logger(), "Left arm return skipped: the right arm return did not "
        "succeed or the demo is stopping");
  }
}

void SideSlot::cancel() {
  if (!active()) return;
  cancel_requested_ = true;
  port_->cancel();
}

bool SideSlot::watch() {
  if (!watching_ || active()) return false;
  watching_ = false;
  const auto outcome = port_->result();
  if (outcome.state == ExecutionState::Succeeded) {
    (left_ ? left_seconds : right_seconds) = elapsed(started_at_);
    RCLCPP_INFO(node_.get_logger(), "%s arm return done in %.1f s", port_->active_arm().c_str(),
        elapsed(started_at_));
    return false;
  }
  if (outcome.state == ExecutionState::StopUnconfirmed) {
    hooks_.latch_fault("STOP_UNCONFIRMED",
        port_->active_arm() + " arm return " + outcome.code + ": " + outcome.detail);
  }
  if (cancel_requested_ && outcome.state == ExecutionState::Cancelled) return false;
  const bool before_motion = outcome.retryable_before_motion;
  if (left_ && before_motion) {
    // Nothing moved: the left arm stays where REFINE_CUP left it and the demo continues.
    RCLCPP_WARN(node_.get_logger(), "Left arm return failed before motion; the left arm stays: "
        "%s: %s", outcome.code.c_str(), outcome.detail.c_str());
    return false;
  }
  const auto code = before_motion ? std::string("SIDE_BEFORE_MOTION") :
      outcome.state == ExecutionState::StopUnconfirmed ? std::string("STOP_UNCONFIRMED") :
      std::string("SIDE_ARM_FAILED");
  failure = Failure{code, port_->active_arm() + " arm return " + outcome.code + ": " +
      outcome.detail, before_motion};
  RCLCPP_WARN(node_.get_logger(), "%s: %s", code.c_str(), failure->detail.c_str());
  return true;
}

bool SideSlot::passed_step(const std::string & step) {
  if (!port_ || !port_->passed_step(step)) return false;
  if (sequence_ == "cup_back_right_return" && step == "cup_exit") exit_confirmed_ = true;
  return true;
}

bool SideSlot::blocks_cup(const std::string & name, const std::string & arm) const {
  // Only one-arm cup actions on the other arm may run beside the side return.
  const bool one_arm = name == "/approach_cup" || name == "/refine_cup" || name == "/pick_cup" ||
                       name == "/place_cup";
  // A deferred left return owns the left arm, also in the gap after the right one has arrived.
  if (left_deferred_ && (!one_arm || arm != "right")) return true;
  if (!active()) return false;
  return !one_arm || arm == "both" || arm == port_->active_arm();
}

bool SideSlot::cup_return_ready(
    std::string & reason, const std::optional<std::string> & back_sequence) const {
  if (!port_ || port_->sequence_arm(place_sequence) != "right") {
    reason = "Independent cup return requires a configured right-arm side port" +
        (place_sequence.empty() ? std::string() : " running " + place_sequence);
    return false;
  }
  if (back_sequence) {
    if (!back_sequence->empty() && port_->sequence_arm(*back_sequence) != "right") {
      reason = "Cup handover back requires a right-arm side sequence: " + *back_sequence;
      return false;
    }
  } else if (sequence_ == "cup_back_right_return" && !exit_confirmed_) {
    const auto outcome = port_->result();
    if (outcome.motion_sent && !outcome.retryable_before_motion) {
      reason = "Cup handover back has not confirmed cup_exit";
      return false;
    }
  }
  return true;
}

bool SideSlot::start_place(std::string & reason) {
  if (!cup_return_ready(reason)) return false;
  if (sequence_ == "cup_back_right_return" && exit_confirmed_) {
    const auto outcome = port_->result();
    if (outcome.state == ExecutionState::Running) return true;
    if (outcome.state == ExecutionState::Succeeded && port_->at_goal()) {
      RCLCPP_INFO(node_.get_logger(), "Side right: Already at giver_home from cup_back_right_return");
      return true;
    }
  }
  return start(reason, place_sequence);
}
} // namespace demo_1f

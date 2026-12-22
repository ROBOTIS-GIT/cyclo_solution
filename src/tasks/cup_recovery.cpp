#include "demo_1f/tasks/demo_recovery.hpp"
#include "demo_1f/tasks/demo_runner.hpp"
#include <cmath>
#include <cstdio>

namespace demo_1f {
std::string DemoRunner::cup_recovery_count(int number) const {
  return number > 0 ? std::to_string(number) + "/" + std::to_string(demo_cup_recovery_limit_) :
                      std::string("resume");
}

void DemoRunner::start_cup_recovery(const std::string & detail) {
  const int number = ++demo_cup_recoveries_;
  const auto count = cup_recovery_count(number);
  RCLCPP_WARN(node_.get_logger(), "Cup recovery %s: %s; left arm to the initial pose holding the cell",
      count.c_str(), detail.c_str());
  if (pick_client_->in_flight() && (!pick() || !pick()->owned)) pick_client_->cancel_all(); // As the REFINE_CUP retry.
  demo_prepare_deferred_ = false;
  demo_cup_motion_ = nullptr;
  std::string reason;
  const auto saved = context_.tracked_head_cup(demo_cup_id_, 3600.0, reason);
  progress_ = CupRecovery{number,
      saved ? std::optional<geometry_msgs::msg::Point>(saved->observation.body_position) :
              std::nullopt,
      std::nullopt, side_.left_seconds};
  demo_detail_ = "CUP_RECOVERY " + count + ": left arm to the initial pose holding the cell";
  context_.set_phase("CUP_RECOVERY", to_string(run_.completed));
  // left_return has joint steps only: the gripper stays closed on the cell.
  side_.left_sequence = "left_return";
  side_.left_deferred = side_.active(); // A running right return keeps the slot first.
  if (!side_.left_deferred && !side_.start_left(side_.left_sequence)) {
    finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
        ": left arm return not started; the left hand still holds the cell above the moved cup",
        true);
  }
}

void DemoRunner::start_cup_via() {
  // From the initial pose a direct PTP may fail and its OMPL fallback hit the cup:
  // left_home_via -> above the cup retraces the normal left_return path.
  const int number = demo_cup_recoveries_; // 0 after a resume
  const auto count = cup_recovery_count(number);
  RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: left arm to left_home_via before the approach",
      count.c_str());
  progress_ = CupRecovery{number, std::nullopt, std::nullopt, side_.left_seconds, true};
  demo_detail_ = "CUP_RECOVERY " + count + ": left arm to left_home_via holding the cell";
  context_.set_phase("CUP_RECOVERY", to_string(run_.completed));
  // Joint steps only: the gripper stays closed on the cell.
  side_.left_sequence = kCupRecoverVia;
  side_.left_deferred = side_.active(); // A running return keeps the slot first.
  if (!side_.left_deferred && !side_.start_left(side_.left_sequence)) {
    finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
        ": left arm move to left_home_via not started; the left hand still holds the cell at "
        "the initial pose", true);
  }
}

void DemoRunner::tick_cup_recovery() {
  auto & recovery = std::get<CupRecovery>(progress_);
  const auto count = cup_recovery_count(recovery.number);
  if (recovery.via) {
    if (side_.left_deferred) {
      demo_detail_ = "CUP_RECOVERY " + count + ": waiting for the other arm return first";
      return;
    }
    if (side_.active()) return;
    const auto side = side_.port()->result();
    if (!side_.left() || side_.sequence() != kCupRecoverVia ||
        side.state != ExecutionState::Succeeded) {
      // After-motion failures already ended the demo through side_.failure.
      finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
          ": left arm move to left_home_via did not run (" + side.code + ": " + side.detail +
          "); the left hand still holds the cell at the initial pose", true);
      return;
    }
    side_.left_seconds = recovery.previous_left_seconds; // Inside APPROACH_CUP's time.
    cup_via_done_ = true;
    progress_ = BetweenStages{}; // recovery is gone from here on.
    RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: left arm at left_home_via; starting "
        "APPROACH_CUP", count.c_str());
    context_.set_phase(to_string(run_.stage), to_string(run_.completed));
    demo_detail_ = "Starting " + to_string(run_.stage);
    return;
  }
  if (!recovery.arrived) {
    if (side_.left_deferred) {
      demo_detail_ = "CUP_RECOVERY " + count + ": waiting for the right arm return first";
      return;
    }
    if (side_.active()) {
      demo_detail_ = "CUP_RECOVERY " + count + ": left arm to the initial pose holding the cell";
      return;
    }
    const auto side = side_.port()->result();
    if (!side_.left() || side_.port()->active_arm() != "left" ||
        side.state != ExecutionState::Succeeded) {
      // After-motion failures already ended the demo through side_.failure.
      finish_demo(false, "SIDE_BEFORE_MOTION", "Cup recovery " + count +
          ": left arm return did not run (" + side.code + ": " + side.detail +
          "); the left hand still holds the cell above the moved cup", true);
      return;
    }
    recovery.arrived = Clock::now();
    side_.left_seconds = recovery.previous_left_seconds; // The round summary keeps its own.
    RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: left arm at the initial pose; waiting up "
        "to %.1f s for a new cup estimate", count.c_str(), demo_cup_recover_timeout_);
    demo_detail_ = "CUP_RECOVERY " + count + ": waiting for a new cup estimate";
  }
  const TimePoint arrived = *recovery.arrived;
  std::string reason;
  const auto cup =
      context_.tracked_head_cup(demo_cup_id_, demo_cup_recover_timeout_ + 5.0, reason);
  // Fresh: received and image-stamped after the arrival; the saved cup never counts.
  const bool fresh = cup && cup->received >= arrived && context_.cup_acquired_after(*cup, arrived);
  if (!fresh && elapsed(arrived) <= demo_cup_recover_timeout_) return;
  const auto previous = recovery.previous;
  // Inside the round, under the stage that failed (REFINE_CUP, or APPROACH_CUP for a cup view).
  run_.add_round_time(Clock::now());
  cup_fresh_after_ = arrived;
  cup_via_done_ = false; // APPROACH_CUP starts with the via move (start_cup_via).
  progress_ = BetweenStages{}; // recovery is gone from here on.
  demo_retries_ = 0;
  run_.enter(Stage::ApproachCup, Clock::now());
  if (!fresh) {
    char text[64];
    std::snprintf(text, sizeof(text), "%.1f", demo_cup_recover_timeout_);
    finish_demo(false, "CUP_NOT_FOUND", "Cup recovery " + count +
        ": no new confirmed cup estimate within " + text +
        " s after the left arm reached the initial pose (still holding the cell): " +
        (reason.empty() ? "only the cup saved before the recovery" : reason) +
        "; place the cup in view of the left wrist camera and resume (left arm to "
        "left_home_via, then APPROACH_CUP)", true);
    return;
  }
  const auto & p = cup->observation.body_position;
  if (previous) {
    RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: new cup at (%.0f, %.0f) mm, moved %.0f mm "
        "from the previous saved cup", count.c_str(), p.x * 1000, p.y * 1000,
        std::hypot(p.x - previous->x, p.y - previous->y) * 1000);
  } else {
    RCLCPP_INFO(node_.get_logger(), "Cup recovery %s: new cup at (%.0f, %.0f) mm, no previous "
        "saved cup to compare", count.c_str(), p.x * 1000, p.y * 1000);
  }
  context_.set_phase(to_string(run_.stage), to_string(run_.completed));
  demo_detail_ = "Starting " + to_string(run_.stage);
}
} // namespace demo_1f

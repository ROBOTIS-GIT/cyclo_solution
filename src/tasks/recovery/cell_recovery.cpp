#include "demo_1f/tasks/demo_runner.hpp"

namespace demo_1f {
namespace {
std::string cell_recovery_label(int number, int limit) {
  return limit < 0 ? ("#" + std::to_string(number)) :
                     (std::to_string(number) + "/" + std::to_string(limit));
}
} // namespace

void DemoRunner::start_cell_recovery(const std::string & detail) {
  const int number = ++demo_cell_recoveries_;
  const std::string count = cell_recovery_label(number, demo_cell_recovery_limit_);
  RCLCPP_WARN(node_.get_logger(),
      "Cell recovery %s: %s; pushing one edge cell and returning to observe",
      count.c_str(), detail.c_str());
  cancel_prepared_pick();
  demo_prepare_deferred_ = false;
  motion_.discard_prepared();
  grasp_->drop();
  progress_ = CellRecovery{number, false, Clock::now()};
  demo_detail_ = "CELL_RECOVERY " + count + ": waiting for arms to settle";
  context_.set_phase("CELL_RECOVERY", to_string(run_.completed));
}

std::string DemoRunner::send_cell_recovery_goal() {
  if (pick_client_->release_pending()) {
    return "An earlier pick release has no processing confirmation";
  }
  if (fault_.latched() || pick_client_->unsettled()) {
    fault_.latch("STOP_UNCONFIRMED", "An earlier pick request has no confirmed final stop");
    return "An earlier pick request has no confirmed final stop";
  }
  const auto request = std::make_shared<DemoPickRequest>(
      PickClient::RequestId{demo_run_id_, next_request_identity()});
  request->owned = true;
  request->separate = true;
  request->sent_at = Clock::now();
  request->stage_started_at = Clock::now();
  PickAction::Goal goal;
  goal.execute = true;
  goal.move_to_observe = false;
  goal.hold_before_motion = false;
  goal.recover = false;
  goal.skip_last = false;
  goal.keep_skips = false;
  goal.separate = true;
  return pick_client_->send(request, goal);
}

void DemoRunner::tick_cell_recovery() {
  auto & recovery = std::get<CellRecovery>(progress_);
  const std::string count = cell_recovery_label(recovery.number, demo_cell_recovery_limit_);

  if (!recovery.sent) {
    // Serialize with any in-flight side return or prior pick request.
    if (side_.active()) {
      demo_detail_ = "CELL_RECOVERY " + count + ": waiting for the side return to finish";
      return;
    }
    if (pick_client_->in_flight() || pick_client_->release_pending()) {
      demo_detail_ = "CELL_RECOVERY " + count + ": waiting for the previous pick request to settle";
      return;
    }
    if (!pick_client_->action_ready()) {
      finish_demo(false, "PICK_UNAVAILABLE",
          "Cell recovery " + count + ": pick backend unavailable", true);
      return;
    }
    const auto error = send_cell_recovery_goal();
    if (!error.empty()) {
      finish_demo(false, "STOP_UNCONFIRMED",
          "Cell recovery " + count + ": " + error, false);
      return;
    }
    recovery.sent = true;
    recovery.started_at = Clock::now();
    demo_detail_ = "CELL_RECOVERY " + count + ": planning eccentric push";
    return;
  }

  const auto request = pick();
  if (!request || !request->separate) {
    finish_demo(false, "CELL_RECOVERY_FAILED",
        "Cell recovery " + count + ": separation request missing", true);
    return;
  }

  if (!request->result_received) {
    if (elapsed(recovery.started_at) > demo_pick_timeout_ && !request->cancel_wanted) {
      RCLCPP_ERROR(node_.get_logger(),
          "Cell recovery %s timed out after %.0f s; cancelling",
          count.c_str(), demo_pick_timeout_);
      pick_client_->cancel(request);
    }
    if (request->cancel_wanted && elapsed(request->cancel_requested_at) > 10.0) {
      fault_.latch("STOP_UNCONFIRMED", "Cell recovery did not confirm stop after cancel");
      finish_demo(false, "STOP_UNCONFIRMED",
          "Cell recovery " + count + ": stop not confirmed after cancel", false);
    }
    return;
  }

  const auto & result = *request->result;
  if (!result.stop_confirmed) {
    fault_.latch("STOP_UNCONFIRMED",
        "Cell recovery " + count + " ended without a confirmed stop: " + result.message);
    finish_demo(false, "STOP_UNCONFIRMED",
        "Cell recovery " + count + ": " + result.message, false);
    return;
  }

  if (demo_cancel_requested_ || fault_.latched()) {
    finish_demo(false, "CANCELLED", "Cell recovery cancelled", false);
    return;
  }

  if (!result.success) {
    const std::string code =
        result.error_code.empty() ? std::string("CELL_RECOVERY_FAILED") : result.error_code;
    const bool resumable = !result.motion_started;
    RCLCPP_WARN(node_.get_logger(), "Cell recovery %s failed (%s): %s",
        count.c_str(), code.c_str(), result.message.c_str());
    finish_demo(false, code,
        "Cell recovery " + count + " failed: " + result.message, resumable);
    return;
  }

  // Succeeded and returned to observe: discard prior skips/retries and re-observe PICK_DYNAMIXEL
  // in the same round without incrementing the round counter.
  RCLCPP_INFO(node_.get_logger(),
      "Cell recovery %s completed; re-observing PICK_DYNAMIXEL in the same round",
      count.c_str());
  forget_empty_grasps();
  demo_retries_ = 0;
  progress_ = BetweenStages{};
  context_.set_phase(to_string(run_.stage), to_string(run_.completed));
  demo_detail_ = "Cell recovery done; re-observing " + to_string(run_.stage);
}
} // namespace demo_1f

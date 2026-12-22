#include "demo_1f/tasks/task_manager.hpp"

namespace demo_1f {
bool TaskManager::grasp_pending() const {
  if (!grasp_->recover()) return false;
  // The recovery is a new pick request: an open release response would refuse it.
  return grasp_->checking() || (grasp_->last() == GraspState::Empty && pick_client_->release_pending() &&
      !fault_.latched());
}

void TaskManager::forget_empty_grasps() {
  demo_empty_grasps_ = 0;
  demo_skips_active_ = false;
}

void TaskManager::handle_empty_grasp() {
  motion_.discard_prepared(); // The handover does not follow.
  if (run_.pick_only) {
    finish_demo(false, "GRASP_EMPTY",
        "Nothing in the right hand after the pick; menu 1 opens it and returns", false);
    return;
  }
  const bool skip = ++demo_empty_grasps_ > grasp_->max_retries();
  RCLCPP_WARN(node_.get_logger(), "Empty grasp %d of %d: open, observe again and pick%s",
      demo_empty_grasps_, grasp_->max_retries() + 1, skip ? " another cell (this one is skipped)" : "");
  if (skip) {
    demo_empty_grasps_ = 0;
    demo_skips_active_ = true;
  }
  const auto error = send_pick_goal(false, true, skip);
  if (!error.empty()) {
    finish_demo(false, "STOP_UNCONFIRMED", error);
    return;
  }
  pick()->stage_started_at = Clock::now(); // demo.pick_timeout counts per request.
  demo_detail_ = skip ? "Empty grasp: skipping this cell" : "Empty grasp: recovering";
}
} // namespace demo_1f

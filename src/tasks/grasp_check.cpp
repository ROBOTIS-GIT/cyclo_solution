#include "demo_1f/tasks/task_manager.hpp"
#include <chrono>
#include <cstdio>
#include <stdexcept>

namespace demo_1f {
namespace {
constexpr double request_period = 0.05; // s between check_grasp requests.

std::string shown(const std::optional<double> & value, const char * format) {
  if (!value) return "none";
  char text[32];
  std::snprintf(text, sizeof(text), format, *value);
  return text;
}
} // namespace

void TaskManager::setup_grasp_check() {
  const std::string prefix = "demo.grasp_check.";
  const auto service = node_.declare_parameter<std::string>(
      prefix + "service", "/ffw_grasp/right_wrist/check_grasp");
  grasp_limits_.empty_angle = node_.declare_parameter<double>(prefix + "empty_angle", 0.96);
  grasp_limits_.min_near = node_.declare_parameter<double>(prefix + "min_near", 0.5);
  grasp_min_valid_ = node_.declare_parameter<double>(prefix + "min_valid", 0.5);
  grasp_timeout_ = node_.declare_parameter<double>(prefix + "timeout", 1.0);
  grasp_recover_ = node_.declare_parameter<bool>(prefix + "recover", false);
  grasp_max_retries_ = node_.declare_parameter<int>(prefix + "max_retries", 2);
  if (!(grasp_limits_.empty_angle > 0) || !(grasp_limits_.min_near > 0) ||
      grasp_limits_.min_near > 1 || grasp_min_valid_ < 0 || grasp_min_valid_ > 1 ||
      !(grasp_timeout_ > 0) || grasp_max_retries_ < 0) {
    throw std::invalid_argument("Invalid demo.grasp_check parameters");
  }
  grasp_client_ = node_.create_client<CheckGrasp>(service);
}

void TaskManager::start_grasp_check() {
  drop_grasp_check();
  last_grasp_.reset();
  grasp_check_.emplace();
  grasp_check_->not_before = context_.now();
  grasp_check_->started = Clock::now();
}

void TaskManager::drop_grasp_check() {
  if (grasp_check_ && grasp_check_->waiting) {
    grasp_client_->remove_pending_request(grasp_check_->request_id);
  }
  grasp_check_.reset();
}

void TaskManager::tick_grasp_check() {
  if (!grasp_check_) return;
  auto & check = *grasp_check_;
  std::optional<double> near, valid;
  if (check.waiting &&
      check.future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    check.waiting = false;
    const auto response = check.future.get();
    if (!response->measured) {
      check.reason = response->message;
    } else {
      valid = response->valid;
      if (*valid >= grasp_min_valid_) near = response->near;
      else check.reason = "too few depth pixels";
    }
  }
  const auto angle = context_.gripper_position("right");
  const auto state = judge_grasp(angle, near, grasp_limits_);
  if (state == GraspState::Unknown && elapsed(check.started) < grasp_timeout_) {
    if (check.waiting || (check.requests > 0 && elapsed(check.sent) < request_period)) return;
    if (!grasp_client_->service_is_ready()) {
      check.reason = "check_grasp service unavailable";
      return;
    }
    auto request = std::make_shared<CheckGrasp::Request>();
    request->not_before = check.not_before;
    auto sent = grasp_client_->async_send_request(request);
    check.request_id = sent.request_id;
    check.future = sent.future.share();
    check.waiting = true;
    check.sent = Clock::now();
    ++check.requests;
    check.reason = "no answer";
    return;
  }
  std::string text = std::string(grasp_recover_ ? "Grasp check: " : "Grasp check (log only): ") +
      grasp_state_name(state) +
      ", gripper " + shown(angle, "%.3f rad") + ", near " + shown(near, "%.2f") + ", valid " +
      shown(valid, "%.2f") + ", " + std::to_string(check.requests) + " request(s), " +
      shown(elapsed(check.started), "%.2f s");
  if (state == GraspState::Unknown) {
    text += std::string(": ") + (angle ? check.reason : "no fresh gripper feedback");
    RCLCPP_WARN(node_.get_logger(), "%s", text.c_str());
  } else {
    RCLCPP_INFO(node_.get_logger(), "%s", text.c_str());
  }
  last_grasp_ = state;
  drop_grasp_check();
}

bool TaskManager::grasp_pending() const {
  if (!grasp_recover_) return false;
  // The recovery is a new pick request: an open release response would refuse it.
  return grasp_check_ || (last_grasp_ == GraspState::Empty && pick_client_->release_pending() &&
      !demo_faulted_);
}

void TaskManager::forget_empty_grasps() {
  demo_empty_grasps_ = 0;
  demo_skips_active_ = false;
}

void TaskManager::handle_empty_grasp() {
  motion_.discard_prepared(); // The handover does not follow.
  if (demo_pick_only_) {
    finish_demo(false, "GRASP_EMPTY",
        "Nothing in the right hand after the pick; menu 1 opens it and returns", false);
    return;
  }
  const bool skip = ++demo_empty_grasps_ > grasp_max_retries_;
  RCLCPP_WARN(node_.get_logger(), "Empty grasp %d of %d: open, observe again and pick%s",
      demo_empty_grasps_, grasp_max_retries_ + 1, skip ? " another cell (this one is skipped)" : "");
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

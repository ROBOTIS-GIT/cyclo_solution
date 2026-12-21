#include "demo_1f/tasks/grasp_checker.hpp"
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

GraspChecker::GraspChecker(rclcpp::Node & node, RobotContext & context)
    : node_(node), context_(context) {
  const std::string prefix = "demo.grasp_check.";
  const auto service = node_.declare_parameter<std::string>(
      prefix + "service", "/ffw_grasp/right_wrist/check_grasp");
  limits_.empty_angle = node_.declare_parameter<double>(prefix + "empty_angle", 0.96);
  limits_.min_near = node_.declare_parameter<double>(prefix + "min_near", 0.5);
  min_valid_ = node_.declare_parameter<double>(prefix + "min_valid", 0.5);
  timeout_ = node_.declare_parameter<double>(prefix + "timeout", 1.0);
  recover_ = node_.declare_parameter<bool>(prefix + "recover", false);
  max_retries_ = node_.declare_parameter<int>(prefix + "max_retries", 2);
  if (!(limits_.empty_angle > 0) || !(limits_.min_near > 0) ||
      limits_.min_near > 1 || min_valid_ < 0 || min_valid_ > 1 ||
      !(timeout_ > 0) || max_retries_ < 0) {
    throw std::invalid_argument("Invalid demo.grasp_check parameters");
  }
  client_ = node_.create_client<CheckGrasp>(service);
}

void GraspChecker::start() {
  drop();
  last_.reset();
  check_.emplace();
  check_->not_before = context_.now();
  check_->started = Clock::now();
}

void GraspChecker::drop() {
  if (check_ && check_->waiting) {
    client_->remove_pending_request(check_->request_id);
  }
  check_.reset();
}

void GraspChecker::tick() {
  if (!check_) return;
  auto & check = *check_;
  std::optional<double> near, valid;
  if (check.waiting &&
      check.future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    check.waiting = false;
    const auto response = check.future.get();
    if (!response->measured) {
      check.reason = response->message;
    } else {
      valid = response->valid;
      if (*valid >= min_valid_) near = response->near;
      else check.reason = "too few depth pixels";
    }
  }
  const auto angle = context_.gripper_position("right");
  const auto state = judge_grasp(angle, near, limits_);
  if (state == GraspState::Unknown && elapsed(check.started) < timeout_) {
    if (check.waiting || (check.requests > 0 && elapsed(check.sent) < request_period)) return;
    if (!client_->service_is_ready()) {
      check.reason = "check_grasp service unavailable";
      return;
    }
    auto request = std::make_shared<CheckGrasp::Request>();
    request->not_before = check.not_before;
    auto sent = client_->async_send_request(request);
    check.request_id = sent.request_id;
    check.future = sent.future.share();
    check.waiting = true;
    check.sent = Clock::now();
    ++check.requests;
    check.reason = "no answer";
    return;
  }
  std::string text = std::string(recover_ ? "Grasp check: " : "Grasp check (log only): ") +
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
  last_ = state;
  drop();
}
} // namespace demo_1f

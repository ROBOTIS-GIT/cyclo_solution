#include "demo_1f/motions/common/head_cup_observer.hpp"
#include <cmath>

namespace demo_1f {
bool HeadCupObserver::valid_sample(
    CupState & state, const std::string & cup_id, std::string & reason) const {
  const auto observed = context_.tracked_head_cup(cup_id, config_.max_age, reason);
  if (!observed) return false;
  state = *observed; // Validate and consume one consistent observation snapshot.
  return check(state, reason);
}

bool HeadCupObserver::check(const CupState & state, std::string & reason) const {
  const auto & observation = state.observation;
  if (!observation.valid) {
    reason = "Cup detection INVALID: " + (observation.detail.empty()
                                                 ? std::string("perception supplied no reason")
                                                 : observation.detail);
    return false;
  }
  if (observation.observation_type != msg::CupObservation::BODY) {
    reason = "Expected BODY cup observation, received type=" +
             std::to_string(observation.observation_type);
    return false;
  }
  if (observation.position_error > config_.max_position_error) {
    reason = "Cup position uncertainty=" + std::to_string(observation.position_error) +
             " m exceeds limit=" + std::to_string(config_.max_position_error) + " m";
    return false;
  }
  if (observation.position_error < config_.inner_radius + config_.wall_thickness) {
    reason = "Cup uncertainty does not cover configured body radius: error=" +
             std::to_string(observation.position_error) +
             " m, required=" + std::to_string(config_.inner_radius + config_.wall_thickness) + " m";
    return false;
  }
  if (observation.confidence < .15) {
    reason = "Cup valid depth coverage=" + std::to_string(observation.confidence) + " below 0.15";
    return false;
  }
  if (std::abs(observation.inner_radius - config_.inner_radius) > .003) {
    reason = "Cup radius mismatch: perception=" + std::to_string(observation.inner_radius) +
             " m, configured=" + std::to_string(config_.inner_radius) + " m (tolerance 0.003 m)";
    return false;
  }
  reason.clear();
  return true;
}

bool HeadCupObserver::poll(const std::string & cup_id,
    geometry_msgs::msg::PoseStamped & estimate,
    double & position_error,
    std::string & reason,
    std::optional<TimePoint> after) const {
  CupState head;
  if (!valid_sample(head, cup_id, reason)) return false;
  if (after && !context_.cup_acquired_after(head, *after)) {
    const double age =
        (context_.now() - rclcpp::Time(head.observation.header.stamp)).seconds();
    reason = "No new cup observation since the request: saved image age=" + std::to_string(age) +
             " s, request age=" + std::to_string(elapsed(*after)) + " s";
    return false;
  }
  fill(head, estimate);
  position_error = head.observation.position_error;
  return true;
}

bool HeadCupObserver::poll_frame(const std::string & cup_id,
    geometry_msgs::msg::PoseStamped & estimate,
    std::string & reason,
    TimePoint after,
    double * position_error) const {
  const auto frame = context_.cup_observation(cup_id, kCupSource);
  if (!frame) {
    reason = std::string("No current ") + kCupSource + " frame";
    return false;
  }
  if (!check(*frame, reason)) return false;
  if (!context_.cup_acquired_after(*frame, after)) {
    reason = "Frame taken before the request";
    return false;
  }
  fill(*frame, estimate);
  if (position_error) *position_error = frame->observation.position_error;
  return true;
}

void HeadCupObserver::fill(const CupState & state, geometry_msgs::msg::PoseStamped & estimate) {
  estimate.header = state.observation.header;
  estimate.pose.position = state.observation.body_position;
  estimate.pose.orientation = geometry_msgs::msg::Quaternion{};
  estimate.pose.orientation.w = 1;
}
} // namespace demo_1f

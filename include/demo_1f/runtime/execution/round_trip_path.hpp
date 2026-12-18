#pragma once
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace demo_1f {
// Checks a planned or stored path (pour_fixed replay, check_pour_plans): complete, finite
// position/velocity/acceleration knots, times increasing from zero, both ends at rest.
inline void validate_round_trip_path(
    const moveit_msgs::msg::RobotTrajectory & forward,
    const std::vector<std::string> & controlled) {
  const auto & source = forward.joint_trajectory;
  const std::set<std::string> names(source.joint_names.begin(), source.joint_names.end());
  const std::set<std::string> expected(controlled.begin(), controlled.end());
  if (names.empty() || names != expected || names.size() != source.joint_names.size() ||
      source.points.size() < 2 || !forward.multi_dof_joint_trajectory.joint_names.empty() ||
      !forward.multi_dof_joint_trajectory.points.empty()) {
    throw std::runtime_error("Invalid round-trip joint group or point count");
  }
  const auto nanos = [](const builtin_interfaces::msg::Duration & time) -> int64_t {
    if (time.sec < 0 || time.nanosec >= 1000000000u) {
      throw std::runtime_error("Invalid round-trip timestamp");
    }
    return int64_t(time.sec) * 1000000000LL + time.nanosec;
  };
  int64_t previous = -1;
  for (const auto & point : source.points) {
    const auto time = nanos(point.time_from_start);
    if (time <= previous || (previous == -1 && time != 0) || !point.effort.empty()) {
      throw std::runtime_error("Round-trip needs increasing times from zero and no effort");
    }
    previous = time;
    for (const auto * values : {&point.positions, &point.velocities, &point.accelerations}) {
      if (values->size() != names.size() ||
          !std::all_of(values->begin(), values->end(), [](double v) { return std::isfinite(v); })) {
        throw std::runtime_error("Round-trip needs finite, complete quintic knots");
      }
    }
  }
  for (const auto * point : {&source.points.front(), &source.points.back()}) {
    for (const auto * values : {&point->velocities, &point->accelerations}) {
      if (std::any_of(values->begin(), values->end(),
              [](double v) { return std::abs(v) > 1e-8; })) {
        throw std::runtime_error("Round-trip endpoints must be at rest");
      }
    }
  }
}
} // namespace demo_1f

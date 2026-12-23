#pragma once
#include <geometry_msgs/msg/pose.hpp>
#include <optional>
#include "demo_1f/runtime/speeds.hpp"

namespace demo_1f {
struct PickCupConfig {
  double grasp_height{.065}, stand_off{.12};
  double tcp_forward_offset{-.03};
  double lift_height{.08};
  double insert_depth{.02}; // Extra insert past pads-on-axis; moves the cup toward the palm.
  double clear_height{.05}; // Fallback waypoint height above the rim, over the pregrasp.
  // Fixed hand heading (robot +X = 0, left +) and downward tilt; jaws stay horizontal.
  double approach_yaw_deg{0}, approach_pitch_deg{0};
  double close_target{.8}, close_duration{1.0};
  bool stop_at_pregrasp{false}; // Leave the cup untouched for an external pickup policy.
  // From the initial pose: initial -> pregrasp -> insert as one smoothed joint path, no stop.
  bool continuous_insert{false};
  double insert_line_tolerance{.003}; // Continuous insert: TCP off the straight line, meters.
  double insert_drop_tolerance{.002}; // Continuous insert: TCP below the lower end, meters.
  double place_clearance{.005}; // Place: release this far above the recorded grasp height.
  // Loaded from speeds.yaml.
  double speed{}, acceleration{}; // PTP pregrasp and clear moves.
  double insert_speed{}, insert_acceleration{}; // LIN insert and lift fallback.
  double lift_speed{}, lift_acceleration{}; // Joint-line lift.
  MotionScale place_carry, place_linear;
  std::string validate(double cup_height) const;
};

PickCupConfig load_pick_config(rclcpp::Node & node, const SpeedConfig & speeds);
geometry_msgs::msg::Pose cup_grasp_pose(const geometry_msgs::msg::Point & rim,
    double cup_height,
    const PickCupConfig & config,
    double yaw);

// Grasp position from the measured pregrasp heading; keeps the measured hand orientation.
std::optional<geometry_msgs::msg::Pose> cup_insert_pose(const geometry_msgs::msg::Pose & pregrasp,
    const geometry_msgs::msg::Point & rim,
    double cup_height,
    const PickCupConfig & config);

} // namespace demo_1f

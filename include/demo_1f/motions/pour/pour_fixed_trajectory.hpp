#pragma once

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/parameter.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace demo_1f {
struct PourFixedTrajectory {
  double end_angle_deg{};
  std::string tilt_kind;
  std::string frame;
  std::array<double, 4> basket{}; // x, y, z (m), yaw (rad) in frame.
  std::map<std::string, double> start;
  trajectory_msgs::msg::JointTrajectory trajectory;
  std::vector<std::string> segment_names;
  std::vector<double> segment_end_times;
  double hold_start{}, hold_end{};
  std::map<std::string, std::string> settings;
  std::string generated;
  std::vector<std::string> generator;

  std::vector<rclcpp::Parameter> to_parameters(const std::string & prefix = "pour_fixed") const;
  static std::optional<PourFixedTrajectory> from_parameters(
      const std::vector<rclcpp::Parameter> & parameters, std::string & reason,
      const std::string & prefix = "pour_fixed");
};

geometry_msgs::msg::Pose return_via_pose(const geometry_msgs::msg::Pose & rise,
    const geometry_msgs::msg::Pose & home, double fraction, double raise, double untilt);

void scale_time(trajectory_msgs::msg::JointTrajectory & trajectory, double scale);

void replace_constant_joints(trajectory_msgs::msg::JointTrajectory & trajectory,
    const std::map<std::string, double> & measured, const std::vector<std::string> & right_joints);

// Settings that shape the stored sweep path: pour.*
// speeds.pour.*, speeds.override, joint limits and the planning keys. Other stored names are ignored.
bool pour_setting(const std::string & name);

std::string settings_mismatch(const std::map<std::string, std::string> & stored,
    const std::map<std::string, std::string> & live);

std::map<std::string, std::string> settings_snapshot(
    const std::vector<rclcpp::Parameter> & parameters);

void write_parameter_file(const std::string & path, const std::string & node_name,
    const PourFixedTrajectory & trajectory);

trajectory_msgs::msg::JointTrajectory assemble_pour_fixed_path(
    const trajectory_msgs::msg::JointTrajectory & front,
    const trajectory_msgs::msg::JointTrajectory & back,
    const std::vector<std::string> & joint_names, const std::map<std::string, double> & start,
    double hold_duration);
} // namespace demo_1f

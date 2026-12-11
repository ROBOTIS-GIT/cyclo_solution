#pragma once
#include "demo_1f/runtime/speeds.hpp"
#include <string>
#include <vector>

namespace demo_1f {
// Saved cup source for FIND_CUP and the cup view: the left wrist rim at the initial pose.
inline constexpr char kCupSource[] = "wrist_left_init";

struct ApproachConfig {
  double cup_height{.165}, inner_radius{.045}, wall_thickness{.005};
  double scene_radius{.044}, scene_margin{.01}; // MoveIt cup: rim outer radius + min(error, margin).
  double max_age{30.0}, observation_timeout{2}, max_position_error{.15}; // Saved head BODY lifetime.
  double tcp_roll_limit_deg{30}, tcp_pitch_limit_deg{40};
  double tcp_pitch_min_deg{0};
  bool tcp_pitch_downward_only{true};
  bool tcp_yaw_inward_only{true};
  double tcp_yaw_deg{-45}, tcp_yaw_limit_deg{0}; // Left-hand heading, mirrored right; 0 = free.
  std::vector<double> offset_xy{0, 0};
  double offset_z{0}; // TCP target offset in planning frame; does not change cup geometry.
  bool fixed_pose{true};       // MOVE_TO_OBSERVE tries a full-pose Pilz PTP before the OMPL range goal.
  double tcp_pitch_deg{40};    // Fixed-pose downward pitch.
  double forward_offset{.025}; // Horizontal TCP target shift along the nominal hand heading, meters.
  double refine_pitch_step_deg{5.0}, refine_max_correction{.12};
  double refine_view_wait{1.0}; // Fresh images without stability progress before changing view.
  double refine_clearance{.05}, refine_wait{3.0};
  double refine_search_timeout{15.0}; // Includes observation and pitch planning/execution.
  double refine_lower_distance{.03};
  double refine_gripper_open{0.0};
  double refine_pitch_ceiling_deg{75.0};
  bool refine_observe{true}; // false: open at the approach pose without wrist rim observation.
  // Wrist rim check before the in-place release: off, log (judge only) or on (judge and act).
  std::string cup_check{"off"};
  std::vector<double> cup_check_baseline_xy{.001, -.005}; // Rim offset of an unmoved cup, m.
  double cup_check_release_max{.010}, cup_check_correct_max{.030}; // Offset limits, m.
  int cup_check_frames{10}, cup_check_min_found{6};
  int cup_check_min_absent{3}; // ABSENT frames to stop when too few are FOUND; else UNCLEAR.
  double cup_check_wait{1.0}; // s to collect frames.
  double cup_check_agree{.003}; // Max gap of two re-checked corrections, m.
  // Cup view (APPROACH_CUP): PTP to a pose that sees the rim past the held cell, measure the cup
  // again with wrist_cup_init (xy only), then LIN to the release pose. No usable new cup:
  // CUP_VIEW_FAILED (TaskManager recovery from the initial pose). off or on; fixed PTP mode only.
  std::string cup_view{"off"};
  double cup_view_pitch_deg{70};  // Downward hand pitch at the view pose, same heading as tcp_yaw_deg.
  double cup_view_back{.188};     // TCP this far behind the saved rim along the heading, m.
  double cup_view_up{.037};       // TCP this far above the saved rim, m.
  double cup_view_wait{3.0};      // s for one new VALID frame; none: CUP_VIEW_FAILED.
  double cup_view_max_shift{.15}; // A new cup farther than this from the saved one: CUP_VIEW_FAILED, m.
  std::string other_arm_return_sequence{}; // motion_sequences name; empty: approach arm moves alone
  std::string place_return_sequence{}; // Right return beside PLACE_CUP; empty: other_arm_return_sequence
  bool independent_return{true}; // demo.independent_return: the return runs as a side operation
  // Loaded from speeds.yaml.
  double travel_scale{}, travel_acceleration{};
  double refine_speed{}, refine_acceleration{};
  double refine_correction_speed{}, refine_correction_acceleration{};
  double gripper_scale{}, gripper_acceleration{};
  MotionScale view_line; // Cup view -> release LIN.
  MotionScale view_travel; // PTP to the cup view, holding the cell.
  std::string validate(const std::string & arm) const;
};

ApproachConfig load_approach_config(rclcpp::Node & node, const SpeedConfig & speeds);
struct Config;
// Empty when both independent right returns (APPROACH_CUP, PLACE_CUP) are valid right-arm joint sequences.
std::string independent_return_error(const Config & robot, const ApproachConfig & config);
// Empty when the named sequence is valid with left-arm joint steps only (cup recovery via).
std::string left_joint_sequence_error(const Config & robot, const std::string & name);
} // namespace demo_1f

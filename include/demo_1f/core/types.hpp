#pragma once

#include <chrono>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace demo_1f {
using Clock = std::chrono::steady_clock;
using TimePoint = Clock::time_point;

inline double elapsed(TimePoint start) {
  return std::chrono::duration<double>(Clock::now() - start).count();
}

enum class ExecutionState {
  Idle,
  Running,
  Cancelling,
  Succeeded,
  Failed,
  Cancelled,
  StopUnconfirmed
};
const char * to_string(ExecutionState state);

struct ExecutionResult {
  ExecutionState state{ExecutionState::Idle};
  std::string code;
  std::string detail;
  std::string phase;
  std::string last_completed_step;
  bool retryable_before_motion{false};
  bool motion_sent{false}; // The side or stored path was dispatched and motion is possible.
  bool goal_response_pending{false}; // The side controller may still reject the sent goal.
};

struct MotionLimits {
  double velocity{2.0};
  double acceleration{2.0};
  double jerk{4.0};
};

struct ArmConfig {
  std::string name;
  std::string group;
  std::string tcp;
  std::string trajectory_action;
  std::string trajectory_topic;
  std::string gripper_joint;
  std::vector<std::string> joints;
};

struct CartesianPointPath {
  geometry_msgs::msg::Vector3 offset; // Point fixed in the TCP frame.
  geometry_msgs::msg::Point start, end; // Expected line in the planning frame.
  double tolerance;

  bool operator==(const CartesianPointPath & other) const {
    return offset == other.offset && start == other.start && end == other.end &&
           tolerance == other.tolerance;
  }
};

struct Step {
  std::string name;
  // joint: MoveIt PTP; linear: MoveIt LIN; gripper: controller command; wait: timer.
  std::string type;
  std::string arm;
  std::vector<double> target;
  std::string frame;
  double duration{1.0};
  double min_duration{0.0};     // Optional minimum execution duration (s) for planned moves.
  double timeout{15.0};
  double tolerance{0.02};       // Measured completion tolerance.
  double planning_tolerance{0}; // Optional tighter joint planning goal; zero inherits tolerance.
  // dual_joint: both arms in one synchronized MoveIt plan; grippers hold position.
  std::vector<double> left_target{};
  std::vector<double> right_target{};
  // joint_gripper: receiver arm + gripper in the SAME trajectory/controller goal.
  // dual_joint_gripper: both arm targets plus the selected arm's gripper target.
  std::vector<double> gripper_target{};
  // Zero scales inherit the global setting. Blending is only for coordinated arm moves.
  double velocity_scale{0.0};
  double acceleration_scale{0.0};
  bool blend_with_next{false};
  // pose only: constrain TCP XYZ; let OMPL choose the end-effector orientation.
  bool position_only{false};
  double orientation_slack{0};          // OMPL goal rotation-vector component tolerance (radians).
  double planning_time{0};              // Zero inherits global MoveIt planning timeout.
  double tcp_path_margin{0};            // TCP bounding box around start/goal, meters.
  std::optional<double> tcp_path_min_z; // Planning-frame floor; clips only the box bottom.
  double tcp_roll_limit{
      0}; // Goal/completion radians; zero disables. SG2 hand axes in planning_frame.
  double tcp_yaw_limit{0};         // Goal yaw tolerance around target heading; radians.
  double tcp_pitch_limit{0};       // Radians; zero disables pitch restriction.
  double tcp_pitch_min{0};         // Optional downward-only minimum elevation magnitude, radians.
  bool tcp_yaw_inward_only{false}; // Goal/completion: left -90..0, right 0..90 degrees.
  bool tcp_pitch_downward_only{false}; // Positive body ZYX pitch points the hand down.
  // joint_group: named MoveIt group with explicit joint targets (head/lift initialization).
  std::string group{};
  std::vector<std::string> joint_names{};
  // Gripper only: wait for command duration without checking physical closure.
  bool gripper_wait_only{false};
  // Gripper only: the other arm's gripper moves in the same profile (topic command); completion
  // waits for it to stop, not to reach this target (it may stop on a held object).
  std::vector<double> other_gripper_target{};
  // Optional planner override (e.g. pilz_industrial_motion_planner + PTP for dual_joint).
  std::string pipeline{}, planner{};
  // joint only: after a planning failure with the arm unmoved, plan again with this planner up
  // to fallback_attempts times (zero = no fallback). The step timeout covers every attempt.
  std::string fallback_pipeline{}, fallback_planner{};
  int fallback_attempts{0};
  std::string hold_arm{}; // Optional dual_joint path corridor around this arm's nominal goal.
  double hold_tolerance{0.001}; // Radians per joint; checked before and after smoothing.
  bool joint_line{false}; // dual_joint(_gripper): straight joint segment from the planned start, no planner.
  bool joint_line_replan{false}; // joint_line: on a smoothed-path collision, plan the bundle once with OMPL.
  // Smoothed-path validation only: scene ACM allowances for these objects are ignored here.
  std::vector<std::string> strict_objects{};
  // Gripper only: false skips smoothed-path collision checks (limits and bounds still checked).
  bool collision_check{true};
  // Smoothing: keep only the planned segment's endpoints; enter it straight in joint space.
  bool endpoints_only{false};
  bool exit_along_line{false}; // endpoints_only step: leave its end knot along its own direction (no stop).
  double tcp_line_tolerance{0}; // >0: smoothed TCP stays this close to the start-goal line.
  double tcp_drop_tolerance{0}; // >0: smoothed TCP never this far below the lower segment end.
  std::optional<CartesianPointPath> point_path; // Check a point attached to the TCP after smoothing.
};

struct MotionSequence {
  std::string direction;
  std::string giver;
  std::string receiver;
  std::vector<Step> steps;
  std::string validation_error;
};

struct Config {
  std::string planning_frame{"base_link"};
  std::string joint_states_topic{"/joint_states"};
  std::string move_group_action{"/move_action"};
  std::string pipeline{"pilz_industrial_motion_planner"};
  std::string gripper_transport{"topic"};
  std::string coordinated_group{"handover_arms"};
  std::string coordinated_pipeline{"ompl"};
  std::string coordinated_planner{"RRTConnectkConfigDefault"};
  double state_max_age{0.5};
  double tf_max_age{0.5};
  double settle_time{0.25};
  double cancel_timeout{3.0};
  // Loaded from speeds.yaml.
  double velocity_scale{};
  double acceleration_scale{};
  double planning_time{5.0};
  int ompl_planning_attempts{3}; // Shared time budget; compare joint-space path lengths.
  double pose_position_tolerance{0.005};
  double pose_orientation_tolerance{0.03};
  double stopped_velocity{0.03};
  std::string gripper_stop_mode{"position_window"};
  bool require_passive_gripper_stationary{true};
  double gripper_stop_window{0.5};
  double gripper_completion_window{
      0};                        // Zero inherits stop window; cancellation always uses stop window.
  double gripper_settle_time{0}; // Zero inherits general settle time.
  double arm_settle_time{0}; // Normal arm completion only; zero inherits settle_time.
  double gripper_stop_position_tolerance{0.004};
  double gripper_goal_tolerance{0.004};
  double gripper_stop_max_gap{0.1};
  bool require_tcp_tf{true};
  bool tf_spin_thread{false}; // True: TF received on tf2_ros's own thread, not the node executor.
  bool smooth_motion{false};
  std::string handover_return_sequence;
  std::string cup_back_return_sequence;
  double path_simplification_tolerance{0.002};
  double trajectory_sample_period{0.01};
  double continuous_start_tolerance{0.01};
  double held_gripper_start_tolerance{0}; // Zero inherits continuous_start_tolerance.
  bool cup_handover_continuous{false}; // Left->right cup handover: ready + insert as one path.
  double cup_handover_insert_line_tolerance{0.006}; // Receiver TCP off the insert line (m).
  double side_pair_step{0.05}; // rad: largest joint change between pair-checked path samples.
  double collision_check_step{0}; // rad between collision-checked path samples; 0 = every sample.
  std::map<std::string, MotionLimits> motion_limits;
  std::map<std::string, ArmConfig> arms;
  std::map<std::string, MotionSequence> motion_sequences;
};

// The arm whose gripper a gripper step moves through other_gripper_target, if any.
inline const std::string * other_gripper_side(const Config & config, const Step & step) {
  if (step.type != "gripper" || step.other_gripper_target.empty()) return nullptr;
  for (const auto & [side, arm] : config.arms) {
    (void)arm;
    if (side != step.arm) return &side;
  }
  return nullptr;
}

struct JointObservation {
  double position{0.0};
  std::optional<double> velocity;
  std::optional<double> effort;
  int64_t stamp_ns{0};
  TimePoint received;
  // Only populated after a contiguous gripper position window is complete.
  // Keep the original reported velocity above for diagnostics.
  std::optional<double> position_window_span;
  TimePoint position_window_start{};
  std::optional<double> completion_window_span;
  TimePoint completion_window_start{};
};

struct Snapshot {
  std::map<std::string, JointObservation> joints;
  std::string task_state{"IDLE"};
  std::string direction;
  std::string phase{"IDLE"};
  std::string last_completed_step;
  ExecutionResult execution;
  std::string error_code;
  std::string detail;
};
} // namespace demo_1f

#include "demo_1f/runtime/config.hpp"
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace demo_1f {
const char * to_string(ExecutionState s) {
  switch (s) {
  case ExecutionState::Idle:
    return "IDLE";
  case ExecutionState::Running:
    return "RUNNING";
  case ExecutionState::Cancelling:
    return "CANCELLING";
  case ExecutionState::Succeeded:
    return "SUCCEEDED";
  case ExecutionState::Failed:
    return "FAILED";
  case ExecutionState::Cancelled:
    return "CANCELLED";
  case ExecutionState::StopUnconfirmed:
    return "STOP_UNCONFIRMED";
  }
  return "UNKNOWN";
}

std::string validate_motion_sequence(const MotionSequence & sequence, const Config & config) {
  if (sequence.steps.empty()) {
    return "No taught steps configured";
  }
  std::set<std::string> names;
  for (const auto & step : sequence.steps) {
    const std::string prefix = step.name + ": ";
    if (step.name.empty() || !names.insert(step.name).second) {
      return prefix + "Duplicate/empty step name";
    }
    if (!std::isfinite(step.planning_time) || step.planning_time < 0 ||
        step.planning_time >= step.timeout) {
      return prefix + "Planning time must be zero (inherit) or positive and below timeout";
    }
    if (!std::isfinite(step.velocity_scale) || step.velocity_scale < 0 || step.velocity_scale > 1 ||
        !std::isfinite(step.acceleration_scale) || step.acceleration_scale < 0 ||
        step.acceleration_scale > 1) {
      return prefix + "Per-step scales must be zero (inherit) or in (0, 1]";
    }
    if (!std::isfinite(step.timeout) || step.timeout <= 0 || !std::isfinite(step.duration) ||
        step.duration <= 0 || !std::isfinite(step.tolerance) || step.tolerance <= 0) {
      return prefix + "Duration, timeout and tolerance must be positive and finite";
    }
    if (!std::isfinite(step.planning_tolerance) || step.planning_tolerance < 0 ||
        step.planning_tolerance > step.tolerance) {
      return prefix +
             "Planning tolerance must be zero (inherit) or no larger than completion tolerance";
    }
    if (step.pipeline.empty() != step.planner.empty()) {
      return prefix + "Planner override needs both pipeline and planner";
    }
    const bool fallback_named = !step.fallback_pipeline.empty() || !step.fallback_planner.empty();
    if (step.fallback_attempts < 0 || step.fallback_attempts > 5) {
      return prefix + "Fallback attempts must be in [0, 5]";
    }
    if ((fallback_named || step.fallback_attempts > 0) &&
        (step.type != "joint" || step.fallback_pipeline.empty() ||
            step.fallback_planner.empty() || step.fallback_attempts == 0)) {
      return prefix + "Planner fallback needs a joint step, pipeline, planner and attempts";
    }
    if (step.gripper_wait_only && step.type != "gripper") {
      return prefix + "Gripper wait-only completion requires a gripper step";
    }
    if (!step.other_gripper_target.empty() &&
        (step.type != "gripper" || step.gripper_wait_only || config.arms.size() != 2 ||
            step.other_gripper_target.size() != 1 ||
            !std::isfinite(step.other_gripper_target[0]))) {
      return prefix + "Other gripper target needs one finite value on a non-wait-only gripper step";
    }
    if (!step.collision_check && step.type != "gripper") {
      return prefix + "collision_check: false requires a gripper step";
    }
    if (step.position_only && step.type != "pose") {
      return prefix + "Position-only goals require a pose step";
    }
    if (!std::isfinite(step.tcp_roll_limit) || step.tcp_roll_limit < 0 ||
        (step.tcp_roll_limit > 0 && (!step.position_only || step.tcp_roll_limit <= M_PI / 180 ||
                                        step.tcp_roll_limit > M_PI / 2))) {
      return "Invalid TCP roll bounds; only position-only pose steps support roll constraints";
    }
    if ((step.tcp_pitch_downward_only && step.tcp_pitch_limit <= 0) ||
        !std::isfinite(step.tcp_pitch_limit) || step.tcp_pitch_limit < 0 ||
        (step.tcp_pitch_limit > 0 && (!step.position_only || step.tcp_pitch_limit <= M_PI / 180 ||
                                         step.tcp_pitch_limit >= M_PI / 2))) {
      return "Invalid TCP pitch bounds; only position-only pose steps support tilt constraints";
    }
    if (!std::isfinite(step.tcp_pitch_min) || step.tcp_pitch_min < 0 ||
        (step.tcp_pitch_min > 0 &&
            (!step.tcp_pitch_downward_only ||
                step.tcp_pitch_min + 2 * M_PI / 180 >= step.tcp_pitch_limit))) {
      return "Invalid minimum downward TCP pitch";
    }
    if (!std::isfinite(step.tcp_yaw_limit) || step.tcp_yaw_limit < 0 ||
        (step.tcp_yaw_limit > 0 && (!step.position_only || step.tcp_yaw_limit <= M_PI / 180 ||
                                       step.tcp_yaw_limit > M_PI))) {
      return "Invalid target TCP yaw tolerance";
    }
    if (step.tcp_yaw_inward_only &&
        (!step.position_only || (step.arm != "left" && step.arm != "right"))) {
      return "Inward TCP yaw requires a left/right position-only pose step";
    }
    if (!step.hold_arm.empty() &&
        (step.type != "dual_joint" || !config.arms.count(step.hold_arm) ||
            (step.hold_arm != "left" && step.hold_arm != "right") ||
            !std::isfinite(step.hold_tolerance) || step.hold_tolerance <= 0 ||
            step.hold_tolerance > 0.01)) {
      return prefix + "Held arm requires dual_joint, a known arm and tolerance in (0, 0.01] rad";
    }
    if (step.joint_line_replan && !step.joint_line) {
      return prefix + "Joint line replan requires joint_line";
    }
    if (step.joint_line && ((step.type != "dual_joint" && step.type != "dual_joint_gripper") ||
                               !step.pipeline.empty() ||
                               !step.planner.empty() || fallback_named ||
                               step.fallback_attempts != 0)) {
      return prefix +
             "Joint line requires dual_joint(_gripper) without planner or fallback settings";
    }
    if (step.type == "wait") {
      if (step.timeout < step.duration) {
        return prefix + "Timeout is shorter than wait";
      }
      continue;
    }
    if (step.type == "dual_joint" || step.type == "dual_joint_gripper") {
      if (config.coordinated_group.empty()) {
        return prefix + "Missing coordinated planning group";
      }
      for (const auto & side : {std::string("left"), std::string("right")}) {
        const auto & target = side == "left" ? step.left_target : step.right_target;
        if (config.arms.count(side) == 0 || target.size() != config.arms.at(side).joints.size()) {
          return prefix + "Missing calibrated dual-arm target: " + side;
        }
        for (double value : target) {
          if (!std::isfinite(value)) {
            return prefix + "Non-finite target";
          }
        }
      }
      if (step.type == "dual_joint_gripper") {
        if (config.arms.count(step.arm) == 0) {
          return prefix + "Unknown gripper arm";
        }
        if (step.gripper_target.size() != 1 || !std::isfinite(step.gripper_target[0])) {
          return prefix + "Missing gripper target";
        }
      }
      continue;
    }
    if (step.type == "joint_group") {
      const std::set<std::string> joints(step.joint_names.begin(), step.joint_names.end());
      if (step.group.empty() || step.joint_names.empty() || joints.count("") ||
          joints.size() != step.joint_names.size() || step.target.size() != joints.size()) {
        return prefix + "Missing/duplicate joint group targets";
      }
      for (double value : step.target) {
        if (!std::isfinite(value)) return prefix + "Non-finite joint group target";
      }
      continue;
    }
    if (config.arms.count(step.arm) == 0) {
      return prefix + "Unknown arm";
    }
    size_t count = 0;
    if (step.type == "joint" || step.type == "joint_gripper") {
      count = config.arms.at(step.arm).joints.size();
    } else if ((step.type == "linear" || step.type == "pose")) {
      count = 7;
    } else if (step.type == "gripper") {
      count = 1;
    } else {
      return prefix + "Unknown motion type";
    }
    if (step.target.size() != count) {
      return prefix + "Missing calibrated target (expected " + std::to_string(count) + " values)";
    }
    for (double value : step.target) {
      if (!std::isfinite(value)) {
        return prefix + "Non-finite target";
      }
    }
    if (step.type == "joint_gripper" &&
        (config.coordinated_group.empty() || step.gripper_target.size() != 1 ||
            !std::isfinite(step.gripper_target[0]))) {
      return prefix + "Missing gripper target or coordinated group";
    }
    if ((step.type == "linear" || step.type == "pose")) {
      if (step.frame.empty()) {
        return prefix + "Missing reference frame";
      }
      double norm = 0;
      for (size_t i = 3; i < 7; ++i) {
        norm += step.target[i] * step.target[i];
      }
      if (std::abs(norm - 1.0) > 0.01) {
        return prefix + "Quaternion must be normalized";
      }
    }
    if (step.type == "gripper" && step.timeout <= step.duration + config.settle_time) {
      return prefix + "Timeout must allow motion and settling";
    }
  }
  const auto & steps = sequence.steps;
  const auto coordinated = [](const Step & step) {
    return step.type == "dual_joint" || step.type == "dual_joint_gripper";
  };
  const char * blend_error = "Only adjacent coordinated arm moves (or one straight pose step into "
                             "joint lines) can be blended with smooth_motion enabled";
  // Blended bundle: coordinated moves only, or the executor's mixed path (straight pose, joint lines).
  for (size_t first = 0; first < steps.size();) {
    size_t last = first;
    while (last < steps.size() && steps[last].blend_with_next) ++last;
    if (last == first) {
      ++first;
      continue;
    }
    if (!config.smooth_motion || last == steps.size()) {
      return blend_error;
    }
    const auto begin = steps.begin() + first, end = steps.begin() + last + 1;
    const bool all_coordinated = std::all_of(begin, end, coordinated);
    const bool mixed = begin->type == "pose" && begin->endpoints_only &&
        begin->tcp_path_margin <= 0 && std::all_of(begin + 1, end, [&](const Step & step) {
          return coordinated(step) && step.joint_line;
        });
    if (!all_coordinated && !mixed) {
      return blend_error;
    }
    first = last + 1;
  }
  return {};
}

namespace {
std::string handover_line_error(const MotionSequence & sequence) {
  const auto & steps = sequence.steps;
  for (auto step = steps.begin(); step != steps.end(); ++step) {
    if (!step->exit_along_line) continue;
    const auto next = step + 1;
    if (step->type != "joint" || next == steps.end() || next->type != "joint" ||
        next->arm != step->arm) {
      return step->name + ": exit_along_line requires two adjacent joint steps of the same arm";
    }
  }
  return {};
}
} // namespace

std::string handover_return_error(const Config & config, bool independent_return) {
  const auto & name = config.handover_return_sequence;
  if (name.empty()) return {};
  if (name != "handover_right_return") return "expected handover_right_return";
  if (!config.smooth_motion || !independent_return) {
    return "requires smooth_motion and demo.independent_return";
  }
  const auto check = [&](const std::string & key, const std::string & arm) -> std::string {
    const auto found = config.motion_sequences.find(key);
    if (found == config.motion_sequences.end()) return key + " is not loaded";
    const auto & sequence = found->second;
    auto error = sequence.validation_error;
    if (error.empty()) error = validate_motion_sequence(sequence, config);
    if (error.empty()) error = handover_line_error(sequence);
    if (!error.empty()) return key + ": " + error;
    if (!std::all_of(sequence.steps.begin(), sequence.steps.end(), [&](const Step & step) {
          return step.type == "joint" && step.arm == arm;
        })) {
      return key + " requires " + arm + "-arm joint steps";
    }
    if (arm == "right" && !sequence.steps.front().exit_along_line) {
      return key + " requires exit_along_line on its first step";
    }
    if (arm == "left" &&
        (sequence.steps.size() != 1 || sequence.steps.front().name != "left_retreat")) {
      return key + " requires one left_retreat step";
    }
    return {};
  };
  auto error = check(name, "right");
  return error.empty() ? check("handover_left_retreat", "left") : error;
}

std::string cup_back_return_error(const Config & config, bool independent_return) {
  const auto & name = config.cup_back_return_sequence;
  if (name.empty()) return {};
  if (name != "cup_back_right_return") return "expected cup_back_right_return";
  if (!config.smooth_motion || !independent_return) {
    return "requires smooth_motion and demo.independent_return";
  }
  const auto release = config.motion_sequences.find("cup_right_to_left_release");
  if (release == config.motion_sequences.end() || !release->second.validation_error.empty() ||
      !validate_motion_sequence(release->second, config).empty()) {
    return "cup_right_to_left_release is missing or invalid";
  }
  const auto & release_steps = release->second.steps;
  if (release_steps.size() < 2 || release_steps[0].name != "giver_release" ||
      release_steps[0].type != "gripper" || release_steps[0].arm != "right" ||
      release_steps[0].gripper_wait_only || release_steps[1].name != "cup_retreat" ||
      release_steps[1].type != "linear" || release_steps[1].arm != "right" ||
      std::any_of(release_steps.begin() + 2, release_steps.end(), [](const Step & step) {
        return step.name != "giver_via" && step.name != "giver_home";
      })) {
    return "cup_right_to_left_release must start with right giver_release then right cup_retreat";
  }
  const auto it = config.motion_sequences.find(name);
  if (it == config.motion_sequences.end()) return name + " is not loaded";
  const auto & sequence = it->second;
  auto error = sequence.validation_error;
  if (error.empty()) error = validate_motion_sequence(sequence, config);
  if (error.empty()) error = handover_line_error(sequence);
  if (!error.empty()) return name + ": " + error;
  const auto & steps = sequence.steps;
  if (steps.size() < 2 || steps.front().name != "cup_exit" || steps.back().name != "giver_home" ||
      !steps[0].exit_along_line || !steps[0].endpoints_only ||
      !std::all_of(steps.begin(), steps.end(), [](const Step & step) {
        return step.type == "joint" && step.arm == "right";
      })) {
    return name + " requires right joint cup_exit (exit_along_line) first and right joint giver_home last";
  }
  if (!steps[0].strict_objects.empty()) return name + " does not allow strict_objects on cup_exit";
  return {};
}

Config load_config(rclcpp::Node & node, const SpeedConfig & speeds) {
  Config c;
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  auto text = [&](const std::string & key, const std::string & value) {
    return node.declare_parameter<std::string>(key, value, descriptor);
  };
  auto number = [&](const std::string & key, double value) {
    double result = node.declare_parameter<double>(key, value, descriptor);
    if (!std::isfinite(result) || result <= 0) {
      throw std::invalid_argument(key + " must be positive and finite");
    }
    return result;
  };
  c.planning_frame = text("planning_frame", c.planning_frame);
  c.joint_states_topic = text("joint_states_topic", c.joint_states_topic);
  c.move_group_action = text("move_group_action", c.move_group_action);
  c.pipeline = text("planning_pipeline", c.pipeline);
  c.gripper_transport = text("gripper_transport", c.gripper_transport);
  c.coordinated_group = text("coordinated_group", c.coordinated_group);
  c.coordinated_pipeline = text("coordinated_pipeline", c.coordinated_pipeline);
  c.coordinated_planner = text("coordinated_planner", c.coordinated_planner);
  if (c.gripper_transport != "topic" && c.gripper_transport != "action") {
    throw std::invalid_argument("gripper_transport must be topic or action");
  }
  c.state_max_age = number("state_max_age", c.state_max_age);
  c.tf_max_age = number("tf_max_age", c.tf_max_age);
  c.settle_time = number("settle_time", c.settle_time);
  c.cancel_timeout = number("cancel_timeout", c.cancel_timeout);
  const auto defaults = speeds.resolve("default");
  c.velocity_scale = defaults.velocity;
  c.acceleration_scale = defaults.acceleration;
  c.planning_time = number("planning_time", c.planning_time);
  c.ompl_planning_attempts = node.declare_parameter<int>(
      "ompl_planning_attempts", c.ompl_planning_attempts, descriptor);
  if (c.ompl_planning_attempts < 1 || c.ompl_planning_attempts > 8) {
    throw std::invalid_argument("ompl_planning_attempts must be in [1, 8]");
  }
  c.pose_position_tolerance = number("pose_position_tolerance", c.pose_position_tolerance);
  c.pose_orientation_tolerance = number("pose_orientation_tolerance", c.pose_orientation_tolerance);
  c.stopped_velocity = number("stopped_velocity", c.stopped_velocity);
  c.gripper_stop_mode = text("gripper_stop_mode", c.gripper_stop_mode);
  c.require_passive_gripper_stationary = node.declare_parameter<bool>(
      "require_passive_gripper_stationary", c.require_passive_gripper_stationary, descriptor);
  if (c.gripper_stop_mode != "position_window" && c.gripper_stop_mode != "velocity") {
    throw std::invalid_argument("gripper_stop_mode must be position_window or velocity");
  }
  c.gripper_stop_window = number("gripper_stop_window", c.gripper_stop_window);
  c.gripper_completion_window = node.declare_parameter<double>(
      "gripper_completion_window", c.gripper_completion_window, descriptor);
  c.gripper_settle_time =
      node.declare_parameter<double>("gripper_settle_time", c.gripper_settle_time, descriptor);
  c.gripper_stop_position_tolerance =
      number("gripper_stop_position_tolerance", c.gripper_stop_position_tolerance);
  c.gripper_goal_tolerance = number("gripper_goal_tolerance", c.gripper_goal_tolerance);
  c.gripper_stop_max_gap = number("gripper_stop_max_gap", c.gripper_stop_max_gap);
  if (c.gripper_stop_max_gap >= c.gripper_stop_window) {
    throw std::invalid_argument("gripper_stop_max_gap must be less than gripper_stop_window");
  }
  if (!std::isfinite(c.gripper_completion_window) || c.gripper_completion_window < 0 ||
      (c.gripper_completion_window > 0 &&
          (c.gripper_completion_window > c.gripper_stop_window ||
              c.gripper_completion_window <= c.gripper_stop_max_gap)) ||
      !std::isfinite(c.gripper_settle_time) || c.gripper_settle_time < 0 ||
      c.gripper_settle_time > c.settle_time) {
    throw std::invalid_argument("Invalid gripper normal completion timing");
  }
  c.arm_settle_time =
      node.declare_parameter<double>("arm_settle_time", c.arm_settle_time, descriptor);
  if (!std::isfinite(c.arm_settle_time) || c.arm_settle_time < 0 ||
      c.arm_settle_time > c.settle_time) {
    throw std::invalid_argument("arm_settle_time must be in [0, settle_time]");
  }
  c.require_tcp_tf = node.declare_parameter<bool>("require_tcp_tf", true, descriptor);
  c.tf_spin_thread = node.declare_parameter<bool>("tf_spin_thread", c.tf_spin_thread, descriptor);
  c.smooth_motion = node.declare_parameter<bool>("smooth_motion", c.smooth_motion, descriptor);
  c.handover_return_sequence = text("handover_return_sequence", c.handover_return_sequence);
  c.cup_back_return_sequence = text("cup_back_return_sequence", c.cup_back_return_sequence);
  c.path_simplification_tolerance =
      number("path_simplification_tolerance", c.path_simplification_tolerance);
  c.trajectory_sample_period = number("trajectory_sample_period", c.trajectory_sample_period);
  c.continuous_start_tolerance = number("continuous_start_tolerance", c.continuous_start_tolerance);
  c.cup_handover_continuous = node.declare_parameter<bool>(
      "cup_handover_continuous", c.cup_handover_continuous, descriptor);
  c.cup_handover_insert_line_tolerance =
      number("cup_handover_insert_line_tolerance", c.cup_handover_insert_line_tolerance);
  c.side_pair_step = number("side_pair_step", c.side_pair_step);
  c.collision_check_step = node.declare_parameter<double>(
      "collision_check_step", c.collision_check_step, descriptor);
  if (!std::isfinite(c.collision_check_step) || c.collision_check_step < 0 ||
      c.collision_check_step > 0.02) {
    throw std::invalid_argument("collision_check_step must be 0 (every sample) to 0.02 rad");
  }
  c.held_gripper_start_tolerance = node.declare_parameter<double>(
      "held_gripper_start_tolerance", c.held_gripper_start_tolerance, descriptor);
  if (!std::isfinite(c.held_gripper_start_tolerance) || c.held_gripper_start_tolerance < 0) {
    throw std::invalid_argument("held_gripper_start_tolerance must be finite and not negative");
  }
  if (c.trajectory_sample_period > 0.02) {
    throw std::invalid_argument("trajectory_sample_period must not exceed 0.02 s");
  }
  for (const std::string side : {"left", "right"}) {
    ArmConfig a;
    a.name = side;
    const std::string suffix = side == "left" ? "l" : "r";
    const std::string p = "arms." + side + ".";
    a.group = text(p + "group", "arm_" + suffix);
    a.tcp = text(p + "tcp", "gripper_" + suffix + "_tcp");
    a.gripper_joint = text(p + "gripper_joint", "gripper_" + suffix + "_joint1");
    a.trajectory_action =
        text(p + "trajectory_action", "/arm_" + suffix + "_controller/follow_joint_trajectory");
    a.trajectory_topic = text(p + "trajectory_topic",
        "/leader/joint_trajectory_command_broadcaster_" + side + "/joint_trajectory");
    std::vector<std::string> joints;
    for (int i = 1; i <= 7; ++i) {
      joints.push_back("arm_" + suffix + "_joint" + std::to_string(i));
    }
    a.joints = node.declare_parameter<std::vector<std::string>>(p + "joints", joints, descriptor);
    const std::set<std::string> unique(a.joints.begin(), a.joints.end());
    if (a.joints.empty() || unique.size() != a.joints.size() || unique.count("") ||
        a.group.empty() || a.tcp.empty() || a.gripper_joint.empty() ||
        unique.count(a.gripper_joint)) {
      throw std::invalid_argument(p + "invalid group/joints/TCP/gripper configuration");
    }
    c.arms.emplace(side, a);
    auto controlled = a.joints;
    controlled.push_back(a.gripper_joint);
    for (const auto & joint : controlled) {
      const std::string limit = "robot_description_planning.joint_limits." + joint + ".";
      MotionLimits limits;
      limits.velocity = number(limit + "max_velocity", limits.velocity);
      limits.acceleration = number(limit + "max_acceleration", limits.acceleration);
      limits.jerk = number(limit + "max_jerk", limits.jerk);
      c.motion_limits.emplace(joint, limits);
    }
  }
  // cup_<giver>_to_<receiver> runs up to the receiver closing; *_release follows the scene swap.
  for (const std::string direction : {"look_right", "look_left", "look_middle",
           "left_to_right", "right_to_left", "initial_pose", "recovery_pose",
           "cup_left_to_right", "cup_left_to_right_grasp", "cup_left_to_right_release",
           "cup_left_to_right_continuous",
           "cup_right_to_left", "cup_right_to_left_grasp",
           "cup_right_to_left_release", "right_return", "cup_right_return", "left_return",
           "place_left_return", "handover_right_return", "handover_left_retreat",
           "cup_back_right_return", "left_recover_via"}) {
    MotionSequence sequence;
    sequence.direction = direction;
    const bool from_left = direction.find("left_to_right") != std::string::npos;
    sequence.giver = from_left ? "left" : "right";
    sequence.receiver = from_left ? "right" : "left";
    const std::string p = "motion_sequences." + direction + ".";
    const auto names = node.declare_parameter<std::vector<std::string>>(
        p + "steps", std::vector<std::string>{}, descriptor);
    for (const auto & name : names) {
      Step step;
      step.name = name;
      const auto q = p + name + ".";
      step.type = text(q + "type", "joint");
      step.group = text(q + "group", "");
      step.joint_names = node.declare_parameter<std::vector<std::string>>(
          q + "joint_names", std::vector<std::string>{}, descriptor);
      step.arm = text(q + "arm", "giver");
      if (step.arm == "giver") {
        step.arm = sequence.giver;
      }
      if (step.arm == "receiver") {
        step.arm = sequence.receiver;
      }
      step.target = node.declare_parameter<std::vector<double>>(
          q + "target", std::vector<double>{}, descriptor);
      step.left_target = node.declare_parameter<std::vector<double>>(
          q + "left_target", std::vector<double>{}, descriptor);
      step.right_target = node.declare_parameter<std::vector<double>>(
          q + "right_target", std::vector<double>{}, descriptor);
      step.gripper_target = node.declare_parameter<std::vector<double>>(
          q + "gripper_target", std::vector<double>{}, descriptor);
      step.frame = text(q + "frame", c.planning_frame);
      step.gripper_wait_only = node.declare_parameter<bool>(q + "gripper_wait_only", false, descriptor);
      step.other_gripper_target = node.declare_parameter<std::vector<double>>(
          q + "other_gripper_target", std::vector<double>{}, descriptor);
      step.pipeline = text(q + "pipeline", "");
      step.planner = text(q + "planner", "");
      step.fallback_pipeline = text(q + "fallback_pipeline", "");
      step.fallback_planner = text(q + "fallback_planner", "");
      step.fallback_attempts =
          node.declare_parameter<int>(q + "fallback_attempts", 0, descriptor);
      step.duration = node.declare_parameter<double>(q + "duration", 1.0, descriptor);
      step.min_duration = node.declare_parameter<double>(q + "min_duration", 0.0, descriptor);
      step.timeout = node.declare_parameter<double>(q + "timeout", 15.0, descriptor);
      step.tolerance = node.declare_parameter<double>(q + "tolerance", 0.02, descriptor);
      step.planning_tolerance =
          node.declare_parameter<double>(q + "planning_tolerance", 0.0, descriptor);
      const auto scale = speeds.resolve("sequences." + direction + "." + name);
      step.velocity_scale = scale.velocity;
      step.acceleration_scale = scale.acceleration;
      step.blend_with_next = node.declare_parameter<bool>(q + "blend_with_next", false, descriptor);
      step.hold_arm = text(q + "hold_arm", "");
      step.hold_tolerance = node.declare_parameter<double>(q + "hold_tolerance", 0.001, descriptor);
      step.joint_line = node.declare_parameter<bool>(q + "joint_line", false, descriptor);
      step.joint_line_replan =
          node.declare_parameter<bool>(q + "joint_line_replan", false, descriptor);
      step.exit_along_line = node.declare_parameter<bool>(q + "exit_along_line", false, descriptor);
      if (step.exit_along_line && direction != "handover_right_return" &&
          direction != "cup_back_right_return") {
        throw std::invalid_argument(q + "exit_along_line requires a supported side return sequence");
      }
      step.endpoints_only = step.exit_along_line;
      step.strict_objects = node.declare_parameter<std::vector<std::string>>(
          q + "strict_objects", std::vector<std::string>{}, descriptor);
      step.collision_check = node.declare_parameter<bool>(q + "collision_check", true, descriptor);
      sequence.steps.push_back(step);
    }
    sequence.validation_error = validate_motion_sequence(sequence, c);
    if (sequence.validation_error.empty()) sequence.validation_error = handover_line_error(sequence);
    c.motion_sequences.emplace(direction, sequence);
  }
  return c;
}
} // namespace demo_1f

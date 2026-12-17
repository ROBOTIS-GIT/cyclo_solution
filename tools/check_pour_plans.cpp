#include "pour_mcap_writer.hpp"
#include "demo_1f/motions/common/cup_config.hpp"
#include "demo_1f/motions/pour/cup_pour_motion.hpp"
#include "demo_1f/motions/pour/pour_fixed_trajectory.hpp"
#include "demo_1f/runtime/config.hpp"
#include "demo_1f/runtime/execution/round_trip_path.hpp"
#include "demo_1f/runtime/execution/trajectory_smoother.hpp"
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <ctime>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <thread>
#include <utility>

namespace {
using namespace std::chrono_literals;
using Move = moveit_msgs::action::MoveGroup;
using Codes = moveit_msgs::msg::MoveItErrorCodes;
using demo_1f::Config;
using demo_1f::Step;
using moveit_msgs::msg::RobotTrajectory;

std::string error_name(int code) {
  switch (code) {
    case Codes::SUCCESS: return "SUCCESS";
    case Codes::FAILURE: return "FAILURE";
    case Codes::NO_IK_SOLUTION: return "NO_IK_SOLUTION";
    case Codes::PLANNING_FAILED: return "PLANNING_FAILED";
    case Codes::INVALID_MOTION_PLAN: return "INVALID_MOTION_PLAN";
    case Codes::TIMED_OUT: return "TIMED_OUT";
    case Codes::START_STATE_IN_COLLISION: return "START_STATE_IN_COLLISION";
    case Codes::GOAL_IN_COLLISION: return "GOAL_IN_COLLISION";
    default: return "MoveIt error " + std::to_string(code);
  }
}

template<class Future>
void wait(const rclcpp::Node::SharedPtr & node, Future & future, double seconds) {
  if (rclcpp::spin_until_future_complete(node, future,
          std::chrono::duration<double>(seconds)) != rclcpp::FutureReturnCode::SUCCESS) {
    throw std::runtime_error("Read/planning request timed out or was interrupted");
  }
}

geometry_msgs::msg::Pose pose_message(const Eigen::Isometry3d & transform) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  const Eigen::Quaterniond q(transform.rotation());
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

// Match the ordinary pose/LIN branch of runtime/execution/moveit_goal.cpp.
Move::Goal planning_goal(const Config & config, const moveit_msgs::msg::PlanningScene & scene,
    const moveit_msgs::msg::RobotState & start, const geometry_msgs::msg::Pose & pose,
    const std::string & planner, double speed, double acceleration) {
  Move::Goal goal;
  auto & request = goal.request;
  const auto & arm = config.arms.at("right");
  request.group_name = arm.group;
  request.pipeline_id = config.pipeline;
  request.planner_id = planner;
  request.num_planning_attempts = config.pipeline == "ompl" ? config.ompl_planning_attempts : 1;
  request.allowed_planning_time = config.planning_time;
  request.max_velocity_scaling_factor = speed;
  request.max_acceleration_scaling_factor = acceleration;
  request.start_state = start;
  request.start_state.is_diff = false;
  moveit_msgs::msg::Constraints constraints;
  moveit_msgs::msg::PositionConstraint position;
  position.header.frame_id = config.planning_frame;
  position.link_name = arm.tcp;
  position.weight = 1;
  shape_msgs::msg::SolidPrimitive region;
  region.type = region.SPHERE;
  region.dimensions = {config.pose_position_tolerance};
  position.constraint_region.primitives.push_back(region);
  position.constraint_region.primitive_poses.push_back(pose);
  constraints.position_constraints.push_back(position);
  moveit_msgs::msg::OrientationConstraint orientation;
  orientation.header.frame_id = config.planning_frame;
  orientation.link_name = arm.tcp;
  orientation.orientation = pose.orientation;
  orientation.absolute_x_axis_tolerance = config.pose_orientation_tolerance;
  orientation.absolute_y_axis_tolerance = config.pose_orientation_tolerance;
  orientation.absolute_z_axis_tolerance = config.pose_orientation_tolerance;
  orientation.weight = 1;
  constraints.orientation_constraints.push_back(orientation);
  request.goal_constraints.push_back(constraints);
  goal.planning_options.plan_only = true;
  goal.planning_options.replan = false;
  goal.planning_options.look_around = false;
  // A complete private scene snapshot prevents mixing live and hypothetical joint states.
  goal.planning_options.planning_scene_diff = scene;
  goal.planning_options.planning_scene_diff.is_diff = false;
  goal.planning_options.planning_scene_diff.robot_state = start;
  goal.planning_options.planning_scene_diff.robot_state.is_diff = false;
  return goal;
}

// Sends one plan-only goal; on success the state moves to the planned end.
bool send(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    moveit::core::RobotState & state, const Move::Goal & goal, const std::string & label,
    moveit_msgs::msg::RobotTrajectory * trajectory = nullptr) {
  auto accepted = client->async_send_goal(goal);
  wait(node, accepted, 10);
  const auto handle = accepted.get();
  if (!handle) throw std::runtime_error(label + ": planning goal rejected");
  auto pending = client->async_get_result(handle);
  try {
    wait(node, pending, std::max(60., config.planning_time + 10));
  } catch (...) {
    auto cancellation = client->async_cancel_goal(handle);
    try { wait(node, cancellation, 5); } catch (...) {}
    throw;
  }
  const auto response = pending.get();
  if (!response.result) throw std::runtime_error(label + ": missing planning result");
  const auto & result = *response.result;
  std::cout << label << " code=" << result.error_code.val
            << " name=" << error_name(result.error_code.val)
            << " action_status=" << static_cast<int>(response.code)
            << " planning_seconds=" << result.planning_time
            << " source=" << std::quoted(result.error_code.source)
            << " reason=" << std::quoted(result.error_code.message.empty()
                ? (result.error_code.val == Codes::SUCCESS ? "success" :
                    "MoveIt supplied no reason; inspect move_group logs for this request")
                : result.error_code.message) << std::endl;
  if (!result.executed_trajectory.joint_trajectory.points.empty() ||
      !result.executed_trajectory.multi_dof_joint_trajectory.points.empty()) {
    throw std::runtime_error("Server reported execution for a plan-only request; aborting checks");
  }
  if (response.code != rclcpp_action::ResultCode::SUCCEEDED ||
      result.error_code.val != Codes::SUCCESS) return false;
  demo_1f::validate_round_trip_path(result.planned_trajectory, config.arms.at("right").joints);
  const auto & path = result.planned_trajectory.joint_trajectory;
  for (size_t i = 0; i < path.joint_names.size(); ++i) {
    if (std::abs(path.points.front().positions[i] - state.getVariablePosition(path.joint_names[i])) >
        config.continuous_start_tolerance) {
      throw std::runtime_error(label + ": planner changed the requested starting state");
    }
  }
  state.setVariablePositions(path.joint_names, path.points.back().positions);
  state.zeroVelocities();
  state.zeroAccelerations();
  state.update();
  if (trajectory) *trajectory = result.planned_trajectory;
  return true;
}

bool plan(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const moveit_msgs::msg::PlanningScene & scene, moveit::core::RobotState & state,
    const geometry_msgs::msg::Pose & target, const std::string & label,
    const std::string & planner, double speed, double acceleration,
    moveit_msgs::msg::RobotTrajectory * trajectory = nullptr) {
  moveit_msgs::msg::RobotState start;
  moveit::core::robotStateToRobotStateMsg(state, start);
  const auto goal = planning_goal(config, scene, start, target, planner, speed, acceleration);
  std::cout << label << " request=" << goal.request.pipeline_id << '/' << planner
            << " plan_only=true speed=" << speed << " acceleration=" << acceleration
            << " planning_time=" << config.planning_time
            << " position_tolerance=" << config.pose_position_tolerance
            << " orientation_tolerance=" << config.pose_orientation_tolerance << '\n';
  std::cout << label << " target=" << target.position.x << ',' << target.position.y << ','
            << target.position.z << ',' << target.orientation.x << ',' << target.orientation.y << ','
            << target.orientation.z << ',' << target.orientation.w << '\n';
  return send(node, client, config, state, goal, label, trajectory);
}

// Joint PTP like the pour_return step (planning_tolerance 0.0005 rad).
bool plan_joints(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const moveit_msgs::msg::PlanningScene & scene, moveit::core::RobotState & state,
    const std::vector<double> & target, const std::string & label, demo_1f::MotionScale scale) {
  moveit_msgs::msg::RobotState start;
  moveit::core::robotStateToRobotStateMsg(state, start);
  geometry_msgs::msg::Pose unused;
  unused.orientation.w = 1;
  auto goal = planning_goal(config, scene, start, unused, "PTP", scale.velocity, scale.acceleration);
  auto & constraints = goal.request.goal_constraints.front();
  constraints.position_constraints.clear();
  constraints.orientation_constraints.clear();
  const auto & joints = config.arms.at("right").joints;
  std::cout << label << " request=" << goal.request.pipeline_id << "/PTP plan_only=true speed="
            << scale.velocity << " target=";
  for (size_t i = 0; i < joints.size(); ++i) {
    moveit_msgs::msg::JointConstraint joint;
    joint.joint_name = joints[i];
    joint.position = target.at(i);
    joint.tolerance_above = joint.tolerance_below = .0005;
    joint.weight = 1;
    constraints.joint_constraints.push_back(joint);
    std::cout << (i ? "," : "") << target[i];
  }
  std::cout << '\n';
  return send(node, client, config, state, goal, label);
}

// Inputs to re-plan the sweep geometry for each rise height and inward move.
struct RiseGrid {
  geometry_msgs::msg::Pose tcp, basket;
  double cup_height{0};
  std::vector<double> heights, inwards, untilts;
};

// First colliding knot (scene ACM): time, segment, TCP drop below the start; lowest TCP overall.
std::string first_hit(const demo_1f::SmoothPath & path, planning_scene::PlanningScene & scene,
    moveit::core::RobotState state, const std::string & tcp) {
  const auto & trajectory = path.trajectory.joint_trajectory;
  if (trajectory.points.empty()) return "n/a";
  const auto z_at = [&](const trajectory_msgs::msg::JointTrajectoryPoint & point) {
    state.setVariablePositions(trajectory.joint_names, point.positions);
    state.update();
    return state.getGlobalLinkTransform(tcp).translation().z();
  };
  const double z0 = z_at(trajectory.points.front());
  double lowest = z0, lowest_t = 0;
  std::string hit = "none";
  for (const auto & point : trajectory.points) {
    const double z = z_at(point), t = rclcpp::Duration(point.time_from_start).seconds();
    if (z < lowest) {
      lowest = z;
      lowest_t = t;
    }
    if (hit != "none" || !scene.isStateColliding(state)) continue;
    const bool in_rise = !path.segment_end_times.empty() && t <= path.segment_end_times.front();
    std::ostringstream out;
    out << std::fixed << std::setprecision(3) << t << "s(" << (in_rise ? "rise" : "line")
        << ",dz=" << z - z0 << ')';
    hit = out.str();
  }
  std::ostringstream out;
  out << std::fixed << std::setprecision(3) << "first_hit=" << hit << " rise_end="
      << (path.segment_end_times.empty() ? 0.0 : path.segment_end_times.front())
      << "s lowest_dz=" << lowest - z0 << '@' << lowest_t << 's';
  return out.str();
}

// Only basket_* objects count; scene allowances ignored.
collision_detection::AllowedCollisionMatrix basket_matrix(planning_scene::PlanningScene & scene) {
  auto acm = scene.getAllowedCollisionMatrix();
  for (const auto & id : scene.getWorld()->getObjectIds()) {
    const bool basket = id.rfind("basket_", 0) == 0;
    acm.setEntry(id, !basket);
    acm.setDefaultEntry(id, !basket);
  }
  return acm;
}

// Nearest basket distance and robot body of each step, at the path points.
std::string step_distances(const demo_1f::SmoothPath & path, const std::vector<std::string> & steps,
    planning_scene::PlanningScene & scene, moveit::core::RobotState state) {
  const auto acm = basket_matrix(scene);
  collision_detection::DistanceRequest request;
  request.acm = &acm;
  request.enable_signed_distance = true;
  request.type = collision_detection::DistanceRequestType::GLOBAL;
  std::vector<double> nearest(steps.size(), std::numeric_limits<double>::infinity());
  std::vector<std::string> bodies(steps.size());
  const auto & trajectory = path.trajectory.joint_trajectory;
  for (size_t i = 0; i < trajectory.points.size(); ++i) {
    state.setVariablePositions(trajectory.joint_names, trajectory.points[i].positions);
    state.update();
    collision_detection::DistanceResult result;
    scene.getCollisionEnv()->distanceRobot(request, result, state);
    const auto & found = result.minimum_distance;
    const size_t step = path.point_steps.at(i);
    if (!std::isfinite(found.distance) || found.distance >= nearest.at(step)) continue;
    nearest[step] = found.distance;
    bodies[step] = found.link_names[0].rfind("basket_", 0) == 0
        ? found.link_names[1] + "/" + found.link_names[0]
        : found.link_names[0] + "/" + found.link_names[1];
  }
  std::ostringstream out;
  out << std::fixed << std::setprecision(4);
  for (size_t s = 0; s < steps.size(); ++s) {
    out << ' ' << steps[s] << '=';
    if (std::isfinite(nearest[s]) && nearest[s] < 1e6) out << nearest[s] << '(' << bodies[s] << ')';
    else out << "n/a";
  }
  return out.str();
}

// Robot and attached cup to basket_* objects over the sampled path; scene allowances ignored.
std::string basket_distance(const demo_1f::SmoothPath & path, planning_scene::PlanningScene & scene,
    moveit::core::RobotState state) {
  const auto acm = basket_matrix(scene);
  collision_detection::DistanceRequest request;
  request.acm = &acm;
  request.enable_signed_distance = true;
  request.type = collision_detection::DistanceRequestType::GLOBAL;
  const auto & trajectory = path.trajectory.joint_trajectory;
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto & row : demo_1f::sample_joint_path(trajectory, .05)) {
    state.setVariablePositions(trajectory.joint_names, row);
    state.update();
    collision_detection::DistanceResult result;
    scene.getCollisionEnv()->distanceRobot(request, result, state);
    const double distance = result.minimum_distance.distance;
    if (std::isfinite(distance) && distance < 1e6) nearest = std::min(nearest, distance);
  }
  if (!std::isfinite(nearest)) return "n/a";
  std::ostringstream out;
  out << std::fixed << std::setprecision(4) << nearest;
  return out.str();
}

Step pose_step(const std::string & name, const std::string & type, const std::string & frame,
    const geometry_msgs::msg::Pose & target, double speed, double acceleration) {
  Step step;
  step.name = name;
  step.type = type;
  step.arm = "right";
  step.frame = frame;
  step.target = {target.position.x, target.position.y, target.position.z, target.orientation.x,
      target.orientation.y, target.orientation.z, target.orientation.w};
  step.velocity_scale = speed;
  step.acceleration_scale = acceleration;
  step.timeout = 60;
  return step;
}

std::vector<std::string> coordinated_variables(const Config & config,
    const moveit::core::RobotModelConstPtr & model) {
  const auto * group = model->getJointModelGroup(config.coordinated_group);
  if (!group) throw std::runtime_error("Missing coordinated group");
  std::vector<std::string> names;
  for (const auto * joint : group->getActiveJointModels()) {
    for (const auto & name : joint->getVariableNames()) names.push_back(name);
  }
  return names;
}

std::vector<Step> continuous_steps(const Config & config, const demo_1f::PourConfig & pour,
    const geometry_msgs::msg::Pose & target, const std::vector<double> & home,
    const moveit::core::RobotState & start) {
  auto rise = pose_step("pour_rise", "pose", config.planning_frame, target,
      pour.tilt_speed, pour.tilt_acceleration);
  rise.endpoints_only = true;
  rise.exit_along_line = true;
  rise.tcp_line_tolerance = pour.sweep_rise_line_tolerance;
  Step line;
  line.name = "pour_return_line";
  line.type = "dual_joint";
  line.arm = "right";
  line.joint_line = true;
  line.joint_line_replan = false;
  line.right_target = home;
  for (const auto & name : config.arms.at("left").joints) {
    line.left_target.push_back(start.getVariablePosition(name));
  }
  line.tolerance = M_PI / 180;
  line.planning_tolerance = .0005;
  line.velocity_scale = pour.return_scale.velocity;
  line.acceleration_scale = pour.return_scale.acceleration;
  line.timeout = 60;
  return {rise, line};
}

std::vector<RobotTrajectory> continuous_segments(const Config & config,
    const std::vector<std::string> & names, const std::vector<Step> & steps,
    const moveit::core::RobotState & start, const moveit::core::RobotState & state,
    const RobotTrajectory & planned) {
  RobotTrajectory wide;
  wide.joint_trajectory.joint_names = names;
  const auto & source = planned.joint_trajectory;
  for (const auto & point : source.points) {
    trajectory_msgs::msg::JointTrajectoryPoint row;
    row.time_from_start = point.time_from_start;
    for (const auto & name : names) {
      const auto moved = std::find(source.joint_names.begin(), source.joint_names.end(), name);
      row.positions.push_back(moved != source.joint_names.end()
          ? point.positions.at(moved - source.joint_names.begin()) : start.getVariablePosition(name));
    }
    wide.joint_trajectory.points.push_back(std::move(row));
  }
  demo_1f::validate_held_arm_path(wide.joint_trajectory, steps.front(), config);
  RobotTrajectory joint_line;
  joint_line.joint_trajectory.joint_names = names;
  trajectory_msgs::msg::JointTrajectoryPoint first, last;
  const auto & right = config.arms.at("right").joints;
  const auto & left = config.arms.at("left").joints;
  for (const auto & name : names) {
    const double value = state.getVariablePosition(name);
    double goal = value;
    const auto r = std::find(right.begin(), right.end(), name);
    const auto l = std::find(left.begin(), left.end(), name);
    if (r != right.end()) goal = steps.back().right_target.at(r - right.begin());
    if (l != left.end()) goal = steps.back().left_target.at(l - left.begin());
    first.positions.push_back(value);
    last.positions.push_back(goal);
  }
  joint_line.joint_trajectory.points = {first, last};
  return {std::move(wide), std::move(joint_line)};
}

// Continuous return grid: tilted rise (PTP endpoints) + one coordinated joint line home,
// smoothed and validated as the executor's mixed path (start_sequence, moveit_goal.cpp).
void check_continuous(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const demo_1f::PourConfig & pour, const moveit_msgs::msg::PlanningScene & message,
    const moveit::core::RobotModelConstPtr & model, const moveit::core::RobotState & start,
    const std::vector<double> & home, const RiseGrid & grid, size_t index, double angle) {
  const auto names = coordinated_variables(config, model);
  for (const double h : grid.heights) {
    for (const double d : grid.inwards) {
      for (const double u : grid.untilts) {
      std::ostringstream tag;
      tag << std::fixed << std::setprecision(3) << " end_angle=" << static_cast<int>(angle)
          << " rise=" << h << " inward=" << d << " untilt=" << u;
      const auto report = [&](const std::string & result, const std::string & duration,
                              const std::string & distance, const std::string & why,
                              const std::string & where = "") {
        std::cout << "continuous" << tag.str() << " result=" << result << " duration=" << duration
                  << " min_distance=" << distance << (where.empty() ? "" : " " + where)
                  << " reason=" << std::quoted(why) << '\n';
      };
      auto c = pour;
      c.sweep_rise = h;
      c.sweep_rise_inward = d;
      c.sweep_rise_untilt = u;
      std::string reason;
      const auto geometry = demo_1f::plan_pour_sweep(grid.tcp, grid.basket, grid.cup_height, c, reason);
      if (!geometry || index >= geometry->rises.size()) {
        report("PLAN_FAILED", "n/a", "n/a", reason.empty() ? "no rise pose" : reason);
        continue;
      }
      const auto & target = geometry->rises[index];
      const auto steps = continuous_steps(config, pour, target, home, start);
      const auto & rise = steps.front();
      demo_1f::MotionSequence sequence;
      sequence.steps = steps;
      reason = demo_1f::validate_motion_sequence(sequence, config);
      if (!reason.empty()) {
        report("PLAN_FAILED", "n/a", "n/a", reason);
        continue;
      }
      auto state = start;
      moveit_msgs::msg::RobotTrajectory planned;
      if (!plan(node, client, config, message, state, target, "pour_rise" + tag.str(), "PTP",
              rise.velocity_scale, rise.acceleration_scale, &planned)) {
        report("PLAN_FAILED", "n/a", "n/a", "pour_rise PTP planning failed");
        continue;
      }
      try {
        const auto segments = continuous_segments(config, names, steps, start, state, planned);
        planning_scene::PlanningScene scene(model);
        if (!scene.setPlanningSceneMsg(message)) throw std::runtime_error("Cannot load the planning scene");
        scene.setCurrentState(start);
        const auto path = demo_1f::smooth_segments(segments, steps, config, model);
        std::ostringstream duration;
        duration << std::fixed << std::setprecision(3)
                 << rclcpp::Duration(path.trajectory.joint_trajectory.points.back().time_from_start)
                        .seconds();
        // Distance also on a rejected path: it shows how deep a collision goes.
        const auto distance = basket_distance(path, scene, start);
        const auto where = first_hit(path, scene, start, config.arms.at("right").tcp);
        try {
          demo_1f::validate_smooth_path(path, steps, config, scene);
        } catch (const std::exception & error) {
          report("REJECTED", duration.str(), distance, error.what(), where);
          continue;
        }
        report("OK", duration.str(), distance, "", where);
      } catch (const std::exception & error) {
        report("REJECTED", "n/a", "n/a", error.what());
      }
      }
    }
  }
}

struct PlannedChain {
  std::vector<Step> steps;
  std::vector<RobotTrajectory> segments;
};

bool plan_sweep_chain(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const demo_1f::PourConfig & pour, const moveit_msgs::msg::PlanningScene & message,
    const demo_1f::PourSweepPlan & geometry, size_t index, bool high_tilt,
    const std::string & label_prefix, const std::string & tag, moveit::core::RobotState & state,
    PlannedChain & chain, std::string & reason) {
  const auto & frame = config.planning_frame;
  const auto append = [&](const Step & step, const geometry_msgs::msg::Pose & target) {
    RobotTrajectory segment;
    if (!plan(node, client, config, message, state, target, label_prefix + step.name + tag,
            step.type == "pose" ? "PTP" : "LIN", step.velocity_scale,
            step.acceleration_scale, &segment)) {
      reason = step.name + " planning failed";
      return false;
    }
    chain.steps.push_back(step);
    chain.segments.push_back(std::move(segment));
    return true;
  };
  const auto & target = high_tilt ? geometry.high : geometry.tilted;
  auto tilt = pose_step("pour_tilt", high_tilt ? "pose" : "linear", frame, target,
      pour.sweep_tilt_speed, pour.sweep_tilt_acceleration);
  tilt.endpoints_only = high_tilt;
  if (!append(tilt, target)) return false;
  if (high_tilt && !append(pose_step("pour_lower", "linear", frame, geometry.tilted,
          pour.sweep_speed, pour.sweep_acceleration), geometry.tilted)) return false;
  const auto sweep = demo_1f::pour_sweep_steps(geometry, index, pour, "right", frame);
  return append(sweep.front(), geometry.sweep_mids[index]) && append(sweep.back(), geometry.ends[index]);
}

// Sweep mode: tilt high + lower + sweep per end angle, then the two-part lift and the return.
int check_sweep(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const demo_1f::PourConfig & pour, const moveit_msgs::msg::PlanningScene & message,
    const moveit::core::RobotModelConstPtr & model, const moveit::core::RobotState & state,
    const std::vector<double> & home, const demo_1f::PourSweepPlan & geometry,
    const RiseGrid & grid, std::set<int, std::greater<int>> & remaining) {
  for (const auto & name : model->getVariableNames()) {
    std::cout << "pre_tilt_joint " << name << '=' << state.getVariablePosition(name) << '\n';
  }
  bool success = true;
  for (size_t i = 0; i < geometry.ends.size(); ++i) {
    auto candidate = state; // Every end angle starts from the same frozen pre-tilt state.
    const auto angle = geometry.end_angles[i];
    const auto tag = " end_angle=" + std::to_string(static_cast<int>(angle));
    remaining.erase(static_cast<int>(angle));
    const auto turn = pour.sweep_tilt_speed, turn_acc = pour.sweep_tilt_acceleration;
    const auto check_chain = [&](bool high_tilt) {
      candidate = state;
      PlannedChain chain;
      std::string reason;
      if (!plan_sweep_chain(node, client, config, pour, message, geometry, i, high_tilt, "", tag,
              candidate, chain, reason)) return false;
      try {
        planning_scene::PlanningScene scene(model);
        if (!scene.setPlanningSceneMsg(message)) {
          throw std::runtime_error("Cannot load the planning scene");
        }
        scene.setCurrentState(state);
        const auto path = demo_1f::smooth_segments(chain.segments, chain.steps, config, model);
        demo_1f::validate_smooth_path(path, chain.steps, config, scene);
        std::cout << "sweep" << tag << " smoothed_path=OK\n";
        return true;
      } catch (const std::exception & error) {
        std::cout << "sweep" << tag << " smoothed_path=REJECTED reason="
                  << std::quoted(error.what()) << '\n';
        return false;
      }
    };
    const bool chain = check_chain(true) || check_chain(false);
    if (!chain) {
      std::cout << "sweep" << tag << " result=CHAIN_FAILED\n";
      success = false;
      continue;
    }
    // Match the two-part lift and the pre-motion fallback for its first step.
    auto lifted = candidate;
    const bool mid = plan(node, client, config, message, lifted, geometry.lift_mids[i],
        "pour_lift_mid" + tag, "PTP", turn, turn_acc) ||
        plan(node, client, config, message, lifted, geometry.lift_mids[i],
            "pour_lift_mid_lin" + tag, "LIN", pour.tilt_speed, pour.tilt_acceleration);
    const bool up = mid &&
        plan(node, client, config, message, lifted, geometry.lifts[i], "pour_lift" + tag, "LIN",
            pour.tilt_speed, pour.tilt_acceleration);
    const bool back = up && plan_joints(node, client, config, message, lifted, home,
        "pour_return" + tag, pour.return_scale);
    std::cout << "sweep" << tag << " result="
              << (back ? "OK" : up ? "RETURN_FAILED" : "LIFT_FAILED") << '\n';
    success = back && success;
    // Extra grid from the chain end; it never changes the exit code.
    check_continuous(node, client, config, pour, message, model, candidate, home, grid, i, angle);
  }
  return success ? 0 : 1;
}

struct ReturnViaOptions {
  std::vector<double> raises;
  double fraction{}, untilt{}, save_raise{};
};

struct FixedSave {
  bool enabled{false};
  std::string path, preview_topic;
  double preview_hold_s{};
  ReturnViaOptions return_via;
  bool soft_tilt_entry{false}; // Enter pour_tilt without its full line speed (the wrist winds up for it).
  demo_1f::PourFixedTrajectory data;
  std::string min_distance{"n/a"}, step_distance;
};

double point_seconds(const trajectory_msgs::msg::JointTrajectoryPoint & point) {
  return static_cast<double>(rclcpp::Duration(point.time_from_start).nanoseconds()) / 1e9;
}

std::string log_field(std::string value) {
  std::replace(value.begin(), value.end(), '\n', ' ');
  std::replace(value.begin(), value.end(), '\r', ' ');
  return value;
}

void report_fixed(const FixedSave & save, bool saved, const std::string & reason) {
  const auto & data = save.data;
  const auto & points = data.trajectory.points;
  std::cout << "fixed_trajectory result=" << (saved ? "SAVED" : "REJECTED") << " end_angle=";
  if (data.end_angle_deg > 0) std::cout << data.end_angle_deg;
  else std::cout << "n/a";
  std::cout << " tilt=" << (data.tilt_kind.empty() ? "n/a" : data.tilt_kind) << " duration=";
  if (points.empty()) std::cout << "n/a hold=n/a..n/a";
  else std::cout << point_seconds(points.back()) << " hold=" << data.hold_start << ".." << data.hold_end;
  std::cout << " points=" << points.size() << " min_distance=" << save.min_distance
            << " path=" << std::quoted(log_field(save.path))
            << " reason=" << std::quoted(log_field(reason)) << '\n';
  if (!data.segment_names.empty()) {
    std::cout << "fixed_trajectory segment_end_times";
    for (size_t i = 0; i < data.segment_names.size(); ++i) {
      std::cout << ' ' << data.segment_names[i] << '=' << data.segment_end_times[i];
    }
    std::cout << '\n';
  }
  if (!save.step_distance.empty()) {
    std::cout << "fixed_trajectory step_min_distance" << save.step_distance << '\n';
  }
  std::cout << std::flush;
}

void require_blended_boundaries(const demo_1f::SmoothPath & path, const std::vector<Step> & steps) {
  for (size_t i = 1; i < steps.size(); ++i) {
    const auto begin = std::find(path.point_steps.begin(), path.point_steps.end(), i);
    if (begin == path.point_steps.end() || begin == path.point_steps.begin()) {
      throw std::runtime_error("No smoothed samples for " + steps[i].name);
    }
    const auto & before = path.trajectory.joint_trajectory.points[begin - path.point_steps.begin() - 1];
    if (std::none_of(before.velocities.begin(), before.velocities.end(),
            [](double velocity) { return std::abs(velocity) > 1e-6; })) {
      throw std::runtime_error("Smoothed path stops at " + steps[i - 1].name + " -> " + steps[i].name);
    }
  }
}

struct ReturnHeights {
  double cup_lowest_dz, tcp_lowest_dz, cup_down_travel;
};

ReturnHeights return_heights(const demo_1f::SmoothPath & path, const Config & config,
    const demo_1f::PourConfig & pour, const geometry_msgs::msg::Pose & home,
    const planning_scene::PlanningScene & scene, moveit::core::RobotState state) {
  const auto & q = home.orientation;
  const Eigen::Quaterniond home_rotation(q.w, q.x, q.y, q.z);
  const Eigen::Vector3d bottom = Eigen::Vector3d(0, 0, pour.axis_behind_tcp) +
      home_rotation.normalized().inverse() * Eigen::Vector3d(0, 0, -pour.grasp_height);
  const Eigen::Isometry3d to_planning = scene.getFrameTransform(config.planning_frame).inverse();
  const auto & tcp = config.arms.at("right").tcp;
  const auto & trajectory = path.trajectory.joint_trajectory;
  double lowest_cup = std::numeric_limits<double>::infinity();
  double lowest_tcp = lowest_cup, down_travel = 0;
  double cup_z = 0, tcp_z = 0;
  for (const auto & row : demo_1f::sample_joint_path(trajectory, .05)) {
    state.setVariablePositions(trajectory.joint_names, row);
    state.update();
    const Eigen::Isometry3d pose = to_planning * state.getGlobalLinkTransform(tcp);
    const double next_cup_z = (pose * bottom).z();
    if (std::isfinite(lowest_cup)) down_travel += std::max(0.0, cup_z - next_cup_z);
    cup_z = next_cup_z;
    tcp_z = pose.translation().z();
    lowest_cup = std::min(lowest_cup, cup_z);
    lowest_tcp = std::min(lowest_tcp, tcp_z);
  }
  return {lowest_cup - cup_z, lowest_tcp - tcp_z, down_travel};
}

std::string return_number(std::optional<double> value, int precision) {
  if (!value || !std::isfinite(*value)) return "n/a";
  std::ostringstream out;
  out << std::fixed << std::setprecision(precision) << *value;
  return out.str();
}

std::string generator_value(double value) {
  char buffer[64];
  const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
  if (result.ec != std::errc{}) throw std::runtime_error("Cannot format return via setting");
  return std::string(buffer, result.ptr);
}

struct ReturnReport {
  std::string result{"REJECTED"}, reason, min_distance{"n/a"};
  std::optional<double> duration, via_joint_offset;
  std::optional<ReturnHeights> heights;
};

void report_return(std::optional<double> raise, const ReturnViaOptions & options,
    const ReturnReport & report) {
  std::cout << "fixed_return via_raise=" << (raise ? return_number(raise, 3) : "none")
            << " fraction=" << return_number(options.fraction, 2)
            << " untilt=" << return_number(options.untilt, 2) << " result=" << report.result
            << " return_duration=" << return_number(report.duration, 3)
            << " cup_lowest_dz=" << (report.heights ? return_number(report.heights->cup_lowest_dz, 4) : "n/a")
            << " tcp_lowest_dz=" << (report.heights ? return_number(report.heights->tcp_lowest_dz, 4) : "n/a")
            << " cup_down_travel=" << (report.heights ? return_number(report.heights->cup_down_travel, 4) : "n/a")
            << " min_distance=" << report.min_distance
            << " via_joint_offset=" << return_number(report.via_joint_offset, 4)
            << " reason=" << std::quoted(log_field(report.reason)) << '\n';
}

void insert_return_via(const Config & config, double fraction, const moveit::core::RobotState & via_end,
    PlannedChain & chain, ReturnReport & report) {
  auto via_step = chain.steps.back();
  via_step.name = "pour_return_via";
  via_step.blend_with_next = true;
  auto & direct = chain.segments.back();
  auto via_segment = direct;
  const auto & names = direct.joint_trajectory.joint_names;
  auto & points = direct.joint_trajectory.points;
  auto via_positions = points.front().positions;
  const auto & right = config.arms.at("right").joints;
  report.via_joint_offset = 0; // Reported only: a wrist flip shows as several rad.
  for (size_t j = 0; j < right.size(); ++j) {
    const size_t column = std::find(names.begin(), names.end(), right[j]) - names.begin();
    const double rise = points.front().positions.at(column);
    const double home = points.back().positions.at(column);
    const double via = via_end.getVariablePosition(right[j]);
    const double offset = std::abs(via - (rise + fraction * (home - rise)));
    report.via_joint_offset = std::max(*report.via_joint_offset, offset);
    via_step.right_target[j] = via;
    via_positions[column] = via;
  }
  via_segment.joint_trajectory.points.back().positions = via_positions;
  points.front().positions = std::move(via_positions);
  chain.steps.insert(chain.steps.end() - 1, std::move(via_step));
  chain.segments.insert(chain.segments.end() - 1, std::move(via_segment));
}

struct FixedReturnPath {
  std::vector<Step> steps;
  demo_1f::SmoothPath path;
};

FixedReturnPath choose_fixed_return(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const demo_1f::PourConfig & pour, const moveit_msgs::msg::PlanningScene & message,
    planning_scene::PlanningScene & scene, const moveit::core::RobotState & initial,
    const moveit::core::RobotState & sweep_end, const std::vector<std::string> & names,
    const std::vector<double> & home, const geometry_msgs::msg::Pose & home_pose,
    const geometry_msgs::msg::Pose & rise_target, const ReturnViaOptions & options) {
  if (!std::isfinite(options.save_raise) ||
      (options.save_raise != -1 && (options.save_raise < 0 || options.save_raise > .2))) {
    throw std::invalid_argument("return_via_raise must be -1 or in [0, 0.2] m");
  }
  if (!std::isfinite(options.fraction) || options.fraction < 0 || options.fraction > 1 ||
      !std::isfinite(options.untilt) || options.untilt < 0 || options.untilt > 1) {
    throw std::invalid_argument("return_via_fraction and return_via_untilt must be in [0, 1]");
  }
  const std::optional<double> requested = options.save_raise == -1
      ? std::nullopt : std::optional<double>(options.save_raise);
  std::vector<std::optional<double>> candidates{std::nullopt};
  const auto add_candidate = [&](std::optional<double> raise) {
    if (std::find(candidates.begin(), candidates.end(), raise) == candidates.end()) {
      candidates.push_back(raise);
    }
  };
  for (const double raise : options.raises) add_candidate(raise);
  add_candidate(requested);

  // Keep the direct return as the baseline and copy it before inserting a via point.
  PlannedChain baseline;
  baseline.steps = continuous_steps(config, pour, rise_target, home, initial);
  baseline.steps.front().blend_with_next = true;
  demo_1f::MotionSequence sequence;
  sequence.steps = baseline.steps;
  ReturnReport shared;
  shared.reason = demo_1f::validate_motion_sequence(sequence, config);
  std::string planning_error;
  const auto plan_return_pose = [&](moveit::core::RobotState & state,
      const geometry_msgs::msg::Pose & target, const std::string & label, const Step & step,
      RobotTrajectory * trajectory = nullptr) {
    try {
      return plan(node, client, config, message, state, target, label, "PTP",
          step.velocity_scale, step.acceleration_scale, trajectory);
    } catch (const std::exception & error) {
      // Preserve the plan-only guard on unexpected planner responses.
      planning_error = error.what();
      return false;
    }
  };
  auto rise_end = sweep_end;
  RobotTrajectory rise;
  scene.setCurrentState(sweep_end);
  if (shared.reason.empty()) {
    if (plan_return_pose(rise_end, rise_target, "fixed_plan pour_rise", baseline.steps.front(), &rise)) {
      baseline.segments = continuous_segments(config, names, baseline.steps, sweep_end, rise_end, rise);
    } else {
      shared.result = "PLAN_FAILED";
      shared.reason = "pour_rise PTP planning failed";
    }
  }

  const auto compare = [&](std::optional<double> raise, ReturnReport & report)
      -> std::optional<FixedReturnPath> {
    if (!planning_error.empty()) {
      report.result = "PLAN_FAILED";
      report.reason = planning_error;
      return std::nullopt;
    }
    if (!shared.reason.empty()) {
      report = shared;
      return std::nullopt;
    }
    try {
      auto chain = baseline;
      if (raise) {
        const auto & tcp = config.arms.at("right").tcp;
        const auto rise_pose = pose_message(scene.getFrameTransform(config.planning_frame).inverse() *
            rise_end.getGlobalLinkTransform(tcp));
        const auto target = demo_1f::return_via_pose(rise_pose, home_pose, options.fraction, *raise,
            options.untilt);
        auto via_end = rise_end;
        if (!plan_return_pose(via_end, target, "fixed_plan pour_return_via via_raise=" +
                return_number(raise, 3), chain.steps.back())) {
          report.result = "PLAN_FAILED";
          report.reason = planning_error.empty() ? "pour_return_via PTP planning failed" : planning_error;
          return std::nullopt;
        }
        insert_return_via(config, options.fraction, via_end, chain, report);
        sequence.steps = chain.steps;
        report.reason = demo_1f::validate_motion_sequence(sequence, config);
        if (!report.reason.empty()) return std::nullopt;
      }
      auto path = demo_1f::smooth_segments(chain.segments, chain.steps, config, scene.getRobotModel());
      report.duration = point_seconds(path.trajectory.joint_trajectory.points.back());
      report.heights = return_heights(path, config, pour, home_pose, scene, sweep_end);
      report.min_distance = basket_distance(path, scene, sweep_end);
      demo_1f::validate_smooth_path(path, chain.steps, config, scene);
      require_blended_boundaries(path, chain.steps);
      report.result = "OK";
      return FixedReturnPath{std::move(chain.steps), std::move(path)};
    } catch (const std::exception & error) {
      report.reason = error.what();
      return std::nullopt;
    }
  };
  std::optional<FixedReturnPath> selected;
  std::string selected_reason;
  for (const auto raise : candidates) {
    ReturnReport report;
    auto path = compare(raise, report);
    report_return(raise, options, report);
    if (raise == requested) {
      selected = std::move(path);
      selected_reason = report.reason;
    }
  }
  if (!planning_error.empty()) throw std::runtime_error(planning_error);
  if (!selected) throw std::runtime_error("Selected return failed: " + selected_reason);
  return std::move(*selected);
}

std::string generated_utc() {
  const auto now = std::time(nullptr);
  const auto * utc = std::gmtime(&now);
  if (!utc) throw std::runtime_error("Cannot read the UTC generation time");
  std::ostringstream out;
  out << std::put_time(utc, "%Y-%m-%dT%H:%M:%SZ");
  return out.str();
}

void save_fixed(const rclcpp::Node::SharedPtr & node,
    const rclcpp_action::Client<Move>::SharedPtr & client, const Config & config,
    const demo_1f::PourConfig & pour, const moveit_msgs::msg::PlanningScene & message,
    const moveit::core::RobotModelConstPtr & model, const moveit::core::RobotState & initial,
    const moveit::core::RobotState & pre_tilt, const std::vector<double> & home,
    const geometry_msgs::msg::Pose & home_pose,
    const demo_1f::PourSweepPlan & geometry, const RobotTrajectory & above, FixedSave & save) {
  if (!pour.sweep_continuous_return || !config.smooth_motion) {
    throw std::runtime_error("Fixed trajectory requires pour.sweep_continuous_return and smooth_motion");
  }
  if (!std::isfinite(save.preview_hold_s) || save.preview_hold_s < 0) {
    throw std::invalid_argument("preview_hold_s must be finite and nonnegative");
  }
  const auto publisher = node->create_publisher<moveit_msgs::msg::DisplayTrajectory>(
      save.preview_topic, rclcpp::QoS(1).reliable().transient_local());
  const auto names = coordinated_variables(config, model);
  auto & data = save.data;
  for (const auto & [side, arm] : config.arms) {
    for (const auto & name : arm.joints) {
      if (std::find(names.begin(), names.end(), name) == names.end()) {
        throw std::runtime_error("Coordinated group lacks " + side + " arm joint " + name);
      }
    }
  }
  for (const auto & name : names) data.start.emplace(name, initial.getVariablePosition(name));
  planning_scene::PlanningScene scene(model);
  if (!scene.setPlanningSceneMsg(message)) throw std::runtime_error("Cannot load the planning scene");
  scene.setCurrentState(initial);

  constexpr size_t primary = 0;
  auto sweep_end = pre_tilt;
  std::vector<Step> front_steps;
  demo_1f::SmoothPath front;
  std::string high_reason, low_reason;
  const auto build_front = [&](bool high, std::string & reason) {
    sweep_end = pre_tilt;
    PlannedChain chain;
    chain.steps.push_back(pose_step("pour_above", "pose", config.planning_frame, geometry.above,
        pour.ptp_speed, pour.ptp_acceleration));
    chain.segments.push_back(above);
    const std::string tilt_kind = high ? "high" : "low";
    const std::string tag = " tilt=" + tilt_kind;
    if (!plan_sweep_chain(node, client, config, pour, message, geometry, primary, high,
            "fixed_plan ", tag, sweep_end, chain, reason)) return false;
    if (save.soft_tilt_entry) chain.steps.at(1).endpoints_only = false;
    try {
      front = demo_1f::smooth_segments(chain.segments, chain.steps, config, model);
      demo_1f::validate_smooth_path(front, chain.steps, config, scene);
      require_blended_boundaries(front, chain.steps);
    } catch (const std::exception & error) {
      reason = error.what();
      return false;
    }
    front_steps = std::move(chain.steps);
    data.tilt_kind = tilt_kind;
    return true;
  };
  if (!build_front(true, high_reason) && !build_front(false, low_reason)) {
    throw std::runtime_error("High tilt failed: " + high_reason + " / Low tilt failed: " + low_reason);
  }
  if (!high_reason.empty()) {
    std::cout << "fixed_plan high_tilt_rejected reason=" << std::quoted(log_field(high_reason)) << '\n';
  }
  const auto & front_path = front.trajectory.joint_trajectory;
  sweep_end.setVariablePositions(front_path.joint_names, front_path.points.back().positions);
  sweep_end.zeroVelocities();
  sweep_end.zeroAccelerations();
  sweep_end.update();

  const auto [back_steps, back] = choose_fixed_return(node, client, config, pour, message, scene,
      initial, sweep_end, names, home, home_pose, geometry.rises.at(primary), save.return_via);

  demo_1f::SmoothPath combined;
  combined.trajectory.joint_trajectory = demo_1f::assemble_pour_fixed_path(
      front_path, back.trajectory.joint_trajectory, names, data.start, pour.sweep_hold);
  const auto & joined = combined.trajectory.joint_trajectory;
  Step hold;
  hold.name = "pour_hold";
  hold.type = "wait";
  hold.arm = "right";
  hold.duration = pour.sweep_hold;
  hold.timeout = pour.sweep_hold + 5;
  const auto hold_index = front_steps.size();
  auto steps = std::move(front_steps);
  steps.push_back(hold);
  steps.insert(steps.end(), back_steps.begin(), back_steps.end());
  combined.point_steps = front.point_steps;
  combined.point_steps.push_back(hold_index);
  for (size_t i = 1; i < back.point_steps.size(); ++i) {
    combined.point_steps.push_back(hold_index + 1 + back.point_steps[i]);
  }
  data.segment_end_times.resize(steps.size());
  for (size_t i = 0; i < joined.points.size(); ++i) {
    data.segment_end_times[combined.point_steps[i]] = point_seconds(joined.points[i]);
  }
  data.trajectory = joined;
  for (const auto & step : steps) data.segment_names.push_back(step.name);
  data.hold_start = point_seconds(joined.points[front.point_steps.size() - 1]);
  data.hold_end = point_seconds(joined.points[front.point_steps.size()]);

  scene.setCurrentState(initial);
  save.min_distance = basket_distance(combined, scene, initial);
  save.step_distance = step_distances(combined, data.segment_names, scene, initial);
  const double tolerance = back_steps.back().planning_tolerance;
  for (size_t j = 0; j < names.size(); ++j) {
    if (std::abs(joined.points.back().positions[j] - data.start.at(names[j])) > tolerance) {
      throw std::runtime_error("Return endpoint differs from transfer hold for " + names[j]);
    }
  }
  demo_1f::validate_smooth_path(combined, steps, config, scene);
  data.generated = generated_utc();
  data.generator = {"return_via_raise=" + generator_value(save.return_via.save_raise),
      "return_via_fraction=" + generator_value(save.return_via.fraction),
      "return_via_untilt=" + generator_value(save.return_via.untilt),
      std::string("soft_tilt_entry=") + (save.soft_tilt_entry ? "true" : "false")};
  moveit_msgs::msg::DisplayTrajectory display;
  display.model_id = model->getName();
  moveit::core::robotStateToRobotStateMsg(initial, display.trajectory_start);
  display.trajectory.push_back(std::move(combined.trajectory));
  demo_1f::write_base_mcap(save.path, data);
  report_fixed(save, true, "");
  try {
    publisher->publish(display);
    const auto begin = std::chrono::steady_clock::now();
    while (rclcpp::ok() && std::chrono::steady_clock::now() - begin <
        std::chrono::duration<double>(save.preview_hold_s)) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(10ms);
    }
  } catch (const std::exception & error) {
    std::cerr << "fixed_trajectory preview=FAILED reason=" << std::quoted(log_field(error.what())) << '\n';
  }
}

int run(const rclcpp::Node::SharedPtr & node, std::set<int, std::greater<int>> & remaining,
    FixedSave & fixed) {
  fixed.enabled = node->declare_parameter<bool>("save_trajectory", false);
  fixed.path = node->declare_parameter<std::string>("save_path", "config/trajectories/pour_base.mcap");
  fixed.preview_topic = node->declare_parameter<std::string>("preview_topic", "/display_planned_path");
  fixed.preview_hold_s = node->declare_parameter<double>("preview_hold_s", 5.0);
  if (fixed.enabled) {
    fixed.return_via.raises = node->declare_parameter<std::vector<double>>("return_via_raises", {0., .03, .06});
    fixed.return_via.fraction = node->declare_parameter<double>("return_via_fraction", .5);
    fixed.return_via.untilt = node->declare_parameter<double>("return_via_untilt", .5);
    fixed.return_via.save_raise = node->declare_parameter<double>("return_via_raise", -1.0);
    fixed.soft_tilt_entry = node->declare_parameter<bool>("soft_tilt_entry", false);
  }
  const auto remote = node->declare_parameter<std::string>("config_node", "/handover_demo");
  const auto cup_id = node->declare_parameter<std::string>("attached_cup_id", "demo_place_cup");
  RiseGrid grid; // Sweep mode: continuous return grid (rise height x inward move).
  grid.heights = node->declare_parameter<std::vector<double>>("rise_heights", {.04, .06, .08});
  grid.inwards = node->declare_parameter<std::vector<double>>("rise_inwards", {0., .03, .06});
  grid.untilts = node->declare_parameter<std::vector<double>>("rise_untilts", {.5});
  auto parameters = std::make_shared<rclcpp::SyncParametersClient>(node, remote);
  if (!parameters->wait_for_service(10s)) throw std::runtime_error("Configuration node unavailable");
  const auto names = parameters->list_parameters({}, 0, 10s).names;
  const auto values = parameters->get_parameters(names, 10s);
  if (names.empty() || values.size() != names.size()) throw std::runtime_error("Incomplete parameter snapshot");
  std::map<std::string, rclcpp::Parameter> snapshot;
  for (const auto & value : values) snapshot.emplace(value.get_name(), value);
  rclcpp::NodeOptions options;
  options.use_global_arguments(false).parameter_overrides(values);
  options.start_parameter_services(false).start_parameter_event_publisher(false);
  auto settings = std::make_shared<rclcpp::Node>("pour_plan_settings", options);
  const demo_1f::SpeedConfig speeds(*settings);
  const auto config = demo_1f::load_config(*settings, speeds);
  const auto approach = demo_1f::load_approach_config(*settings, speeds);
  const auto pour = demo_1f::load_pour_config(*settings, speeds);
  fixed.data.end_angle_deg = pour.angle_deg;
  for (const auto & name : settings->list_parameters({}, 0).names) {
    if (!snapshot.count(name)) throw std::runtime_error("Live configuration lacks " + name);
  }
  const auto & frame = config.planning_frame;
  // Check the live end angles, whatever they are.
  remaining = {static_cast<int>(pour.angle_deg)};
  for (const double a : pour.fallback_angles_deg) remaining.insert(static_cast<int>(a));
  geometry_msgs::msg::PoseStamped::ConstSharedPtr observed_basket;
  auto basket_subscription = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/demo/basket_pose", rclcpp::QoS(1).reliable().transient_local(),
      [&](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose) { observed_basket = pose; });
  const auto basket_deadline = std::chrono::steady_clock::now() + 5s;
  while (rclcpp::ok() && !observed_basket && std::chrono::steady_clock::now() < basket_deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(10ms);
  }
  if (!observed_basket) throw std::runtime_error("No retained /demo/basket_pose observation");
  const auto basket_observation = observed_basket;
  const auto & bp = basket_observation->pose.position;
  const auto & bq = basket_observation->pose.orientation;
  const double basket_quaternion_norm = bq.x * bq.x + bq.y * bq.y + bq.z * bq.z + bq.w * bq.w;
  const double observed_yaw = std::atan2(2 * (bq.w * bq.z + bq.x * bq.y),
      1 - 2 * (bq.y * bq.y + bq.z * bq.z));
  // Plan from the live basket observation, as /pour_cup does.
  if (basket_observation->header.frame_id != frame || !std::isfinite(bp.x) || !std::isfinite(bp.y) ||
      !std::isfinite(bp.z) || !std::isfinite(observed_yaw) ||
      std::abs(basket_quaternion_norm - 1) > .01) {
    throw std::runtime_error("Basket observation is not a valid pose in the planning frame");
  }
  const auto urdf = urdf::parseURDF(snapshot.at("robot_description").as_string());
  auto semantic = std::make_shared<srdf::Model>();
  if (!urdf || !semantic->initString(*urdf, snapshot.at("robot_description_semantic").as_string())) {
    throw std::runtime_error("Invalid live robot model");
  }
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, semantic);
  if (!model->hasLinkModel(config.arms.at("right").tcp)) throw std::runtime_error("Missing right TCP model");
  if (snapshot.count("use_sim_time")) node->set_parameter(snapshot.at("use_sim_time"));
  struct Sample {
    double position;
    double velocity;
    std::chrono::steady_clock::time_point received;
  };
  std::map<std::string, Sample> feedback;
  auto subscription = node->create_subscription<sensor_msgs::msg::JointState>(
      config.joint_states_topic, rclcpp::SensorDataQoS(),
      [&](sensor_msgs::msg::JointState::ConstSharedPtr sample) {
        if (sample->name.size() != sample->position.size()) return;
        const double age = (node->now() - rclcpp::Time(sample->header.stamp,
            node->get_clock()->get_clock_type())).seconds();
        if (!std::isfinite(age) || age < -.1 || age > config.state_max_age) return;
        for (size_t i = 0; i < sample->name.size(); ++i) {
          feedback[sample->name[i]] = {sample->position[i],
              i < sample->velocity.size() ? sample->velocity[i] :
                  std::numeric_limits<double>::quiet_NaN(), std::chrono::steady_clock::now()};
        }
      });
  // Spin until every joint has a fresh sample (also after the slow scene fetch).
  const auto wait_fresh = [&]() {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    std::string missing;
    do {
      rclcpp::spin_some(node);
      missing.clear();
      for (const auto & name : model->getVariableNames()) {
        if (model->getJointOfVariable(name)->getMimic()) continue;
        const auto found = feedback.find(name);
        if (found == feedback.end() || !std::isfinite(found->second.position) ||
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                found->second.received).count() > config.state_max_age) {
          missing = name;
          break;
        }
      }
      if (missing.empty()) break;
      std::this_thread::sleep_for(10ms);
    } while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline);
    if (!missing.empty()) throw std::runtime_error("Missing fresh joint feedback: " + missing);
  };
  wait_fresh();
  auto scene_client = node->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
  if (!scene_client->wait_for_service(10s)) throw std::runtime_error("Planning scene unavailable");
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  request->components.components = 1023;
  auto pending = scene_client->async_send_request(request);
  wait(node, pending, 10);
  auto message = pending.get()->scene;
  if (std::none_of(message.world.collision_objects.begin(), message.world.collision_objects.end(),
          [](const auto & object) { return object.id.rfind("basket_", 0) == 0; })) {
    throw std::runtime_error("Planning scene has no basket_* collision objects");
  }
  planning_scene::PlanningScene scene(model);
  if (message.is_diff || message.robot_state.is_diff || !scene.setPlanningSceneMsg(message)) {
    throw std::runtime_error("A complete planning scene is required");
  }
  const auto & joints = message.robot_state.joint_state;
  if (joints.name.size() != joints.position.size()) throw std::runtime_error("Malformed scene joint state");
  for (const auto & name : model->getVariableNames()) {
    if (model->getJointOfVariable(name)->getMimic()) continue;
    const auto found = std::find(joints.name.begin(), joints.name.end(), name);
    if (found == joints.name.end() || !std::isfinite(joints.position[found - joints.name.begin()])) {
      throw std::runtime_error("Scene lacks a finite explicit starting joint: " + name);
    }
  }
  auto state = scene.getCurrentState();
  wait_fresh();
  for (const auto & name : model->getVariableNames()) {
    if (model->getJointOfVariable(name)->getMimic()) continue;
    const auto & sample = feedback.at(name);
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - sample.received).count() >
        config.state_max_age) throw std::runtime_error("Feedback became stale: " + name);
    bool gripper = false;
    for (const auto & entry : config.arms) gripper = gripper || name == entry.second.gripper_joint;
    if (!gripper && (!std::isfinite(sample.velocity) || std::abs(sample.velocity) > config.stopped_velocity)) {
      throw std::runtime_error("Joint is moving or has unknown velocity: " + name);
    }
    state.setVariablePosition(name, sample.position);
  }
  const auto * group = model->getJointModelGroup(config.coordinated_group);
  if (!group) throw std::runtime_error("Missing coordinated group");
  std::vector<double> active_positions;
  for (const auto * joint : group->getActiveJointModels()) {
    for (const auto & name : joint->getVariableNames()) active_positions.push_back(state.getVariablePosition(name));
  }
  state.setJointGroupActivePositions(group, active_positions);
  state.update();
  scene.setCurrentState(state);
  const auto * attached = state.getAttachedBody(cup_id);
  if (!attached || attached->getAttachedLinkName() != config.arms.at("right").tcp ||
      attached->getShapes().empty()) {
    throw std::runtime_error("Cup geometry must already be attached to the right TCP: " + cup_id);
  }
  if (!scene.knowsFrameTransform(frame)) throw std::runtime_error("Planning frame unavailable in scene");
  const auto tcp = pose_message(scene.getFrameTransform(frame).inverse() *
      state.getGlobalLinkTransform(config.arms.at("right").tcp));
  const auto & grasp = config.motion_sequences.at("cup_left_to_right_grasp");
  const auto hold = std::find_if(grasp.steps.begin(), grasp.steps.end(), [](const auto & step) {
    return step.type == "linear" && step.target.size() == 7;
  });
  if (hold == grasp.steps.end() || hold->frame != frame ||
      std::hypot(std::hypot(tcp.position.x - hold->target[0], tcp.position.y - hold->target[1]),
          tcp.position.z - hold->target[2]) > pour.hold_tolerance) {
    throw std::runtime_error("Scene is not at the transfer hold pose; cannot reproduce the pour approach");
  }
  const auto & basket = basket_observation->pose;
  std::string reason;
  const auto sweep = demo_1f::plan_pour_sweep(tcp, basket, approach.cup_height, pour, reason);
  if (!sweep) throw std::runtime_error(reason);
  std::cout << std::setprecision(17) << "basket frame=" << frame << " x=" << bp.x << " y=" << bp.y
            << " z=" << bp.z << " yaw_deg=" << observed_yaw * 180 / M_PI
            << " sweep_start_angle_deg=" << pour.sweep_start_angle_deg
            << " start_shift=" << pour.sweep_start_shift << " end_shift=" << pour.sweep_end_shift
            << " sweep_clearance=" << pour.sweep_clearance
            << " config_node=" << remote << " cup=" << cup_id << '\n';
  std::cout << "start_lip=" << sweep->start_lip.x << ',' << sweep->start_lip.y << ','
            << sweep->start_lip.z << " start_clamped=" << sweep->start_clamped
            << " end_lip=" << sweep->end_lip.x << ',' << sweep->end_lip.y << ','
            << sweep->end_lip.z << " end_clamped=" << sweep->end_clamped
            << " raise=" << sweep->raise << '\n';
  for (size_t i = 0; i < sweep->end_angles.size(); ++i) {
    std::cout << "end_angle=" << sweep->end_angles[i] << " end_raise=" << sweep->end_raises[i]
              << '\n';
  }
  for (const auto & object : message.world.collision_objects) {
    std::cout << "scene_object " << std::quoted(object.id) << " frame=" << object.header.frame_id
              << " xyz=" << object.pose.position.x << ',' << object.pose.position.y << ','
              << object.pose.position.z << '\n';
  }
  for (const auto & name : model->getVariableNames()) {
    std::cout << "initial_joint " << name << '=' << state.getVariablePosition(name) << '\n';
  }
  std::vector<double> home; // pour_return target: the transfer hold joints.
  for (const auto & name : config.arms.at("right").joints) {
    home.push_back(state.getVariablePosition(name));
  }
  state.zeroVelocities();
  state.zeroAccelerations();
  auto client = rclcpp_action::create_client<Move>(node, config.move_group_action);
  if (!client->wait_for_action_server(10s)) throw std::runtime_error("MoveGroup unavailable");
  grid.tcp = tcp;
  grid.basket = basket;
  grid.cup_height = approach.cup_height;
  auto pre_tilt = state;
  RobotTrajectory above;
  if (!plan(node, client, config, message, pre_tilt, sweep->above, "pour_above", "PTP",
          pour.ptp_speed, pour.ptp_acceleration, fixed.enabled ? &above : nullptr)) {
    throw std::runtime_error("Approach planning failed; no valid pre-tilt start state");
  }
  const auto status = check_sweep(node, client, config, pour, message, model, pre_tilt, home,
      *sweep, grid, remaining);
  if (fixed.enabled) {
    try {
      fixed.data.frame = frame;
      fixed.data.basket = {bp.x, bp.y, bp.z, observed_yaw};
      fixed.data.settings = demo_1f::settings_snapshot(values);
      save_fixed(node, client, config, pour, message, model, state, pre_tilt, home, tcp,
          *sweep, above, fixed);
    } catch (const std::exception & error) {
      report_fixed(fixed, false, error.what());
      return 2;
    }
  }
  return status;
}
} // namespace

int main(int argc, char ** argv) {
  demo_1f::initialize_moveit_logging();
  rclcpp::init(argc, argv);
  int status = 2;
  std::set<int, std::greater<int>> remaining = {130, 115, 100};
  const std::string kind = "sweep end_angle=";
  FixedSave fixed;
  try {
    auto node = std::make_shared<rclcpp::Node>("check_pour_plans");
    status = run(node, remaining, fixed);
  } catch (const std::exception & error) {
    std::cerr << "CHECK_INCOMPLETE: " << error.what()
              << "; any angle without a result was NOT_REQUESTED or INCOMPLETE, not an IK failure\n";
    for (const int angle : remaining) {
      std::cerr << kind << angle << " code=UNAVAILABLE status=INCOMPLETE reason="
                << std::quoted(error.what()) << '\n';
    }
    if (fixed.enabled) report_fixed(fixed, false, error.what());
  }
  rclcpp::shutdown();
  return status;
}

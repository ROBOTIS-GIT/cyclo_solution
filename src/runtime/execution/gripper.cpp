#include "action_dispatch.hpp"
#include "demo_1f/runtime/execution/trajectory_executor.hpp"
#include <algorithm>

namespace demo_1f {
namespace {
// One joint of a multi-joint trajectory, same timing.
trajectory_msgs::msg::JointTrajectory joint_only(
    const trajectory_msgs::msg::JointTrajectory & path, const std::string & joint) {
  const auto found = std::find(path.joint_names.begin(), path.joint_names.end(), joint);
  if (found == path.joint_names.end()) throw std::runtime_error("Gripper profile lacks " + joint);
  const auto index = found - path.joint_names.begin();
  trajectory_msgs::msg::JointTrajectory one;
  one.joint_names = {joint};
  for (const auto & point : path.points) {
    trajectory_msgs::msg::JointTrajectoryPoint copy;
    for (auto [from, to] : {std::pair{&point.positions, &copy.positions},
             std::pair{&point.velocities, &copy.velocities},
             std::pair{&point.accelerations, &copy.accelerations}}) {
      if (!from->empty()) to->push_back(from->at(index));
    }
    copy.time_from_start = point.time_from_start;
    one.points.push_back(copy);
  }
  return one;
}
} // namespace

void TrajectoryExecutor::send_gripper(const std::shared_ptr<Operation> & op) {
  const auto & arm = config_.arms.at(op->step.arm);
  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.joint_names = {arm.gripper_joint};
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = op->step.target;
  point.velocities = {0.0};
  point.time_from_start = rclcpp::Duration::from_seconds(op->step.duration);
  trajectory.points.push_back(point);
  const auto * other_side = other_gripper_side(config_, op->step);
  trajectory_msgs::msg::JointTrajectory other;
  if (other_side) {
    other.joint_names = {config_.arms.at(*other_side).gripper_joint};
    other.points = trajectory.points;
    other.points.front().positions = op->step.other_gripper_target;
  }
  if (config_.smooth_motion) {
    const auto & path = op->path.trajectory.joint_trajectory;
    if (path.points.empty()) {
      throw std::runtime_error("Gripper profile has not been validated");
    }
    trajectory = joint_only(path, arm.gripper_joint);
    if (other_side) other = joint_only(path, other.joint_names.front());
    op->step.duration = rclcpp::Duration(trajectory.points.back().time_from_start).seconds();
    if (op->step.duration + config_.settle_time + config_.gripper_stop_window >=
        op->step.timeout - elapsed(op->started)) {
      throw std::runtime_error(
          "Gripper timeout is too short for the limited trajectory and stop verification");
    }
  }
  if (other_side && publishers_.at(*other_side)->get_subscription_count() == 0) {
    throw std::runtime_error("No gripper trajectory subscriber: " + *other_side);
  }
  op->gripper_sent = Clock::now();
  if (config_.gripper_transport == "topic") {
    if (publishers_.at(op->step.arm)->get_subscription_count() == 0) {
      throw std::runtime_error("No gripper trajectory subscriber");
    }
    op->topic_command = true;
    publishers_.at(op->step.arm)->publish(trajectory);
  } else {
    Joint::Goal goal;
    goal.trajectory = trajectory;
    control_msgs::msg::JointTolerance tolerance;
    tolerance.name = arm.gripper_joint;
    tolerance.position = goal_tolerance(arm.gripper_joint, op->step);
    if (op->step.gripper_wait_only) {
      // JointTolerance -1 erases controller goal checks (0 inherits defaults).
      // Keep path checks, action acceptance/errors and cancellation intact.
      tolerance.position = tolerance.velocity = tolerance.acceleration = -1.0;
    }
    goal.goal_tolerance = {tolerance};
    goal.goal_time_tolerance = rclcpp::Duration::from_seconds(config_.settle_time);
    dispatch<Joint>(joint_clients_.at(op->step.arm), goal, op, [](const Joint::Result & result) {
      return result.error_code == Joint::Result::SUCCESSFUL
                 ? std::string{}
                 : "Controller error " + std::to_string(result.error_code) + ": " +
                       result.error_string;
    });
  }
  if (other_side) {
    // Topic, not action: one operation tracks one goal; completion waits for this finger to stop.
    publishers_.at(*other_side)->publish(other);
    op->other_gripper_sent = true;
  }
}

void TrajectoryExecutor::publish_hold(const std::shared_ptr<Operation> & op) {
  if (const auto * other = other_gripper_side(config_, op->step); other && op->other_gripper_sent) {
    hold_gripper(*other);
  }
  if (hold_gripper(op->step.arm)) op->hold_sent = true;
}

bool TrajectoryExecutor::hold_gripper(const std::string & side) {
  const auto & arm = config_.arms.at(side);
  const auto state = context_.snapshot();
  const auto it = state.joints.find(arm.gripper_joint);
  if (it == state.joints.end() || !context_.joint_fresh(it->second)) {
    return false;
  }
  trajectory_msgs::msg::JointTrajectory hold;
  hold.joint_names = {arm.gripper_joint};
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = {it->second.position};
  point.velocities = {0.0};
  point.time_from_start = rclcpp::Duration::from_seconds(0.2);
  hold.points.push_back(point);
  publishers_.at(side)->publish(hold);
  return true;
}
} // namespace demo_1f

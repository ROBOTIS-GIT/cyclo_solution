#include "demo_1f/runtime/config.hpp"
#include "demo_1f/runtime/execution/trajectory_executor.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace demo_1f {
namespace {
bool unfinished(const std::future<SmoothPath> & future) {
  return future.valid() && future.wait_for(std::chrono::seconds(0)) != std::future_status::ready;
}

} // namespace

// Every field that shapes a joint-line path or its checks.
bool TrajectoryExecutor::same_step(const Step & a, const Step & b) {
  return a.name == b.name && a.type == b.type && a.arm == b.arm && a.target == b.target &&
         a.left_target == b.left_target && a.right_target == b.right_target &&
         a.gripper_target == b.gripper_target && a.velocity_scale == b.velocity_scale &&
         a.acceleration_scale == b.acceleration_scale && a.joint_line == b.joint_line &&
         a.joint_line_replan == b.joint_line_replan && a.blend_with_next == b.blend_with_next &&
         a.tolerance == b.tolerance && a.planning_tolerance == b.planning_tolerance &&
         a.timeout == b.timeout && a.hold_arm == b.hold_arm &&
         a.hold_tolerance == b.hold_tolerance && a.strict_objects == b.strict_objects &&
         a.collision_check == b.collision_check &&
         a.endpoints_only == b.endpoints_only && a.exit_along_line == b.exit_along_line &&
         a.tcp_line_tolerance == b.tcp_line_tolerance &&
         a.tcp_drop_tolerance == b.tcp_drop_tolerance && a.point_path == b.point_path;
}

namespace {
void put(std::string & out, double value) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.6f,", value);
  out += text;
}

void put(std::string & out, const geometry_msgs::msg::Pose & pose) {
  for (const double value : {pose.position.x, pose.position.y, pose.position.z,
           pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w}) {
    put(out, value);
  }
}

std::string object_text(const moveit_msgs::msg::CollisionObject & object) {
  std::string out = object.id + "@" + object.header.frame_id + ":";
  put(out, object.pose);
  for (size_t i = 0; i < object.primitives.size(); ++i) {
    out += "|p" + std::to_string(object.primitives[i].type) + ":";
    for (const double size : object.primitives[i].dimensions) put(out, size);
    if (i < object.primitive_poses.size()) put(out, object.primitive_poses[i]);
  }
  out += "|m" + std::to_string(object.meshes.size()) + ":";
  for (const auto & pose : object.mesh_poses) put(out, pose);
  return out;
}
} // namespace

std::string TrajectoryExecutor::scene_fingerprint(const moveit_msgs::msg::PlanningScene & scene) {
  std::vector<std::string> world, attached;
  for (const auto & object : scene.world.collision_objects) world.push_back(object_text(object));
  for (const auto & object : scene.robot_state.attached_collision_objects) {
    std::string text = object.link_name + ">" + object_text(object.object) + "|t:";
    for (const auto & link : object.touch_links) text += link + ",";
    attached.push_back(text);
  }
  std::sort(world.begin(), world.end());
  std::sort(attached.begin(), attached.end());
  std::string out = "world:";
  for (const auto & text : world) out += text + ";";
  out += "acm:";
  const auto & acm = scene.allowed_collision_matrix;
  for (size_t i = 0; i < acm.entry_names.size(); ++i) {
    out += acm.entry_names[i] + "=";
    if (i < acm.entry_values.size()) {
      for (const bool enabled : acm.entry_values[i].enabled) out += enabled ? '1' : '0';
    }
    out += ";";
  }
  out += "default:";
  for (size_t i = 0; i < acm.default_entry_names.size(); ++i) {
    out += acm.default_entry_names[i] + "=" +
           (i < acm.default_entry_values.size() && acm.default_entry_values[i] ? "1;" : "0;");
  }
  out += "attached:";
  for (const auto & text : attached) out += text + ";";
  return out;
}

std::map<std::string, double> TrajectoryExecutor::expected_start(const Operation & op) const {
  const auto snapshot = context_.snapshot();
  std::map<std::string, double> side_end;
  if (side_live()) {
    const auto & path = side_->path.trajectory.joint_trajectory;
    if (side_->path_ready && !path.points.empty()) {
      for (size_t i = 0; i < path.joint_names.size(); ++i) {
        side_end[path.joint_names[i]] = path.points.back().positions.at(i);
      }
    } else if (!side_->steps.empty()) { // Not prepared yet: its path ends at the last target.
      const auto & joints = config_.arms.at(side_->arm).joints;
      for (size_t i = 0; i < joints.size(); ++i) {
        side_end[joints[i]] = side_->steps.back().target.at(i);
      }
    }
  }
  std::map<std::string, double> start;
  for (const auto & [side, arm] : config_.arms) {
    (void)side;
    auto controlled = arm.joints;
    controlled.push_back(arm.gripper_joint);
    for (const auto & name : controlled) {
      const auto given = op.start_overrides.find(name);
      const auto ending = side_end.find(name);
      start[name] = given != op.start_overrides.end() ? given->second
                    : ending != side_end.end()        ? ending->second
                                                      : snapshot.joints.at(name).position;
    }
  }
  return start;
}

bool TrajectoryExecutor::prepare_sequence(
    const std::vector<Step> & steps, const std::map<std::string, double> & start_overrides) {
  drop_prepared("replaced by a new preparation");
  const std::string name = steps.empty() ? std::string("(none)") : steps.back().name;
  MotionSequence sequence;
  sequence.steps = steps;
  std::string reason = steps.empty() ? "no steps" : validate_motion_sequence(sequence, config_);
  for (const auto & step : steps) {
    // Joint lines need no MoveIt goal, so nothing is sent while the path is prepared.
    if (!step.joint_line || (step.type != "dual_joint" && step.type != "dual_joint_gripper")) {
      reason = "only joint-line coordinated steps are prepared ahead";
    }
  }
  for (const auto & [joint, value] : start_overrides) {
    if (!std::isfinite(value)) reason = "non-finite start for " + joint;
  }
  if (reason.empty() && (!config_.smooth_motion || !robot_model_ ||
                            !scene_client_->service_is_ready())) {
    reason = "smoothed motion or planning scene unavailable";
  }
  if (reason.empty()) context_.ready(reason);
  if (!reason.empty()) {
    RCLCPP_INFO(node_.get_logger(), "Prepared ahead %s not started: %s", name.c_str(),
        reason.c_str());
    return false;
  }
  auto ahead = std::make_shared<Operation>();
  ahead->ahead = true;
  ahead->start_overrides = start_overrides;
  ahead->steps = steps;
  ahead->step = steps.back();
  ahead->step.timeout = 0;
  for (const auto & step : steps) ahead->step.timeout += step.timeout;
  ahead->result.phase = steps.front().name;
  prepared_ = ahead;
  try {
    request_scene(ahead, false); // Same path as start_sequence, from the expected start.
  } catch (const std::exception & error) {
    prepared_.reset();
    RCLCPP_INFO(node_.get_logger(), "Prepared ahead %s not started: %s", name.c_str(),
        error.what());
    return false;
  }
  return true;
}

void TrajectoryExecutor::discard_prepared() {
  drop_prepared("discard requested");
}

void TrajectoryExecutor::drop_prepared(const std::string & reason) {
  const auto ahead = prepared_;
  if (!ahead) return;
  RCLCPP_INFO(node_.get_logger(), "Prepared ahead %s discarded: %s", ahead->step.name.c_str(),
      reason.c_str());
  ahead->cancel_requested = true; // A late scene reply stops at request_scene.
  if (unfinished(ahead->preparation)) retired_operations_.push_back(ahead);
  prepared_.reset();
}

void TrajectoryExecutor::collect_prepared() {
  const auto ahead = prepared_;
  if (!ahead) return;
  if (ahead->result.state == ExecutionState::Failed) {
    drop_prepared("preparation failed: " + ahead->result.detail);
    return;
  }
  if (ahead->result.state != ExecutionState::Running || !ahead->preparation.valid() ||
      unfinished(ahead->preparation)) {
    return;
  }
  try {
    ahead->path = ahead->preparation.get();
    ahead->result.state = ExecutionState::Succeeded;
    RCLCPP_INFO(node_.get_logger(), "Prepared ahead %s: %.3f s", ahead->step.name.c_str(),
        elapsed(ahead->started));
  } catch (const std::exception & error) {
    drop_prepared(std::string("preparation failed: ") + error.what());
  }
}

std::shared_ptr<TrajectoryExecutor::Operation> TrajectoryExecutor::take_prepared(
    const std::vector<Step> & steps, std::string & why, double & start_error) {
  collect_prepared();
  const auto ahead = prepared_;
  why.clear();
  start_error = 0;
  if (!ahead) return nullptr;
  if (ahead->result.state == ExecutionState::Running) {
    why = "preparation not finished";
  } else if (ahead->result.state != ExecutionState::Succeeded) {
    why = "preparation failed: " + ahead->result.detail;
  } else if (steps.size() != ahead->steps.size() ||
             !std::equal(steps.begin(), steps.end(), ahead->steps.begin(), same_step)) {
    why = "different steps";
  } else {
    // Same tolerances as the check before sending: a held gripper may creep.
    const auto snapshot = context_.snapshot();
    for (const auto & [name, planned] : ahead->preparation_positions) {
      const auto measured = snapshot.joints.find(name);
      if (measured == snapshot.joints.end()) {
        why = "missing joint feedback: " + name;
        break;
      }
      const bool held = context_.is_gripper_joint(name) &&
          std::none_of(steps.begin(), steps.end(), [&](const Step & step) {
            return (step.type == "joint_gripper" || step.type == "dual_joint_gripper") &&
                   config_.arms.count(step.arm) && config_.arms.at(step.arm).gripper_joint == name;
          });
      const double tolerance = held && config_.held_gripper_start_tolerance > 0
                                   ? config_.held_gripper_start_tolerance
                                   : config_.continuous_start_tolerance;
      const double error = std::abs(measured->second.position - planned);
      start_error = std::max(start_error, error);
      if (error > tolerance) {
        char text[128];
        std::snprintf(text, sizeof(text), " (planned %.3f, measured %.3f, tolerance %.3f)",
            planned, measured->second.position, tolerance);
        why = "start differs: " + name + text;
        break;
      }
    }
  }
  if (!why.empty()) {
    drop_prepared(why);
    return nullptr;
  }
  prepared_.reset(); // Taken: its future was already collected.
  return ahead;
}

void TrajectoryExecutor::verify_prepared(const std::shared_ptr<Operation> & op,
    const std::shared_ptr<Operation> & ahead, double start_error) {
  if (!scene_client_->service_is_ready()) {
    throw std::runtime_error("Planning scene service unavailable");
  }
  // No motion action is outstanding while this read-only service is pending.
  op->action_terminal = true;
  op->action_success = false;
  op->cancel_action = {};
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  request->components.components = 1023;
  scene_client_->async_send_request(request,
      [this, op, ahead, start_error](
          rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedFuture future) {
        if (operation_ != op || op->cancel_requested ||
            op->result.state != ExecutionState::Running) {
          return;
        }
        std::string fingerprint;
        try {
          fingerprint = scene_fingerprint(future.get()->scene);
        } catch (const std::exception & error) {
          op->result = {ExecutionState::Failed, "PATH_PREPARATION_FAILED", error.what()};
          return;
        }
        if (fingerprint != ahead->scene_fingerprint) {
          RCLCPP_INFO(node_.get_logger(), "Prepared ahead %s discarded: planning scene changed",
              ahead->step.name.c_str());
          try {
            request_scene(op, false); // As start_sequence without a prepared path.
          } catch (const std::exception & error) {
            op->result = {ExecutionState::Failed, "SCENE_UNAVAILABLE", error.what()};
          }
          return;
        }
        // tick() then runs the usual checks before sending, as for a path prepared here.
        op->planned_segments = ahead->planned_segments;
        op->planned_start = ahead->planned_start;
        op->planning_scene = ahead->planning_scene;
        op->joint_targets = ahead->joint_targets;
        op->preparation_positions = ahead->preparation_positions;
        op->result.phase = ahead->result.phase;
        std::promise<SmoothPath> ready;
        ready.set_value(std::move(ahead->path));
        op->preparation = ready.get_future();
        op->preparation_started = op->started;
        RCLCPP_INFO(node_.get_logger(), "Prepared ahead %s used (start error max %.4f rad)",
            op->step.name.c_str(), start_error);
      });
}
} // namespace demo_1f

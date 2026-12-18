#include "demo_1f/motions/pick/pick_cup_motion.hpp"
#include "demo_1f/motions/initial/initial_pose_motion.hpp"
#include "demo_1f/runtime/geometry/tcp_roll.hpp"
#include <string>
#include <cmath>
#include <cstdio>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace demo_1f {
namespace {
constexpr double initial_pose_wait = 1.0; // s for the arrived arm to read still.
constexpr double saved_cup_match = .005;  // m: one fresh frame this close to the saved cup is enough.
constexpr double held_min = .28, held_max = .40; // rad: left fingers on the cup
constexpr int max_regrasps = 3;                    // Then CUP_GRASP_EMPTY for the operator.
} // namespace

PickCupMotion::PickCupMotion(const Config & robot,
    const ApproachConfig & config,
    const PickCupConfig & pick,
    RobotContext & context,
    ExecutorPort & executor,
    ApproachScenePort & scene)
    : CupMotion(robot, config, context, executor, scene), observer_(context, config), pick_(pick) {}

void PickCupMotion::reset() {
  start_joints_.clear();
  direct_failure_.clear();
  lift_line_ = false;
  handover_steps_.clear();
  handover_receiver_.clear();
  continued_ = false;
  saved_cup_.reset();
  near_frame_.reset();
  grasps_ = 0;
  empty_grasp_.clear();
}

bool PickCupMotion::continue_into(std::vector<Step> handover_steps, std::string receiver) {
  if (!running() || !execute_ || phase_ != initial_phase() || handover_steps.empty() ||
      !robot_.arms.count(receiver) || receiver == arm_) {
    return false;
  }
  handover_steps_ = std::move(handover_steps);
  handover_receiver_ = std::move(receiver);
  return true;
}

void PickCupMotion::record_pick(const std::optional<std::vector<double>> & lifted) {
  PickRecord record{arm_, pregrasp_, grasp_tcp_, {}};
  if (lifted) {
    record.lifted_joints = *lifted;
    last_pick_ = record;
    return;
  }
  const auto snapshot = context_.snapshot();
  for (const auto & name : robot_.arms.at(arm_).joints) {
    const auto joint = snapshot.joints.find(name);
    if (joint == snapshot.joints.end()) {
      return; // No place target without full joint feedback.
    }
    record.lifted_joints.push_back(joint->second.position);
  }
  last_pick_ = record;
}

Step PickCupMotion::pose_step(
    const std::string & name, const geometry_msgs::msg::Pose & pose) const {
  Step s;
  s.name = name;
  s.type = "pose"; // Full pose: Pilz PTP from the nearest IK solution; no wide arm swings.
  s.arm = arm_;
  s.frame = robot_.planning_frame;
  s.velocity_scale = pick_.speed;
  s.acceleration_scale = pick_.acceleration;
  s.timeout = 45;
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  s.target = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
  return s;
}

Step PickCupMotion::linear_step(
    const std::string & name, const geometry_msgs::msg::Pose & pose) const {
  Step s;
  s.name = name;
  s.type = "linear";
  s.arm = arm_;
  s.frame = robot_.planning_frame;
  s.velocity_scale = pick_.insert_speed;
  s.acceleration_scale = pick_.insert_acceleration;
  s.timeout = 30;
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  s.target = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
  return s;
}

bool PickCupMotion::move(const std::string & name, const geometry_msgs::msg::Pose & pose) {
  phase(name);
  approach_target_.header.frame_id = robot_.planning_frame;
  approach_target_.pose = pose;
  return execute_step(pose_step(name, pose));
}

bool PickCupMotion::linear(const std::string & name, const geometry_msgs::msg::Pose & pose) {
  phase(name);
  approach_target_.header.frame_id = robot_.planning_frame;
  approach_target_.pose = pose;
  return execute_step(linear_step(name, pose));
}

void PickCupMotion::prepare_continuous() {
  // Planned pregrasp heading: nothing waits for a measured arrival.
  auto rim = body_.position;
  rim.z += config_.cup_height / 2;
  const auto insert = cup_insert_pose(pregrasp_, rim, config_.cup_height, pick_);
  if (!insert) {
    fail("PICK_GEOMETRY_INVALID", "Cannot determine planned pregrasp heading");
    return;
  }
  insert_ = *insert;
  allow_contact("PICK_CONTINUOUS_SCENE");
}

void PickCupMotion::start_continuous() {
  auto approach = pose_step("PICK_PREGRASP", pregrasp_);
  approach.strict_objects = {"demo_place_cup"}; // Contact is allowed only after the pregrasp.
  // Pilz plans give the endpoint joints; the executed insert is a checked straight joint line.
  auto insert = linear_step("PICK_INSERT", insert_);
  insert.endpoints_only = true;
  insert.tcp_line_tolerance = pick_.insert_line_tolerance;
  insert.tcp_drop_tolerance = pick_.insert_drop_tolerance;
  const std::vector<Step> steps = {approach, insert};
  phase("PICK_CONTINUOUS");
  approach_target_.header.frame_id = robot_.planning_frame;
  approach_target_.pose = insert_;
  std::string reason;
  if (!context_.ready(reason) || !executor_.ready(MotionSequence{"", "", "", steps, ""}, reason)) {
    step_by_step("; continuous approach not ready: " + reason);
    return;
  }
  if (!executor_.start_sequence(steps)) {
    step_by_step("; continuous approach not started: " + executor_.result().detail);
    return;
  }
  moving_ = true;
}

void PickCupMotion::step_by_step(const std::string & why) {
  direct_failure_ += why;
  RCLCPP_WARN(rclcpp::get_logger("handover_demo.cup"), "Pick falls back to separate steps%s",
      why.c_str());
  apply_scene("PICK_STEP_SCENE"); // Restore cup/finger checks before the separate PTP.
}

void PickCupMotion::begin_attempt() {
  std::string away;
  if (!arm_at_initial_pose(robot_, context_, arm_, away)) {
    result_.detail = away;
    if (elapsed(phase_started_) > initial_pose_wait) {
      fail("CUP_NOT_FOUND", away + "; the cup is measured only there, run menu 1 first");
    }
    return;
  }
  last_pick_.reset(); // A real attempt invalidates the old place target; a refusal does not.
  attempt_started_ = Clock::now();
  std::string reason;
  double position_error = 0;
  geometry_msgs::msg::PoseStamped saved;
  if (observer_.poll(cup_id_, saved, position_error, reason)) saved_cup_ = saved.pose.position;
  near_frame_.reset();
  open_gripper();
}

void PickCupMotion::watch_frame() {
  if (!saved_cup_) return;
  geometry_msgs::msg::PoseStamped frame;
  std::string reason;
  if (!observer_.poll_frame(cup_id_, frame, reason, attempt_started_)) return;
  const auto & p = frame.pose.position;
  // The newest valid frame decides: a far one sends the pick back to the 3-sample track.
  if (std::hypot(p.x - saved_cup_->x, p.y - saved_cup_->y) <= saved_cup_match) {
    near_frame_ = frame;
  } else {
    near_frame_.reset();
  }
}

void PickCupMotion::observe() {
  std::string reason;
  double position_error = 0;
  const auto after = execute_ ? std::optional<TimePoint>(attempt_started_) : std::nullopt;
  if (execute_) watch_frame();
  const bool one_frame = near_frame_.has_value();
  if (one_frame) {
    estimated_cup_pose_ = *near_frame_;
  } else if (!observer_.poll(cup_id_, estimated_cup_pose_, position_error, reason, after)) {
    result_.detail = reason;
    if (elapsed(phase_started_) > config_.observation_timeout) {
      fail("CUP_NOT_FOUND", reason);
    }
    return;
  }
  body_ = estimated_cup_pose_.pose;
  // Fixed heading, whatever the start pose.
  const double yaw = pick_.approach_yaw_deg * M_PI / 180;
  auto rim = body_.position;
  rim.z += config_.cup_height / 2;
  pregrasp_ = cup_grasp_pose(rim, config_.cup_height, pick_, yaw);
  pregrasp_.position.x -= pick_.stand_off * std::cos(yaw);
  pregrasp_.position.y -= pick_.stand_off * std::sin(yaw);
  approach_target_.header = estimated_cup_pose_.header;
  approach_target_.pose = pregrasp_;
  if (!execute_) {
    result_.state = "SUCCEEDED";
    result_.sequence_completed = true;
    result_.detail = "Pregrasp preview; BODY assumed cup middle; IK/path not verified; "
                     "insert, close and lift are not previewed";
    return;
  }
  log_observation(one_frame ? "1 frame near the saved cup" : "3-sample track");
  apply_scene();
}

void PickCupMotion::log_observation(const char * how) const {
  const auto & p = body_.position;
  char shift[48] = "no saved cup before";
  if (saved_cup_) {
    std::snprintf(shift, sizeof(shift), "%.1f mm from the saved one",
        1000 * std::hypot(p.x - saved_cup_->x, p.y - saved_cup_->y));
  }
  RCLCPP_INFO(rclcpp::get_logger("handover_demo.cup"),
      "Pick cup measured again (%s): %s, image age %.2f s, %.2f s after the start (waited %.2f s)",
      how, shift, (context_.now() - rclcpp::Time(estimated_cup_pose_.header.stamp)).seconds(),
      elapsed(attempt_started_), elapsed(phase_started_));
}

void PickCupMotion::approach_cup() {
  if (!capture_arm_joints()) return;
  std::string away;
  if (pick_.continuous_insert && !pick_.stop_at_pregrasp &&
      arm_at_initial_pose(robot_, context_, arm_, away)) {
    prepare_continuous();
    return;
  }
  if (pick_.continuous_insert && !pick_.stop_at_pregrasp) {
    RCLCPP_INFO(rclcpp::get_logger("handover_demo.cup"),
        "Pick uses separate steps: %s", away.c_str());
  }
  move("PICK_PREGRASP", pregrasp_);
}

bool PickCupMotion::open_gripper() {
  Step s;
  s.name = "PICK_OPEN";
  s.type = "gripper";
  s.arm = arm_;
  s.target = {0.0};
  s.duration = 1.0;
  s.timeout = 8;
  s.velocity_scale = config_.gripper_scale;
  s.acceleration_scale = config_.gripper_acceleration;
  phase(s.name);
  return execute_step(s);
}

bool PickCupMotion::grip_held() {
  const auto logger = rclcpp::get_logger("handover_demo.cup");
  const auto & name = robot_.arms.at(arm_).gripper_joint;
  const auto snapshot = context_.snapshot();
  const auto joint = snapshot.joints.find(name);
  ++grasps_;
  std::string why;
  if (joint == snapshot.joints.end()) {
    why = "angle unknown (no " + name + " feedback)";
  } else {
    const double angle = joint->second.position;
    const double velocity = joint->second.velocity.value_or(NAN);
    char text[96];
    std::snprintf(text, sizeof(text), "angle %.3f rad, velocity %.3f", angle, velocity);
    if (angle > held_max) {
      why = std::string(text) + " above the held range";
    } else {
      // Below the range: fingers cannot pass the cup; logged, not recovered.
      if (angle < held_min) {
        RCLCPP_WARN(logger, "Pick grip %s below held %.2f-%.2f", text, held_min, held_max);
      } else {
        RCLCPP_INFO(logger, "Pick grip %s (held %.2f-%.2f)", text, held_min, held_max);
      }
      return true;
    }
  }
  empty_grasp_ = "Grasp " + std::to_string(grasps_) + " empty: " + why;
  result_.detail = empty_grasp_;
  RCLCPP_WARN(logger, "Pick %s; open, back out, initial pose%s", empty_grasp_.c_str(),
      grasps_ > max_regrasps ? ", then CUP_GRASP_EMPTY" : ", then grasp again");
  return false;
}

void PickCupMotion::recover() {
  Step s;
  s.name = "PICK_RECOVER_OPEN";
  s.type = "gripper";
  s.arm = arm_;
  s.target = {0.0};
  s.duration = 1.0;
  s.timeout = 8;
  s.velocity_scale = config_.gripper_scale;
  s.acceleration_scale = config_.gripper_acceleration;
  phase(s.name);
  execute_step(s);
}

void PickCupMotion::recover_home() {
  std::string reason;
  const auto home = initial_arm_target(robot_, arm_, reason);
  if (!home) {
    fail("PICK_RECOVERY_FAILED", "PICK_RECOVER_HOME: " + reason);
    return;
  }
  Step s;
  s.name = "PICK_RECOVER_HOME";
  s.type = "joint";
  s.arm = arm_;
  s.target = home->joints;
  s.tolerance = home->tolerance; // Arrival passes the next attempt's initial-pose check.
  s.planning_tolerance = .0005;
  s.velocity_scale = pick_.speed;
  s.acceleration_scale = pick_.acceleration;
  s.timeout = 45;
  phase(s.name);
  execute_step(s);
}

void PickCupMotion::after_recovery() {
  if (grasps_ > max_regrasps) {
    fail("CUP_GRASP_EMPTY", empty_grasp_ + "; " + std::to_string(grasps_) +
        " grasps empty, arm at the initial pose, gripper open");
    return;
  }
  // Fresh measurement and the same pick again; the handover steps stay.
  direct_failure_.clear();
  phase("PICK_APPROACH");
}

bool PickCupMotion::close_gripper() {
  Step s;
  s.name = "PICK_CLOSE";
  s.type = "gripper";
  s.arm = arm_;
  s.target = {pick_.close_target};
  s.duration = pick_.close_duration;
  s.timeout = 12;
  s.velocity_scale = config_.gripper_scale;
  s.acceleration_scale = config_.gripper_acceleration;
  s.gripper_wait_only = true; // Fingers stop on the cup before the target; grasp unverified.
  phase(s.name);
  return execute_step(s);
}

std::vector<std::string> PickCupMotion::finger_links(bool with_base) const {
  const std::string prefix = arm_ == "left" ? "gripper_l_" : "gripper_r_";
  std::vector<std::string> links = {prefix + "rh_p12_rn_r1",
      prefix + "rh_p12_rn_r2",
      prefix + "rh_p12_rn_l1",
      prefix + "rh_p12_rn_l2"};
  if (with_base) {
    links.push_back(prefix + "rh_p12_rn_base");
  }
  return links;
}

bool PickCupMotion::apply_scene(const std::string & name) {
  moveit_msgs::msg::PlanningScene scene;
  scene.is_diff = true;
  scene.robot_state.is_diff = true;
  moveit_msgs::msg::CollisionObject cup;
  cup.id = "demo_place_cup";
  cup.header.frame_id = robot_.planning_frame;
  cup.operation = cup.ADD;
  shape_msgs::msg::SolidPrimitive shape;
  shape.type = shape.CYLINDER;
  shape.dimensions = {config_.cup_height, config_.inner_radius + config_.wall_thickness};
  cup.primitives = {shape};
  cup.primitive_poses = {body_};
  scene.world.collision_objects.push_back(cup);
  // Model the table from the measured rim and configured height; never delete external objects.
  moveit_msgs::msg::CollisionObject table;
  table.id = "demo_pick_table";
  table.header.frame_id = robot_.planning_frame;
  table.operation = table.ADD;
  shape_msgs::msg::SolidPrimitive box;
  box.type = box.BOX;
  box.dimensions = {.2, .2, .04};
  auto pose = body_;
  pose.position.z -= config_.cup_height / 2 + .02;
  table.primitives = {box};
  table.primitive_poses = {pose};
  scene.world.collision_objects.push_back(table);
  // Restore cup/finger checks left by an unfinished insert.
  scene.allowed_collision_matrix.entry_names = {cup.id};
  for (const auto & link : finger_links(false)) {
    scene.allowed_collision_matrix.entry_names.push_back(link);
  }
  const size_t entries = scene.allowed_collision_matrix.entry_names.size();
  scene.allowed_collision_matrix.entry_values.resize(entries);
  for (auto & row : scene.allowed_collision_matrix.entry_values) {
    row.enabled.resize(entries, false);
  }
  phase(name);
  scene_pending_ = scene_.apply(scene);
  if (!scene_pending_) {
    fail("SCENE_UNAVAILABLE", "Cannot update cup grasp scene");
  }
  return scene_pending_;
}

bool PickCupMotion::allow_contact(const std::string & name) {
  moveit_msgs::msg::PlanningScene scene;
  scene.is_diff = true;
  scene.robot_state.is_diff = true;
  // Model radius exceeds the real cup at grasp height; only this hand's fingers may touch it.
  auto & acm = scene.allowed_collision_matrix;
  acm.entry_names = {"demo_place_cup"};
  for (const auto & link : finger_links(false)) {
    acm.entry_names.push_back(link);
  }
  acm.entry_values.resize(acm.entry_names.size());
  for (size_t i = 0; i < acm.entry_names.size(); ++i) {
    auto & row = acm.entry_values[i].enabled;
    row.resize(acm.entry_names.size());
    for (size_t j = 0; j < row.size(); ++j) {
      row[j] = (i == 0) != (j == 0); // Cup-finger pairs only.
    }
  }
  phase(name);
  scene_pending_ = scene_.apply(scene);
  if (!scene_pending_) {
    fail("SCENE_UNAVAILABLE", "Cannot allow finger contact with cup");
  }
  return scene_pending_;
}

bool PickCupMotion::attach_cup() {
  moveit_msgs::msg::PlanningScene scene;
  scene.is_diff = true;
  scene.robot_state.is_diff = true;
  moveit_msgs::msg::AttachedCollisionObject held;
  held.link_name = robot_.arms.at(arm_).tcp;
  held.object.id = "demo_place_cup";
  held.object.header.frame_id = robot_.planning_frame;
  held.object.operation = held.object.ADD; // No geometry: MoveIt moves the world cup to the hand.
  held.touch_links = finger_links(true);
  scene.robot_state.attached_collision_objects.push_back(held);
  // The pick table top is flush with the cup bottom; allow that contact for the lift start.
  scene.allowed_collision_matrix.entry_names = {held.object.id, "demo_pick_table"};
  scene.allowed_collision_matrix.entry_values.resize(2);
  scene.allowed_collision_matrix.entry_values[0].enabled = {false, true};
  scene.allowed_collision_matrix.entry_values[1].enabled = {true, false};
  phase("PICK_ATTACH");
  scene_pending_ = scene_.apply(scene);
  if (!scene_pending_) {
    fail("SCENE_UNAVAILABLE", "Cannot attach cup to hand");
  }
  return scene_pending_;
}

void PickCupMotion::prepare_insert() {
  const auto tcp = context_.pose_of(robot_.arms.at(arm_).tcp);
  if (!tcp) {
    fail("TCP_TF_MISSING", "Cannot read measured pregrasp TCP");
    return;
  }
  pregrasp_ = tcp->pose;
  auto rim = body_.position;
  rim.z += config_.cup_height / 2;
  const auto insert = cup_insert_pose(pregrasp_, rim, config_.cup_height, pick_);
  if (!insert) {
    fail("PICK_GEOMETRY_INVALID", "Cannot determine measured pregrasp heading");
    return;
  }
  const auto & a = pregrasp_.position;
  const auto & b = insert->position;
  if (std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z) >
      pick_.stand_off + pick_.insert_depth + .03) {
    fail("PICK_GEOMETRY_INVALID", "Insert distance exceeds stand_off + insert_depth + 3cm");
    return;
  }
  insert_ = *insert;
  allow_contact();
}

bool PickCupMotion::capture_arm_joints(bool both_arms) {
  start_joints_.clear();
  const auto snapshot = context_.snapshot();
  for (const auto & [side, arm] : robot_.arms) {
    if (!both_arms && side != arm_) continue;
    for (const auto & name : arm.joints) {
      const auto joint = snapshot.joints.find(name);
      if (joint == snapshot.joints.end()) {
        fail("ROBOT_NOT_READY", "Missing joint feedback: " + name);
        return false;
      }
      start_joints_[name] = joint->second.position;
    }
  }
  return true;
}

bool PickCupMotion::arm_unmoved() const {
  const auto snapshot = context_.snapshot();
  for (const auto & [name, position] : start_joints_) {
    const auto joint = snapshot.joints.find(name);
    if (joint == snapshot.joints.end() ||
        std::abs(joint->second.position - position) > robot_.continuous_start_tolerance) {
      return false;
    }
  }
  return !start_joints_.empty();
}

void PickCupMotion::clear_above() {
  auto clear = pregrasp_;
  clear.position.z = body_.position.z + config_.cup_height / 2 + pick_.clear_height;
  move("PICK_CLEAR", clear);
}

std::optional<Step> PickCupMotion::lift_step() {
  const auto tcp = context_.pose_of(robot_.arms.at(arm_).tcp);
  if (!tcp) {
    fail("TCP_TF_MISSING", "Cannot compute lift from measured TCP");
    return std::nullopt;
  }
  grasp_tcp_ = tcp->pose;
  lift_target_ = tcp->pose;
  lift_target_.position.z += pick_.lift_height;
  // PTP endpoint (IK at the end only) run as a checked straight joint line; LIN if rejected.
  auto step = pose_step("PICK_LIFT", lift_target_);
  step.velocity_scale = pick_.lift_speed;
  step.acceleration_scale = pick_.lift_acceleration;
  step.endpoints_only = true;
  step.tcp_line_tolerance = pick_.insert_line_tolerance;
  approach_target_.header.frame_id = robot_.planning_frame;
  approach_target_.pose = lift_target_;
  return step;
}

void PickCupMotion::lift() {
  const auto made = lift_step();
  if (!made) return;
  const auto & step = *made;
  phase("PICK_LIFT");
  std::string reason;
  if (!capture_arm_joints()) return;
  if (!context_.ready(reason) || !executor_.ready(MotionSequence{"", "", "", {step}, ""}, reason) ||
      !executor_.start_sequence({step})) {
    lift_by_line("; joint-line lift not started: " +
        (reason.empty() ? executor_.result().detail : reason));
    return;
  }
  lift_line_ = true;
  moving_ = true;
}

void PickCupMotion::lift_by_line(const std::string & why) {
  lift_line_ = false;
  RCLCPP_WARN(rclcpp::get_logger("handover_demo.cup"), "Lift falls back to Pilz LIN%s",
      why.c_str());
  direct_failure_ += why;
  linear("PICK_LIFT", lift_target_);
}

void PickCupMotion::lift_into_handover() {
  auto lifting = lift_step();
  if (!lifting) return;
  lifting->exit_along_line = true; // Straight up to the lift end, then on into the handover.
  std::vector<Step> steps = {*lifting};
  steps.insert(steps.end(), handover_steps_.begin(), handover_steps_.end());
  phase("PICK_TO_HANDOVER");
  if (!capture_arm_joints(true)) return; // The handover steps move both arms.
  std::string reason;
  if (!context_.ready(reason) || !executor_.ready(MotionSequence{"", "", "", steps, ""}, reason)) {
    no_blend("not ready: " + reason);
    return;
  }
  if (!executor_.start_sequence(steps)) {
    no_blend("not started: " + executor_.result().detail);
    return;
  }
  moving_ = true;
}

void PickCupMotion::no_blend(const std::string & why) {
  RCLCPP_WARN(rclcpp::get_logger("handover_demo.cup"),
      "Cup lift does not blend into the handover: %s", why.c_str());
  handover_steps_.clear();
  phase("PICK_HANDOVER_REVOKE"); // Receiver contact off again before the plain lift.
  scene_pending_ = scene_.apply(make_cup_contact_scene(robot_, handover_receiver_, false));
  if (!scene_pending_) {
    fail("SCENE_UNAVAILABLE", "Cannot revoke receiver contact with the cup");
  }
}

void PickCupMotion::finish_blend() {
  // The place target is the planned lift end the path passed, never a guess.
  const auto lifted = executor_.planned_step_end("PICK_LIFT", arm_);
  if (!lifted || lifted->size() != robot_.arms.at(arm_).joints.size()) {
    fail("PICK_RECORD_MISSING",
        "PICK_TO_HANDOVER: planned lift end joints unavailable; the cup has no place target");
    return;
  }
  record_pick(*lifted);
  continued_ = true;
  at_observation_pose_ = true;
  result_.state = "SUCCEEDED";
  result_.sequence_completed = true;
  result_.detail = "Cup grasped, lifted and the " + handover_receiver_ +
      " hand inserted in one path; holding is not sensor-verified";
  phase("PICK_COMPLETE");
}

void PickCupMotion::finish_approach() {
  const auto tcp = context_.pose_of(robot_.arms.at(arm_).tcp);
  if (!tcp || !tcp_yaw(tcp->pose.orientation)) {
    fail("TCP_TF_MISSING", "Cannot save measured pregrasp orientation");
    return;
  }
  pregrasp_ = tcp->pose;
  approach_target_.pose = pregrasp_;
  at_observation_pose_ = true;
  result_.state = "SUCCEEDED";
  result_.sequence_completed = true;
  result_.detail = "Pregrasp reached; stopped before contact. No grasp command issued";
  phase("PICK_APPROACH_READY");
}

void PickCupMotion::tick() {
  if (!running()) {
    return;
  }
  if (phase_ == "PICK_APPROACH") {
    const auto error = pick_.validate(config_.cup_height);
    if (!error.empty()) {
      fail("PICK_CONFIG_INVALID", error);
    } else if (execute_) {
      begin_attempt();
    } else {
      phase("PICK_OBSERVE");
    }
    if (phase_ != "PICK_OBSERVE") return;
  }
  if (phase_ == "PICK_OBSERVE") {
    observe();
    return;
  }
  std::string health;
  if (!context_.ready(health)) {
    if (moving_) {
      executor_.cancel("ROBOT_STATE_INVALID", health);
    } else if (!scene_pending_) {
      fail("ROBOT_STATE_INVALID", health);
      return;
    }
  }
  executor_.tick();
  if (scene_pending_) {
    const auto r = scene_.poll();
    if (r.state == ExecutionState::Running) {
      return;
    }
    scene_pending_ = false;
    if (r.state != ExecutionState::Succeeded) {
      fail(r.code, r.detail);
      return;
    }
    if (result_.state == "CANCELLING") {
      result_.state = "CANCELLED";
      result_.code = "CANCELLED";
      return;
    }
    if (phase_ == "PICK_SCENE") {
      approach_cup();
    } else if (phase_ == "PICK_CONTACT_SCENE") {
      linear("PICK_INSERT", insert_);
    } else if (phase_ == "PICK_CONTINUOUS_SCENE") {
      start_continuous();
    } else if (phase_ == "PICK_STEP_SCENE") {
      move("PICK_PREGRASP", pregrasp_);
    } else if (phase_ == "PICK_ATTACH" && !handover_steps_.empty()) {
      // Receiver contact first, as the separate handover does before its path.
      phase("PICK_HANDOVER_SCENE");
      scene_pending_ = scene_.apply(make_cup_contact_scene(robot_, handover_receiver_));
      if (!scene_pending_) fail("SCENE_UNAVAILABLE", "Cannot allow receiver contact with the cup");
    } else if (phase_ == "PICK_HANDOVER_SCENE") {
      lift_into_handover();
    } else if (phase_ == "PICK_ATTACH" || phase_ == "PICK_HANDOVER_REVOKE") {
      lift();
    }
    return;
  }
  if (phase_ == "PICK_OPEN") watch_frame(); // Invalid frames overwrite the cache: look every tick.
  if (moving_) {
    const auto r = executor_.result();
    if (r.state == ExecutionState::Running || r.state == ExecutionState::Cancelling) {
      return;
    }
    moving_ = false;
    if (r.state == ExecutionState::StopUnconfirmed) {
      fail("STOP_UNCONFIRMED", r.detail);
      return;
    }
    if (result_.state == "CANCELLING" || r.state == ExecutionState::Cancelled) {
      result_.state = "CANCELLED";
      result_.code = "CANCELLED";
      return;
    }
    if (r.state != ExecutionState::Succeeded) {
      // Continuous path rejected before motion: the separate PTP -> LIN steps.
      if (phase_ == "PICK_CONTINUOUS" && r.state == ExecutionState::Failed && arm_unmoved()) {
        step_by_step("; continuous approach failed first: " + r.detail);
        return;
      }
      // Direct PTP blocked before motion: clear above the pregrasp, then lower straight down.
      if (phase_ == "PICK_PREGRASP" && r.state == ExecutionState::Failed && arm_unmoved()) {
        direct_failure_ += "; direct PTP failed first: " + r.detail;
        clear_above();
        return;
      }
      // Blended path rejected before motion: contact revoked, then the plain lift.
      if (phase_ == "PICK_TO_HANDOVER" && r.state == ExecutionState::Failed && arm_unmoved()) {
        no_blend("failed before motion: " + r.detail);
        return;
      }
      // Joint-line lift rejected before motion: Pilz LIN.
      if (phase_ == "PICK_LIFT" && lift_line_ && r.state == ExecutionState::Failed &&
          arm_unmoved()) {
        lift_by_line("; joint-line lift failed first: " + r.detail);
        return;
      }
      fail(r.code, phase_ + ": " + r.detail + direct_failure_);
      return;
    }
    result_.last_completed_step = phase_;
    if (phase_ == "PICK_OPEN") {
      phase("PICK_OBSERVE"); // Measured while opening; usually already there.
    } else if (phase_ == "PICK_CLEAR") {
      linear("PICK_LOWER", pregrasp_);
    } else if (phase_ == "PICK_PREGRASP" || phase_ == "PICK_LOWER") {
      if (pick_.stop_at_pregrasp) {
        finish_approach();
      } else {
        prepare_insert();
      }
    } else if (phase_ == "PICK_INSERT" || phase_ == "PICK_CONTINUOUS") {
      close_gripper();
    } else if (phase_ == "PICK_CLOSE") {
      if (grip_held()) {
        attach_cup();
      } else {
        recover();
      }
    } else if (phase_ == "PICK_RECOVER_OPEN") {
      linear("PICK_RECOVER_BACK", pregrasp_); // The insert line, reversed.
    } else if (phase_ == "PICK_RECOVER_BACK") {
      recover_home();
    } else if (phase_ == "PICK_RECOVER_HOME") {
      after_recovery();
    } else if (phase_ == "PICK_TO_HANDOVER") {
      finish_blend();
    } else if (phase_ == "PICK_LIFT") {
      record_pick();
      at_observation_pose_ = true;
      result_.state = "SUCCEEDED";
      result_.sequence_completed = true;
      result_.detail = "Cup grasped and lifted; holding is not sensor-verified";
      phase("PICK_COMPLETE");
    }
  }
}
} // namespace demo_1f

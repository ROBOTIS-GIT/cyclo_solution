#include "demo_1f/motions/place/refine_cup_motion.hpp"
#include "demo_1f/runtime/geometry/tcp_roll.hpp"
#include <algorithm>
#include <cmath>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace demo_1f {
namespace {
double distance(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b) {
  return std::hypot(std::hypot(a.x - b.x, a.y - b.y), a.z - b.z);
}
} // namespace

geometry_msgs::msg::Pose tilt_tcp_target(
    const geometry_msgs::msg::Pose & pose, double degrees, double ceiling_degrees) {
  const auto pitch = tcp_pitch(pose.orientation);
  const auto yaw = tcp_yaw(pose.orientation);
  if (!pitch || !yaw || !std::isfinite(degrees) || degrees <= 0 ||
      !std::isfinite(ceiling_degrees) || ceiling_degrees <= 0 || ceiling_degrees > 80 ||
      *pitch + degrees * M_PI / 180 > ceiling_degrees * M_PI / 180 + 1e-9) {
    throw std::invalid_argument("Downward pitch target is invalid or exceeds observation ceiling");
  }
  tf2::Quaternion rotation;
  tf2::fromMsg(pose.orientation, rotation);
  // Increase hand pitch about the horizontal left axis for this heading.
  // This preserves hand yaw/roll even when hand roll is nonzero (forward=-TCP Z).
  const tf2::Vector3 axis(-std::sin(*yaw), std::cos(*yaw), 0);
  const tf2::Quaternion delta(axis, degrees * M_PI / 180);
  auto target = pose;
  target.orientation = tf2::toMsg((delta * rotation).normalized());
  return target; // TCP position stays exactly fixed.
}

bool RefineCupMotion::dispatch_refinement(const geometry_msgs::msg::Pose & pose) {
  Step step;
  step.name = phase_;
  const bool correction = phase_ == "CORRECT_TO_CUP_CENTER";
  step.type = correction ? "pose" : "linear";
  if (correction) {
    step.orientation_slack = 10.0 * M_PI / 180.0;
    step.tcp_path_margin = planning_retries_ >= 2 ? .06 : .04;
    step.planning_time = planning_retries_ == 0 ? 3.0 : 5.0;
    step.tcp_path_min_z = estimated_cup_pose_.pose.position.z + .015;
  }
  step.arm = arm_;
  step.frame = robot_.planning_frame;
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  step.target = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
  step.timeout = 30;
  // Cartesian LIN can amplify joint acceleration near difficult arm configurations.
  step.velocity_scale = correction ? config_.refine_correction_speed : config_.refine_speed;
  step.acceleration_scale =
      correction ? config_.refine_correction_acceleration : config_.refine_acceleration;
  approach_target_.pose = pose;
  return execute_step(step);
}

void RefineCupMotion::tilt_to_observe() {
  if (!execute_) {
    fail("RIM_NOT_CONFIRMED", "Rim not confirmed; preview performs no pitch adjustment");
    return;
  }
  const auto tcp = context_.pose_of(robot_.arms.at(arm_).tcp);
  if (!tcp) {
    fail("TCP_TF_MISSING", "Cannot compute fixed-position pitch adjustment");
    return;
  }
  if (!tilt_origin_) {
    tilt_origin_ = tcp;
  }
  if (distance(tcp->pose.position, tilt_origin_->pose.position) > .01) {
    fail("ROBOT_MOVED", "TCP position changed during observation adjustments");
    return;
  }
  geometry_msgs::msg::Pose target;
  double next_tilt = 0;
  try {
    const auto origin_pitch = tcp_pitch(tilt_origin_->pose.orientation);
    if (!origin_pitch) throw std::invalid_argument("Cannot determine starting TCP pitch");
    const double available = config_.refine_pitch_ceiling_deg - *origin_pitch * 180 / M_PI;
    next_tilt = std::min(tilt_progress_deg_ + config_.refine_pitch_step_deg, available);
    if (next_tilt <= tilt_progress_deg_ + 1e-6) {
      throw std::invalid_argument("Rim not confirmed at the observation pitch ceiling");
    }
    // Anchor every target to the original pose; the last increment stops at the ceiling.
    target = tilt_tcp_target(tilt_origin_->pose, next_tilt, config_.refine_pitch_ceiling_deg);
  } catch (const std::invalid_argument & error) {
    fail("PITCH_LIMIT", error.what());
    return;
  }
  tilt_progress_deg_ = next_tilt;
  phase("TILT_TO_OBSERVE");
  approach_target_ = *tcp;
  dispatch_refinement(target);
  return;
}

void RefineCupMotion::reset() {
  if (!config_.refine_observe && config_.cup_check == "off") {
    context_.skip_step("find_rim");
    context_.skip_step("correct_center");
  }
  absent_frames_ = planning_retries_ = stable_progress_ = 0;
  tilt_progress_deg_ = 0;
  search_started_ = Clock::now();
  correction_start_joints_.clear();
  last_wrist_stamp_ = 0;
  view_started_.reset();
  gripper_settle_started_.reset();
  refinement_start_.reset();
  tilt_origin_.reset();
  saved_cup_.reset();
  rim_samples_.clear();
  first_rim_check_.reset();
  cup_check_note_.clear();
}

void RefineCupMotion::tick() {
  if (!running()) {
    return;
  }
  if (execute_) {
    executor_.tick();
  }
  if (result_.state == "RUNNING" &&
      (phase_ == "FIND_WRIST_RIM" || phase_ == "TILT_TO_OBSERVE") &&
      elapsed(search_started_) >= config_.refine_search_timeout) {
    const std::string detail = "Wrist rim search exceeded " +
        std::to_string(config_.refine_search_timeout) + " s";
    if (!moving_) {
      fail("RIM_SEARCH_TIMEOUT", detail);
      return;
    }
    const auto state = executor_.result().state;
    if (state == ExecutionState::Running) {
      result_.detail = detail + "; waiting for pitch stop confirmation";
      executor_.cancel("RIM_SEARCH_TIMEOUT", detail);
    } else if (state == ExecutionState::Succeeded) {
      moving_ = false;
      fail("RIM_SEARCH_TIMEOUT", detail);
      return;
    }
    // An in-flight pitch must confirm its stop before this motion returns a result.
  }
  // Between motions, allow a bounded settling interval without assuming a secure grasp.
  if (execute_ && !moving_ && result_.state == "RUNNING") {
    std::string reason;
    if (!context_.ready(reason)) {
      fail("ROBOT_STATE_INVALID", reason);
      return;
    }
    const auto snapshot = context_.snapshot();
    for (const auto & [name, arm] : robot_.arms) {
      const auto joint = snapshot.joints.find(arm.gripper_joint);
      if (joint == snapshot.joints.end()) {
        fail("ROBOT_STATE_INVALID", "Missing gripper feedback: " + arm.gripper_joint);
        return;
      }
      if (!context_.joint_ready_for_motion(arm.gripper_joint, joint->second, reason,
              executor_.result().state == ExecutionState::Succeeded)) {
        if (!gripper_settle_started_) gripper_settle_started_ = Clock::now();
        if (elapsed(*gripper_settle_started_) >= 2.0) {
          fail("ROBOT_NOT_READY", "Gripper did not settle within 2 s; inspect grasp: " + reason);
        } else {
          result_.detail = "Waiting for gripper to settle (up to 2 s; grasp unverified): " + reason;
        }
        return;
      }
    }
    if (gripper_settle_started_) result_.detail.clear();
    gripper_settle_started_.reset();
  }
  if (scene_pending_) {
    const auto outcome = scene_.poll();
    if (outcome.state == ExecutionState::Running) {
      return;
    }
    scene_pending_ = false;
    if (outcome.state != ExecutionState::Succeeded) {
      fail(outcome.code, phase_ + ": " + outcome.detail);
      return;
    }
    if (result_.state == "CANCELLING") {
      result_.state = "CANCELLED";
      result_.code = "CANCELLED";
      return;
    }
    const auto current = context_.pose_of(robot_.arms.at(arm_).tcp);
    if (!current || !refinement_start_ ||
        distance(current->pose.position, refinement_start_->pose.position) > .01) {
      fail("ROBOT_MOVED", "TCP moved while preparing correction");
      return;
    }
    const auto & a = current->pose.orientation;
    const auto & b = refinement_start_->pose.orientation;
    const double dot = std::abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
    if (2 * std::acos(std::min(1., dot)) > .05) {
      fail("ROBOT_MOVED", "TCP orientation changed while preparing correction");
      return;
    }
    phase("CORRECT_TO_CUP_CENTER");
    dispatch_refinement(approach_target_.pose);
    return;
  }
  std::string reason;
  if (execute_ && !context_.ready(reason)) {
    if (moving_) {
      executor_.cancel("ROBOT_STATE_INVALID", reason);
    } else {
      fail("ROBOT_STATE_INVALID", reason);
      return;
    }
  }
  if (moving_) {
    const auto outcome = executor_.result();
    if (outcome.state == ExecutionState::Running || outcome.state == ExecutionState::Cancelling) {
      return;
    }
    moving_ = false;
    if (outcome.state == ExecutionState::Failed &&
        (outcome.code == "PLANNING_TIMEOUT" || outcome.code == "PLANNING_FAILED") &&
        phase_ == "CORRECT_TO_CUP_CENTER" && result_.state != "CANCELLING" &&
        planning_retries_ < 2) {
      const auto snapshot = context_.snapshot();
      for (const auto & [name, position] : correction_start_joints_) {
        const auto joint = snapshot.joints.find(name);
        if (joint == snapshot.joints.end() ||
            std::abs(joint->second.position - position) > robot_.continuous_start_tolerance ||
            !context_.joint_ready_for_motion(name, joint->second, reason)) {
          fail("ROBOT_MOVED", "Cannot replan correction: " + name + "; " + reason);
          return;
        }
      }
      const auto tcp = context_.pose_of(robot_.arms.at(arm_).tcp);
      if (!tcp || !refinement_start_ ||
          distance(tcp->pose.position, refinement_start_->pose.position) > .005) {
        fail("ROBOT_MOVED", "TCP moved before correction replan");
        return;
      }
      ++planning_retries_;
      result_.detail = "Replanning correction " + std::to_string(planning_retries_) +
                       "/2 after planning failure: " + outcome.detail;
      dispatch_refinement(approach_target_.pose);
      return;
    }
    if (outcome.state == ExecutionState::Failed ||
        outcome.state == ExecutionState::StopUnconfirmed) {
      fail(outcome.code, phase_ + ": " + outcome.detail);
      return;
    }
    if (result_.state == "CANCELLING" || outcome.state == ExecutionState::Cancelled) {
      result_.state = "CANCELLED";
      result_.code = "CANCELLED";
      return;
    }
    if (outcome.state != ExecutionState::Succeeded) {
      fail("EXECUTOR_STATE", "Unexpected correction executor state");
      return;
    }
    result_.last_completed_step = phase_;
    if (phase_ == "TILT_TO_OBSERVE") {
      absent_frames_ = stable_progress_ = 0;
      view_started_.reset();
      last_wrist_stamp_ = 0;
      phase("FIND_WRIST_RIM"); // Require images acquired after tilt completion.
      return;
    }
    if (phase_ == "CORRECT_TO_CUP_CENTER") {
      open_gripper();
      return;
    }
    at_observation_pose_ = true;
    result_.state = "SUCCEEDED";
    result_.sequence_completed = true;
    result_.detail = config_.refine_observe ?
        "TCP centered, lowered and gripper opened; object landing is not verified" :
        "Gripper opened at the approach pose without wrist observation; landing is not verified";
    if (!cup_check_note_.empty()) result_.detail = cup_check_note_ + "; landing is not verified";
    phase("RELEASE_COMPLETE");
    return;
  }
  if (phase_ == "CHECK_CUP_RIM") {
    check_cup_rim();
    return;
  }
  if (phase_ != "FIND_WRIST_RIM") {
    return;
  }
  if (!config_.refine_observe) {
    if (config_.cup_check == "off") {
      release_in_place();
    } else {
      begin_cup_check();
    }
    return;
  }
  find_wrist_target();
}

bool RefineCupMotion::open_gripper() {
  Step release;
  release.name = "OPEN_GRIPPER";
  release.type = "gripper";
  release.arm = arm_;
  release.target = {config_.refine_gripper_open};
  release.duration = .6;
  release.timeout = 12;
  release.velocity_scale = config_.gripper_scale;
  release.acceleration_scale = config_.gripper_acceleration;
  phase("OPEN_GRIPPER");
  return execute_step(release);
}

void RefineCupMotion::release_in_place() {
  context_.skip_step("correct_center");
  // The approach already used the saved cup location; open at the current TCP.
  const auto tcp = context_.pose_of(robot_.arms.at(arm_).tcp);
  if (!tcp) {
    fail("TCP_TF_MISSING", "Cannot report release pose");
    return;
  }
  approach_target_ = *tcp;
  if (!execute_) {
    result_.state = "SUCCEEDED";
    result_.sequence_completed = true;
    result_.detail = "Observation disabled; execution opens the gripper at the current pose";
    phase("RELEASE_PREVIEW_READY");
    return;
  }
  open_gripper();
}

bool RefineCupMotion::record_correction_start(const geometry_msgs::msg::PoseStamped & tcp) {
  // Correction replans require every joint to remain at this start.
  refinement_start_ = tcp;
  correction_start_joints_.clear();
  const auto snapshot = context_.snapshot();
  for (const auto & [side, arm] : robot_.arms) {
    auto names = arm.joints;
    names.push_back(arm.gripper_joint);
    for (const auto & name : names) {
      const auto joint = snapshot.joints.find(name);
      if (joint == snapshot.joints.end()) {
        fail("ROBOT_NOT_READY", "Missing joint feedback: " + name);
        return false;
      }
      correction_start_joints_[name] = joint->second.position;
    }
  }
  return true;
}

void RefineCupMotion::begin_cup_check() {
  // The same saved cup that APPROACH_CUP aimed at; its BODY Z is the cup middle.
  std::string reason;
  saved_cup_ = context_.tracked_head_cup(cup_id_, config_.max_age, reason);
  if (!saved_cup_) {
    fail("CUP_NOT_FOUND", reason);
    return;
  }
  rim_samples_.clear();
  first_rim_check_.reset();
  last_wrist_stamp_ = 0;
  phase("CHECK_CUP_RIM"); // Only frames acquired after this point count.
}

void RefineCupMotion::check_cup_rim() {
  const auto & saved = saved_cup_->observation.body_position;
  const auto observation = context_.cup_observation(cup_id_, "wrist_left_check");
  if (observation && observation->received >= phase_started_ &&
      context_.cup_acquired_after(*observation, phase_started_)) {
    const auto & input = observation->observation;
    const int64_t stamp = rclcpp::Time(input.header.stamp).nanoseconds();
    if (stamp != last_wrist_stamp_) {
      last_wrist_stamp_ = stamp;
      rim_samples_.push_back({input.valid, input.body_position.x - saved.x,
          input.body_position.y - saved.y, input.detail.rfind("ABSENT", 0) == 0});
    }
  }
  const int frames = static_cast<int>(rim_samples_.size());
  if (frames < config_.cup_check_frames && elapsed(phase_started_) < config_.cup_check_wait) {
    result_.detail = "Checking cup rim: " + std::to_string(frames) + "/" +
                     std::to_string(config_.cup_check_frames) + " frames";
    return;
  }
  if (frames == 0) {
    fail("WRIST_INPUT_MISSING", "No wrist_left_check frame within " +
        std::to_string(config_.cup_check_wait) + " s; is wrist_cup_check running?");
    return;
  }
  const auto & baseline = config_.cup_check_baseline_xy;
  const auto window = judge_cup_rim(rim_samples_, baseline[0], baseline[1],
      config_.cup_check_release_max, config_.cup_check_correct_max, config_.cup_check_min_found,
      config_.cup_check_min_absent);
  const auto logger = rclcpp::get_logger("demo_manager.cup");
  const std::string mode = "Cup check (" + config_.cup_check + ")";
  const bool acting = window.verdict == RimVerdict::Correct || window.verdict == RimVerdict::Stop;
  if (!first_rim_check_ && acting) {
    // Never act on one window: collect a fresh second window first.
    first_rim_check_ = window;
    const std::string line = mode + " first: " + window.detail + ", rechecking";
    RCLCPP_INFO(logger, "%s", line.c_str());
    rim_samples_.clear();
    phase("CHECK_CUP_RIM"); // Restarts the window; only newer frames count.
    result_.detail = line;
    return;
  }
  auto check = window;
  std::string line = mode + ": " + window.detail;
  if (first_rim_check_) {
    const auto & first = *first_rim_check_;
    check = combine_cup_rim(first, window, config_.cup_check_agree);
    line = check.verdict == RimVerdict::Release ?
        mode + ": first " + first.detail + ", second " + window.detail + ": release" :
        mode + ": " + check.detail + " (first " + first.detail + ", second " + window.detail + ")";
  } else if (window.verdict == RimVerdict::Unclear) {
    check.verdict = RimVerdict::Release; // Occluded rim: release as without the check.
    line += ": release";
  }
  const bool warn = check.verdict == RimVerdict::Release &&
                    (first_rim_check_ || window.verdict == RimVerdict::Unclear);
  if (warn) {
    RCLCPP_WARN(logger, "%s", line.c_str());
  } else {
    RCLCPP_INFO(logger, "%s", line.c_str());
  }
  first_rim_check_.reset();
  result_.detail = line;
  const bool act = config_.cup_check == "on";
  if (act && check.verdict == RimVerdict::Stop) {
    fail("CUP_MOVED", line + "; the left hand keeps the cell; nothing moved");
    return;
  }
  if (act && check.verdict == RimVerdict::Correct) {
    correct_after_check(check, line);
    return;
  }
  cup_check_note_ = (act ? "Gripper opened at the approach pose after the cup check: " :
                           "Gripper opened at the approach pose; cup check logged only: ") + line;
  release_in_place();
  if (result_.state == "SUCCEEDED") {
    result_.detail = line + "; preview: execution opens the gripper at the current pose";
  } else if (result_.state == "RUNNING") {
    result_.detail = line;
  }
}

void RefineCupMotion::correct_after_check(const RimCheck & check, const std::string & line) {
  const auto tcp = context_.pose_of(robot_.arms.at(arm_).tcp);
  if (!tcp) {
    fail("TCP_TF_MISSING", "Cannot read the TCP for the cup check correction");
    return;
  }
  const auto & saved = saved_cup_->observation;
  const double rim_z = saved.body_position.z + config_.cup_height / 2;
  estimated_cup_pose_.header = saved.header;
  estimated_cup_pose_.pose = geometry_msgs::msg::Pose{};
  estimated_cup_pose_.pose.position.x = saved.body_position.x + check.dx;
  estimated_cup_pose_.pose.position.y = saved.body_position.y + check.dy;
  estimated_cup_pose_.pose.position.z = rim_z;
  estimated_cup_pose_.pose.orientation.w = 1;
  // Horizontal only: same TCP height and orientation, shifted by the measured offset.
  approach_target_ = *tcp;
  approach_target_.pose.position.x += check.dx;
  approach_target_.pose.position.y += check.dy;
  if (tcp->pose.position.z < rim_z + .015) {
    fail("RELEASE_CLEARANCE", "Correction must stay at least 15mm above the saved rim");
    return;
  }
  if (distance(approach_target_.pose.position, tcp->pose.position) >
      config_.refine_max_correction) {
    fail("CORRECTION_TOO_FAR", "Cup check target exceeds local correction distance limit");
    return;
  }
  if (!execute_) {
    result_.state = "SUCCEEDED";
    result_.sequence_completed = true;
    result_.detail = line + "; preview: execution corrects horizontally and opens the gripper; "
                            "no preview motion";
    phase("CORRECTION_PREVIEW_READY");
    return;
  }
  if (!record_correction_start(*tcp)) {
    return;
  }
  cup_check_note_ = "Gripper opened after a horizontal cup check correction: " + line;
  // Replace only the demo cup model at the corrected center. Keep collision checking.
  auto body = estimated_cup_pose_.pose;
  body.position.z -= config_.cup_height / 2;
  phase("PREPARE_REFINED_SCENE");
  result_.detail = line;
  scene_pending_ = scene_.apply(make_approach_scene(robot_, config_, body, saved.position_error));
  if (!scene_pending_) {
    fail("SCENE_UNAVAILABLE", "Cannot prepare corrected cup geometry");
  }
}

void RefineCupMotion::find_wrist_target() {
  const auto observation = context_.cup_observation(cup_id_, "wrist_left");
  if (!observation || elapsed(observation->received) > .8 ||
      observation->received < phase_started_ ||
      !context_.cup_acquired_after(*observation, phase_started_)) {
    view_started_.reset();
    absent_frames_ = stable_progress_ = 0;
    result_.detail =
        "Waiting for fresh wrist observation after request/tilt; no blind tilt on missing input";
    if (elapsed(phase_started_) > config_.refine_wait) {
      fail("WRIST_INPUT_MISSING", result_.detail);
    }
    return;
  }
  const auto & input = observation->observation;
  const int64_t stamp = rclcpp::Time(input.header.stamp).nanoseconds();
  if (stamp == last_wrist_stamp_) {
    if (elapsed(view_started_.value_or(phase_started_)) > config_.refine_wait) {
      fail("WRIST_NOT_READY", result_.detail);
    }
    return;
  }
  last_wrist_stamp_ = stamp;
  // Match the known-radius fit's 75-degree minimum: confidence is arc / 360.
  const bool geometry_ready = input.valid && input.observation_type == 2 &&
                              input.header.frame_id == robot_.planning_frame &&
                              input.position_error <= .015 && input.confidence >= 75.0 / 360.0 &&
                              std::abs(input.inner_radius - config_.inner_radius) <= .003;
  const bool confirmed = geometry_ready && observation->stable_frames >= 3;
  if (!confirmed) {
    result_.detail =
        input.valid ? "Waiting for stable, dimension-matched wrist RIM observation" : input.detail;
    int progress = 0;
    if (input.detail.rfind("RIM_UNSTABLE: 1/3", 0) == 0) progress = 1;
    if (input.detail.rfind("RIM_UNSTABLE: 2/3", 0) == 0) progress = 2;
    if (geometry_ready) progress = 2 + observation->stable_frames;
    if (progress > stable_progress_) {
      stable_progress_ = progress;
      view_started_ = Clock::now();
      absent_frames_ = 0;
      return; // New stability progress gets a full observation interval at this angle.
    }
    const bool usable_image = input.valid || input.detail.rfind("NO_CANDIDATE:", 0) == 0 ||
                              input.detail.rfind("RIM_UNCERTAIN:", 0) == 0 ||
                              input.detail.rfind("RIM_UNSTABLE:", 0) == 0;
    if (usable_image) {
      if (!view_started_) {
        view_started_ = Clock::now();
      }
      ++absent_frames_;
      if (absent_frames_ >= 3 && elapsed(*view_started_) >= config_.refine_view_wait) {
        tilt_to_observe();
        return;
      }
    } else {
      view_started_.reset();
      absent_frames_ = stable_progress_ = 0;
    }
    if (elapsed(view_started_.value_or(phase_started_)) > config_.refine_wait) {
      fail("RIM_NOT_CONFIRMED", result_.detail);
    }
    return;
  }
  view_started_.reset();
  absent_frames_ = 0;
  const auto tcp = context_.pose_of(robot_.arms.at(arm_).tcp);
  if (!tcp) {
    fail("TCP_TF_MISSING", "Cannot preserve measured TCP orientation");
    return;
  }
  if (!record_correction_start(*tcp)) {
    return;
  }
  estimated_cup_pose_.header = input.header;
  estimated_cup_pose_.pose.position = input.body_position;
  estimated_cup_pose_.pose.orientation.w = 1;
  approach_target_ = *tcp;
  approach_target_.pose.position.x = input.body_position.x;
  approach_target_.pose.position.y = input.body_position.y;
  approach_target_.pose.position.z =
      std::max(tcp->pose.position.z, input.body_position.z + config_.refine_clearance) -
      config_.refine_lower_distance;
  if (std::min(tcp->pose.position.z, approach_target_.pose.position.z) <
      input.body_position.z + .015) {
    fail("RELEASE_CLEARANCE", "Correction must stay at least 15mm above measured rim");
    return;
  }
  if (distance(approach_target_.pose.position, tcp->pose.position) >
      config_.refine_max_correction) {
    fail("CORRECTION_TOO_FAR", "Rim target exceeds local correction distance limit");
    return;
  }
  if (!execute_) {
    result_.state = "SUCCEEDED";
    result_.sequence_completed = true;
    result_.detail = "RIM correction preview; execution will move directly to lowered center and "
                     "open gripper; no preview motion";
    phase("CORRECTION_PREVIEW_READY");
    return;
  }
  // Replace only the demo cup model using measured rim height. Keep collision checking.
  auto body = estimated_cup_pose_.pose;
  body.position.z -= config_.cup_height / 2;
  phase("PREPARE_REFINED_SCENE");
  scene_pending_ = scene_.apply(make_approach_scene(robot_, config_, body, input.position_error));
  if (!scene_pending_) {
    fail("SCENE_UNAVAILABLE", "Cannot prepare refined cup geometry");
  }
}
} // namespace demo_1f

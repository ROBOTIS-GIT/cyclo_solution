#include "demo_1f/motions/place/approach_cup_motion.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace demo_1f {
namespace {
rclcpp::Logger logger() {
  return rclcpp::get_logger("handover_demo");
}
} // namespace

Step ApproachCupMotion::approach_step(const geometry_msgs::msg::Pose & pose) const {
  Step step;
  step.name = phase_;
  step.type = "pose";
  step.position_only = true;
  step.tcp_roll_limit = config_.tcp_roll_limit_deg * M_PI / 180;
  step.tcp_pitch_limit = config_.tcp_pitch_limit_deg * M_PI / 180;
  step.tcp_pitch_min = config_.tcp_pitch_min_deg * M_PI / 180;
  step.tcp_pitch_downward_only = config_.tcp_pitch_downward_only;
  step.tcp_yaw_inward_only = config_.tcp_yaw_inward_only;
  step.tcp_yaw_limit = config_.tcp_yaw_limit_deg * M_PI / 180;
  step.arm = arm_;
  step.frame = robot_.planning_frame;
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  step.target = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
  step.timeout = 45;
  step.velocity_scale = config_.travel_scale;
  step.acceleration_scale = config_.travel_acceleration;
  return step;
}

bool ApproachCupMotion::fixed_mode() const {
  return config_.fixed_pose && config_.independent_return;
}

Step ApproachCupMotion::fixed_step(const geometry_msgs::msg::Pose & pose) const {
  Step step;
  step.name = phase_;
  step.type = "pose"; // Full pose without tcp_* goal constraints: Pilz PTP.
  step.arm = arm_;
  step.frame = robot_.planning_frame;
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  step.target = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
  step.timeout = 45;
  step.velocity_scale = config_.travel_scale;
  step.acceleration_scale = config_.travel_acceleration;
  return step;
}

bool ApproachCupMotion::arm_unmoved() const {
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

bool ApproachCupMotion::dispatch(const geometry_msgs::msg::Pose & pose) {
  return execute_step(approach_step(pose));
}

std::vector<Step> ApproachCupMotion::other_arm_steps() const {
  const auto & name = config_.other_arm_return_sequence;
  if (name.empty()) return {};
  const auto sequence = robot_.motion_sequences.find(name);
  if (sequence == robot_.motion_sequences.end() || !sequence->second.validation_error.empty()) {
    RCLCPP_WARN(logger(), "paired approach off: sequence %s %s", name.c_str(),
        sequence == robot_.motion_sequences.end() ? "is not loaded"
                                                  : sequence->second.validation_error.c_str());
    return {};
  }
  std::vector<Step> steps;
  for (const auto & step : sequence->second.steps) {
    if (step.type == "joint" && step.arm != arm_) steps.push_back(step);
  }
  if (steps.empty()) return {};
  // Already at the sequence's last target (its own tolerance): nothing to pair.
  const auto & last = steps.back();
  const auto snapshot = context_.snapshot();
  const auto & joints = robot_.arms.at(last.arm).joints;
  bool home = true;
  for (size_t i = 0; i < joints.size() && i < last.target.size(); ++i) {
    const auto it = snapshot.joints.find(joints[i]);
    home = home && it != snapshot.joints.end() &&
           std::abs(it->second.position - last.target[i]) <= last.tolerance;
  }
  if (home) {
    RCLCPP_INFO(logger(), "paired approach skipped: %s arm already at %s/%s", last.arm.c_str(),
        name.c_str(), last.name.c_str());
    return {};
  }
  return steps;
}

bool ApproachCupMotion::next_sequential() {
  if (other_next_ < other_steps_.size()) {
    return execute_step(other_steps_[other_next_++]);
  }
  sequential_ = false;
  return dispatch(approach_target_.pose);
}

bool ApproachCupMotion::record_start_joints() {
  start_joints_.clear();
  const auto snapshot = context_.snapshot();
  for (const auto & name : robot_.arms.at(arm_).joints) {
    const auto joint = snapshot.joints.find(name);
    if (joint == snapshot.joints.end()) {
      fail("ROBOT_NOT_READY", "Missing joint feedback: " + name);
      return false;
    }
    start_joints_[name] = joint->second.position;
  }
  return true;
}

bool ApproachCupMotion::cup_view_enabled() const {
  // A cup recovery approach already measured a new cup at the initial pose: no view.
  return config_.cup_view == "on" && execute_ && fixed_mode() && !cup_after_;
}

bool ApproachCupMotion::begin_cup_view() {
  phase("MOVE_TO_CUP_VIEW");
  other_steps_.clear();
  other_next_ = 0;
  if (!record_start_joints()) return false;
  fixed_ = true;
  method_ = "fixed PTP";
  const auto pose = cup_view_pose(estimated_cup_pose_.pose, config_, arm_);
  RCLCPP_INFO(logger(), "Cup view: PTP to TCP (%.3f, %.3f, %.3f), hand %.0f deg down",
      pose.position.x, pose.position.y, pose.position.z, config_.cup_view_pitch_deg);
  auto step = fixed_step(pose);
  step.velocity_scale = config_.view_travel.velocity; // Gentler than travel: the hand tips 70 deg.
  step.acceleration_scale = config_.view_travel.acceleration;
  return execute_step(step);
}

void ApproachCupMotion::count_view_frame() {
  const auto frame = context_.cup_observation(cup_id_, kCupSource);
  if (!frame || !context_.cup_acquired_after(*frame, phase_started_)) return;
  const int64_t stamp = rclcpp::Time(frame->observation.header.stamp).nanoseconds();
  if (stamp == view_last_stamp_) return;
  view_last_stamp_ = stamp;
  const auto & detail = frame->observation.detail;
  const auto word = frame->observation.valid ? std::string("VALID") : detail.substr(0, detail.find(':'));
  ++view_frames_[word.empty() ? "?" : word];
}

std::string ApproachCupMotion::view_frame_summary() const {
  std::string text;
  for (const auto & [word, count] : view_frames_) {
    text += (text.empty() ? "" : ", ") + word + " " + std::to_string(count);
  }
  return text.empty() ? "none" : text;
}

void ApproachCupMotion::view_failed(const std::string & why) {
  context_.request_wrist_view(false);
  view_note_ = why;
  RCLCPP_WARN(logger(), "Cup view: %s; the cup is measured again from the initial pose", why.c_str());
  fail("CUP_VIEW_FAILED", "Cup view: " + why + "; the left hand keeps the cell at the view pose");
}

void ApproachCupMotion::poll_cup_view() {
  count_view_frame();
  geometry_msgs::msg::PoseStamped seen;
  double error = 0;
  std::string reason;
  // One wrist_cup_init VALID_VIEW frame taken after the view pose was reached. It already
  // averages 3 stable fits; a second 3-sample track here needed 5 good frames in a row
  // (2026-12-09: 2 of 4 views found nothing within 3 s).
  if (observer_.poll_frame(cup_id_, seen, reason, phase_started_, &error)) {
    use_cup_view(seen, error);
    return;
  }
  if (elapsed(phase_started_) < config_.cup_view_wait) {
    result_.detail = "Measuring the cup from the view pose: " + reason;
    return;
  }
  // Never release over a cup we could not see: measure again from the initial pose.
  char text[64];
  std::snprintf(text, sizeof(text), "no new cup within %.1f s", config_.cup_view_wait);
  view_failed(std::string(text) + " (wrist_cup_init frames: " + view_frame_summary() +
              "; last: " + reason + ")");
}

void ApproachCupMotion::use_cup_view(
    const geometry_msgs::msg::PoseStamped & measured, double error) {
  const auto & saved = estimated_cup_pose_.pose.position;
  // xy only: the cup slides on the table; its rim height stays the initial-pose measurement.
  auto seen = measured;
  seen.pose.position.z = saved.z;
  const double dx = seen.pose.position.x - saved.x;
  const double dy = seen.pose.position.y - saved.y;
  const double shift = std::hypot(dx, dy);
  char text[160];
  std::snprintf(text, sizeof(text),
      "cup at (%.3f, %.3f), %+.0f, %+.0f mm (%.0f mm) from the saved cup; rim z kept "
      "(view %+.0f mm)", seen.pose.position.x, seen.pose.position.y, dx * 1000, dy * 1000,
      shift * 1000, (measured.pose.position.z - saved.z) * 1000);
  view_note_ = text;
  if (shift > config_.cup_view_max_shift) {
    view_failed(view_note_ + "; beyond cup_view_max_shift");
    return;
  }
  std::string reason;
  auto target = approach_tcp_target(seen.pose, config_, arm_, error, reason);
  if (!target) {
    view_failed(view_note_ + "; release target invalid (" + reason + ")");
    return;
  }
  RCLCPP_INFO(logger(), "Cup view: %s", view_note_.c_str());
  range_target_ = *target; // OMPL fallback goal, position only
  target->orientation = approach_fixed_orientation(config_, arm_);
  approach_target_.header = seen.header;
  approach_target_.pose = *target;
  estimated_cup_pose_ = seen;
  view_ = CupView::Line;
  if (shift <= .005) {
    begin_view_line(); // The collision cup is still in place (its margin is 1 cm).
    return;
  }
  // Move the collision cup first; the scene callback continues with begin_approach (LIN).
  phase("PREPARE_SCENE");
  result_.detail = "Cup view: " + view_note_; // after phase(), which clears the detail
  scene_pending_ = scene_.apply(make_approach_scene(robot_, config_, seen.pose, error));
  if (!scene_pending_) {
    fail("SCENE_UNAVAILABLE", "Cannot move the cup collision geometry to the viewed cup");
  }
}

bool ApproachCupMotion::begin_view_line() {
  context_.request_wrist_view(false);
  phase("MOVE_TO_OBSERVE");
  result_.detail = "Cup view: " + view_note_; // after phase(), which clears the detail
  view_ = CupView::Line;
  if (!record_start_joints()) return false;
  method_ = "LIN from the cup view";
  Step step;
  step.name = phase_;
  step.type = "linear";
  step.arm = arm_;
  step.frame = robot_.planning_frame;
  const auto & p = approach_target_.pose.position;
  const auto & q = approach_target_.pose.orientation;
  step.target = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
  step.timeout = 30;
  step.velocity_scale = config_.view_line.velocity;
  step.acceleration_scale = config_.view_line.acceleration;
  return execute_step(step);
}

bool ApproachCupMotion::begin_approach() {
  if (view_ == CupView::Move) return begin_cup_view();
  if (view_ == CupView::Line) return begin_view_line(); // after the viewed cup's scene update
  // The saved head cup target and obstacle were captured together in FIND_CUP.
  // Later head-camera noise or occlusion must not change this approach.
  phase("MOVE_TO_OBSERVE");
  // Independent return: TaskManager already started the other arm; this moves one arm only.
  other_steps_ = config_.independent_return ? std::vector<Step>{} : other_arm_steps();
  other_next_ = 0;
  if (fixed_mode()) {
    if (!record_start_joints()) return false;
    fixed_ = true;
    method_ = "fixed PTP";
    return execute_step(fixed_step(approach_target_.pose));
  }
  method_ = "OMPL";
  if (other_steps_.empty()) {
    return dispatch(approach_target_.pose);
  }
  std::string reason;
  if (!context_.ready(reason)) {
    fail("ROBOT_NOT_READY", reason);
    return false;
  }
  if (executor_.start_paired(approach_step(approach_target_.pose),
          other_steps_)) {
    paired_ = moving_ = true;
    return true;
  }
  const auto outcome = executor_.result();
  RCLCPP_INFO(logger(), "paired approach failed before motion (%s: %s); falling back to sequential",
      outcome.code.c_str(), outcome.detail.c_str());
  sequential_ = true;
  return next_sequential();
}

void ApproachCupMotion::tick() {
  if (!running()) {
    return;
  }
  if (execute_) {
    executor_.tick();
  }
  if (scene_pending_) {
    const auto outcome = scene_.poll();
    if (outcome.state == ExecutionState::Running) {
      return;
    }
    scene_pending_ = false;
    if (outcome.state != ExecutionState::Succeeded) {
      fail(outcome.code, outcome.detail);
      return;
    }
    if (result_.state == "CANCELLING") {
      result_.state = "CANCELLED";
      result_.code = "CANCELLED";
      return;
    }
    begin_approach();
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
    if (paired_ && outcome.state == ExecutionState::Failed &&
        outcome.code == "PAIRED_BEFORE_MOTION" && result_.state != "CANCELLING") {
      paired_ = false;
      RCLCPP_INFO(logger(), "paired approach failed before motion (%s); falling back to sequential",
          outcome.detail.c_str());
      sequential_ = true;
      next_sequential();
      return;
    }
    if (view_ != CupView::Skip && outcome.state == ExecutionState::Failed &&
        outcome.code != "STOP_UNCONFIRMED" && result_.state != "CANCELLING" && arm_unmoved()) {
      // Nothing moved: the view PTP falls back to the plain approach; the view LIN to a fixed
      // PTP (then OMPL) to the same release target.
      const bool line = view_ == CupView::Line;
      RCLCPP_WARN(logger(), "%s: cup view %s failed before motion (%s: %s); %s", phase_.c_str(),
          line ? "LIN" : "PTP", outcome.code.c_str(), outcome.detail.c_str(),
          line ? "fixed PTP to the release pose instead" : "approaching the saved cup without the view");
      if (!line) view_note_ = "view PTP failed before motion, skipped";
      view_ = CupView::Skip;
      fixed_ = false;
      begin_approach();
      return;
    }
    if (fixed_ && outcome.state == ExecutionState::Failed && outcome.code != "STOP_UNCONFIRMED" &&
        result_.state != "CANCELLING" && arm_unmoved()) {
      fixed_ = false;
      if (cup_after_) {
        // Cup recovery: the held cell is not in the scene; an OMPL detour pushed the cup (12-08).
        RCLCPP_WARN(logger(), "MOVE_TO_OBSERVE: recovery fixed PTP failed before motion (%s: %s); "
            "no OMPL fallback", outcome.code.c_str(), outcome.detail.c_str());
        fail("RECOVERY_APPROACH_FAILED", "Cup recovery approach: fixed PTP from left_home_via "
            "failed before motion (" + outcome.code + ": " + outcome.detail + "); no OMPL "
            "fallback; nothing moved; the left hand still holds the cell at left_home_via");
        return;
      }
      // Fixed PTP blocked before motion: one OMPL attempt inside the configured ranges.
      method_ = "OMPL fallback";
      fixed_failure_ = "; fixed PTP failed first: " + outcome.code + ": " + outcome.detail;
      RCLCPP_INFO(logger(), "MOVE_TO_OBSERVE: fixed PTP failed before motion (%s: %s); "
          "falling back to OMPL", outcome.code.c_str(), outcome.detail.c_str());
      approach_target_.pose = range_target_;
      dispatch(range_target_);
      return;
    }
    fixed_ = false;
    if (outcome.state == ExecutionState::StopUnconfirmed ||
        outcome.state == ExecutionState::Failed) {
      fail(outcome.code, outcome.detail + fixed_failure_);
      return;
    }
    if (result_.state == "CANCELLING" || outcome.state == ExecutionState::Cancelled) {
      result_.state = "CANCELLED";
      result_.code = "CANCELLED";
      return;
    }
    if (outcome.state != ExecutionState::Succeeded) {
      fail("EXECUTOR_STATE", "Unexpected executor state");
      return;
    }
    if (phase_ == "MOVE_TO_CUP_VIEW") {
      result_.last_completed_step = phase_;
      view_ = CupView::Wait;
      view_frames_.clear();
      view_last_stamp_ = 0;
      phase("VIEW_CUP"); // Only images taken after this point count.
      context_.request_wrist_view(true);
      return;
    }
    if (sequential_) { // another other-arm step, or the approach alone
      next_sequential();
      return;
    }
    paired_ = false;
    RCLCPP_INFO(logger(), "MOVE_TO_OBSERVE reached by %s", method_.c_str());
    result_.last_completed_step = phase_;
    at_observation_pose_ = true;
    result_.state = "SUCCEEDED";
    result_.sequence_completed = true;
    result_.detail = "Cup BODY approach reached; no gripper command; collision checks cover "
                     "registered scene; held-object geometry not modeled";
    if (!view_note_.empty()) result_.detail += "; cup view: " + view_note_;
    phase("OBSERVATION_READY");
    return;
  }
  if (phase_ == "VIEW_CUP") {
    poll_cup_view();
    return;
  }
  if (phase_ != "FIND_CUP") {
    return;
  }
  double head_error = 0;
  if (!observer_.poll(cup_id_, estimated_cup_pose_, head_error, reason, cup_after_)) {
    result_.detail = reason;
    if (elapsed(phase_started_) > config_.observation_timeout) {
      fail("CUP_NOT_FOUND", reason);
    }
    return;
  }
  const auto & body = estimated_cup_pose_.pose;
  approach_target_.header = estimated_cup_pose_.header;
  auto target = approach_tcp_target(body, config_, arm_, head_error, reason);
  if (!target) {
    fail("APPROACH_TARGET_INVALID", reason);
    return;
  }
  range_target_ = *target;
  approach_target_.pose = *target;
  if (fixed_mode()) approach_target_.pose.orientation = approach_fixed_orientation(config_, arm_);
  view_ = cup_view_enabled() ? CupView::Move : CupView::Skip;
  if (!execute_) {
    result_.state = "SUCCEEDED";
    result_.sequence_completed = true;
    result_.detail = "Geometry preview only; IK/path not verified; BODY Z assumed at cup middle; "
                     "target Z = BODY Z + cup height + offset_z; held-object geometry not modeled";
    result_.last_completed_step = "PREVIEW_TARGET";
    phase("PREVIEW_READY");
    return;
  }
  phase("PREPARE_SCENE");
  scene_pending_ = scene_.apply(make_approach_scene(robot_, config_, body, head_error));
  if (!scene_pending_) {
    fail("SCENE_UNAVAILABLE", "Cannot prepare cup collision geometry");
  }
}
} // namespace demo_1f

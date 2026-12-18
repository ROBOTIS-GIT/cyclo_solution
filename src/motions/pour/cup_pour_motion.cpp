#include "demo_1f/motions/pour/cup_pour_motion.hpp"
#include "demo_1f/runtime/config.hpp"
#include "demo_1f/runtime/execution/trajectory_smoother.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <utility>

namespace demo_1f {
CupPourMotion::CupPourMotion(const Config & robot,
    const ApproachConfig & config,
    const PourConfig & pour,
    RobotContext & context,
    ExecutorPort & executor,
    ApproachScenePort & scene,
    rclcpp::Node * fixed_node)
    : CupMotion(robot, config, context, executor, scene), pour_(pour),
      sequence_(robot, context, executor), fixed_node_(fixed_node) {
  if (!fixed_node_) return;
  const bool enabled = fixed_node_->declare_parameter<bool>("pour_fixed.enabled", false);
  fixed_node_->declare_parameter<double>("pour_fixed.speed_scale", 1.0);
  fixed_node_->declare_parameter<double>("pour_fixed.basket_tolerance", .03);
  std::vector<rclcpp::Parameter> parameters;
  for (const auto & [name, value] :
      fixed_node_->get_node_parameters_interface()->get_parameter_overrides()) {
    if (name == "pour_fixed.load_error") {
      const rclcpp::Parameter error(name, value);
      fixed_load_error_ = error.get_type() == rclcpp::PARAMETER_STRING
          ? error.as_string() : "Invalid pour_fixed.load_error override";
    } else if (name.rfind("pour_fixed.", 0) == 0) {
      parameters.emplace_back(name, value);
    }
  }
  if (fixed_load_error_.empty()) fixed_ = PourFixedTrajectory::from_parameters(parameters, fixed_load_error_);
  if (enabled && !fixed_) {
    RCLCPP_WARN(fixed_node_->get_logger(), "fixed trajectory not used (%s)", fixed_load_error_.c_str());
    fixed_load_warned_ = true;
  }
}

void CupPourMotion::reset() {
  stage_ = Stage::Idle;
  tilt_ = 0;
  guard_joints_.clear();
  retries_.clear();
  started_.reset();
  total_seconds_.reset();
}

namespace {
Step lin(const std::string & name, const std::string & arm, const std::string & frame,
    const geometry_msgs::msg::Pose & pose, double speed, double acceleration,
    const std::string & type = "linear") {
  Step s;
  s.name = name;
  s.type = type;
  s.arm = arm;
  s.frame = frame;
  s.velocity_scale = speed;
  s.acceleration_scale = acceleration;
  s.timeout = 60;
  const auto & p = pose.position;
  const auto & q = pose.orientation;
  s.target = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
  return s;
}

const Step * hold_insert(const Config & robot) {
  const auto it = robot.motion_sequences.find("cup_left_to_right_grasp");
  if (it == robot.motion_sequences.end()) return nullptr;
  for (const auto & step : it->second.steps) {
    if (step.type == "linear" && step.target.size() == 7) return &step;
  }
  return nullptr;
}

std::string other_arm(const std::string & arm) {
  return arm == "right" ? "left" : "right";
}

std::vector<double> & other_target(Step & step, const std::string & arm) {
  return arm == "right" ? step.left_target : step.right_target;
}

// One joint line home for both arms; the other arm's target is where it stands.
Step return_line(const std::string & arm, const Step & back, const std::vector<double> & other) {
  Step s;
  s.name = "pour_return_line";
  s.type = "dual_joint";
  s.arm = arm;
  s.joint_line = true;
  s.joint_line_replan = false;
  (arm == "right" ? s.right_target : s.left_target) = back.target;
  other_target(s, arm) = other;
  s.velocity_scale = back.velocity_scale;
  s.acceleration_scale = back.acceleration_scale;
  s.tolerance = back.tolerance;
  s.planning_tolerance = back.planning_tolerance;
  s.timeout = 60;
  return s;
}

MotionSequence part(const std::string & arm, std::vector<Step> steps) {
  MotionSequence sequence;
  sequence.direction = "cup_pour_" + arm;
  sequence.giver = sequence.receiver = arm;
  sequence.steps = std::move(steps);
  return sequence;
}
} // namespace

std::vector<Step> pour_sweep_steps(const PourSweepPlan & plan, size_t angle_index,
    const PourConfig & config, const std::string & arm, const std::string & frame) {
  auto mid = lin("pour_sweep_mid", arm, frame, plan.sweep_mids.at(angle_index),
      config.sweep_speed, config.sweep_acceleration);
  auto end = lin("pour_sweep", arm, frame, plan.ends.at(angle_index),
      config.sweep_speed, config.sweep_acceleration);
  constexpr double lip_tolerance = .005;
  mid.point_path = CartesianPointPath{plan.lip_in_tcp, plan.start_lip, plan.mid_lip, lip_tolerance};
  end.point_path = CartesianPointPath{plan.lip_in_tcp, plan.mid_lip, plan.end_lip, lip_tolerance};
  return {mid, end};
}

std::optional<CupPourMotion::Parts> CupPourMotion::build(
    const std::string & arm, std::string & reason) const {
  const auto basket = context_.basket();
  if (!basket) {
    reason = "No basket measured yet; the right arm must visit the initial pose (wrist_basket_init)";
    return std::nullopt;
  }
  if (basket->header.frame_id != robot_.planning_frame) {
    reason = "Basket pose is not in " + robot_.planning_frame;
    return std::nullopt;
  }
  const auto tcp = context_.pose_of(robot_.arms.at(arm).tcp);
  if (!tcp) {
    reason = "Cannot read the " + arm + " TCP";
    return std::nullopt;
  }
  // The pour assumes the cup sits as the left-to-right handover leaves it.
  if (const auto * insert = hold_insert(robot_)) {
    const auto & p = tcp->pose.position;
    const double off = std::hypot(std::hypot(p.x - insert->target[0], p.y - insert->target[1]),
        p.z - insert->target[2]);
    if (off > pour_.hold_tolerance) {
      reason = "Right TCP is " + std::to_string(off) + " m from the transfer hold pose";
      return std::nullopt;
    }
  }
  std::vector<double> start_joints, other_joints;
  if (!read_joints(arm, start_joints, reason)) return std::nullopt;
  if (pour_.sweep_continuous_return &&
      !read_joints(other_arm(arm), other_joints, reason)) {
    return std::nullopt;
  }
  Step back;
  back.name = "pour_return";
  back.type = "joint";
  back.arm = arm;
  back.target = start_joints;
  back.velocity_scale = pour_.return_scale.velocity;
  back.acceleration_scale = pour_.return_scale.acceleration;
  back.tolerance = M_PI / 180;
  back.planning_tolerance = .0005;
  back.timeout = 60;
  Parts parts;
  parts.basket = *basket;
  if (!build_sweep(arm, tcp->pose, back, other_joints, parts, reason)) return std::nullopt;
  return parts;
}

bool CupPourMotion::read_joints(
    const std::string & side, std::vector<double> & joints, std::string & reason) const {
  joints.clear();
  const auto arm = robot_.arms.find(side);
  if (arm == robot_.arms.end()) {
    reason = "Unknown arm: " + side;
    return false;
  }
  const auto snapshot = context_.snapshot();
  for (const auto & name : arm->second.joints) {
    const auto joint = snapshot.joints.find(name);
    if (joint == snapshot.joints.end()) {
      reason = "Missing joint feedback: " + name;
      return false;
    }
    joints.push_back(joint->second.position);
  }
  return true;
}

bool CupPourMotion::build_sweep(const std::string & arm, const geometry_msgs::msg::Pose & tcp,
    const Step & back, const std::vector<double> & other_joints, Parts & parts,
    std::string & reason) const {
  const auto plan = plan_pour_sweep(tcp, parts.basket.pose, config_.cup_height, pour_, reason);
  if (!plan) return false;
  const auto & frame = robot_.planning_frame;
  // The upright cup stays above the walls; pour_tilt lowers the lip while it tilts.
  parts.before = part(arm, {lin("pour_above", arm, frame, plan->above,
      pour_.ptp_speed, pour_.ptp_acceleration, "pose")});
  const double turn = pour_.sweep_tilt_speed, turn_acc = pour_.sweep_tilt_acceleration;
  // Turns are PTP (IK at the goal, a joint line): fast LIN turns broke Pilz joint limits.
  const auto turning = [&](const std::string & name, const geometry_msgs::msg::Pose & pose) {
    return lin(name, arm, frame, pose, turn, turn_acc, "pose");
  };
  // Fast: tilt up high below the spill angle, lower the lip straight onto the start target.
  // A joint line straight down to the start dragged the cup through the basket floor.
  auto high_tilt = turning("pour_tilt", plan->high);
  high_tilt.endpoints_only = true;
  const auto lower = lin("pour_lower", arm, frame, plan->tilted, pour_.sweep_speed,
      pour_.sweep_acceleration);
  // Fallback: one LIN from the upright cup down to the start (slow).
  const auto lin_tilt = lin("pour_tilt", arm, frame, plan->tilted, turn, turn_acc);
  Step hold;
  hold.name = "pour_hold";
  hold.type = "wait";
  hold.arm = arm;
  hold.duration = pour_.sweep_hold;
  hold.timeout = pour_.sweep_hold + 5;
  parts.hold = hold;
  parts.back = back;
  for (size_t i = 0; i < plan->end_angles.size(); ++i) {
    const auto sweep = pour_sweep_steps(*plan, i, pour_, arm, frame);
    // Finish with a straight TCP rise while bringing the cup upright.
    const auto lift = lin("pour_lift", arm, frame, plan->lifts[i], pour_.tilt_speed,
        pour_.tilt_acceleration);
    const auto ptp_lift = turning("pour_lift_mid", plan->lift_mids[i]);
    auto after = part(arm, {hold, ptp_lift, lift, back});
    MotionSequence lifts;
    if (pour_.sweep_continuous_return) {
      // Tilted rise up and inward, blended into one joint line home (executor mixed path).
      auto rise = lin("pour_rise", arm, frame, plan->rises.at(i), pour_.tilt_speed,
          pour_.tilt_acceleration, "pose");
      rise.endpoints_only = true;
      rise.exit_along_line = true;
      rise.tcp_line_tolerance = pour_.sweep_rise_line_tolerance;
      rise.blend_with_next = true;
      after = part(arm, {hold, rise, return_line(arm, back, other_joints)});
      lifts = part(arm, {ptp_lift, lift, back});
    }
    const auto safe_after = part(arm,
        {lin("pour_lift_mid", arm, frame, plan->lift_mids[i], pour_.tilt_speed,
             pour_.tilt_acceleration),
            lift, back});
    std::vector<std::pair<std::vector<Step>, std::string>> chains = {
        {{high_tilt, lower}, "joint-line tilt"}, {{lin_tilt}, "LIN tilt"}};
    for (auto & [chain, kind] : chains) {
      chain.insert(chain.end(), sweep.begin(), sweep.end());
      parts.angles.push_back(plan->end_angles[i]);
      parts.chains.push_back(std::move(chain));
      parts.kinds.push_back(kind);
      parts.afters.push_back(after);
      if (!lifts.steps.empty()) parts.lifts.push_back(lifts);
      parts.safe_afters.push_back(safe_after);
    }
  }
  reason = validate_motion_sequence(parts.before, robot_);
  if (!reason.empty()) return false;
  for (size_t i = 0; i < parts.chains.size(); ++i) {
    for (const auto & sequence : {part(arm, parts.chains[i]), parts.afters[i],
             parts.safe_afters[i]}) {
      reason = validate_motion_sequence(sequence, robot_);
      if (!reason.empty()) return false;
    }
    if (!parts.lifts.empty()) {
      reason = validate_motion_sequence(parts.lifts[i], robot_);
      if (!reason.empty()) return false;
    }
  }
  std::ostringstream targets;
  targets << std::fixed << std::setprecision(3) << "sweep lip " << plan->start_lip.x << ' '
          << plan->start_lip.y << ' ' << plan->start_lip.z << " (clamped=" << plan->start_clamped
          << ") -> " << plan->end_lip.x << ' ' << plan->end_lip.y << ' ' << plan->end_lip.z
          << " (clamped=" << plan->end_clamped << "), " << pour_.sweep_start_angle_deg << " -> "
          << pour_.angle_deg << " deg, raise " << plan->raise;
  parts.targets = targets.str();
  return true;
}

bool CupPourMotion::is_ready_to_start(const std::string & arm,
    const std::string & cup_id,
    std::string & reason,
    bool execute) const {
  if (!CupMotion::is_ready_to_start(arm, cup_id, reason, execute)) {
    return false;
  }
  const auto parts = build(arm, reason);
  return parts && (!execute || sequence_.is_ready_to_start(parts->before, reason));
}

bool CupPourMotion::start(const std::string & arm,
    const std::string & cup_id,
    std::string & reason,
    bool execute) {
  const auto started = accepted_at_.value_or(Clock::now());
  const bool accepted = accepted_at_.has_value();
  accepted_at_.reset();
  const auto rejected = [&]() {
    if (accepted) {
      started_ = started;
      total_seconds_ = elapsed(started);
      RCLCPP_INFO(rclcpp::get_logger("handover_demo"),
          "cup pour: total %.3f s, result=FAILED, code=NOT_READY, detail=%s",
          *total_seconds_, reason.c_str());
    }
    return false;
  };
  if (!is_ready_to_start(arm, cup_id, reason, execute)) {
    return rejected();
  }
  auto parts = build(arm, reason); // Frozen at start: the basket may update while pouring.
  if (!parts || !CupMotion::start(arm, cup_id, reason, execute)) {
    return rejected();
  }
  parts_ = *parts;
  started_ = started;
  const auto & b = parts_.basket;
  const auto & q = b.pose.orientation;
  const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  RCLCPP_INFO(rclcpp::get_logger("handover_demo"),
      "cup pour: basket %.3f %.3f %.3f yaw %.1f deg, age %.1f s, execute=%s",
      b.pose.position.x, b.pose.position.y, b.pose.position.z, yaw * 180 / M_PI,
      (context_.now() - rclcpp::Time(b.header.stamp)).seconds(),
      execute ? "true" : "false");
  if (!parts_.targets.empty()) {
    RCLCPP_INFO(rclcpp::get_logger("handover_demo"), "cup pour: %s", parts_.targets.c_str());
  }
  return true;
}

void CupPourMotion::finish_timing() {
  if (!started_ || running() || total_seconds_) return;
  total_seconds_ = elapsed(*started_);
  RCLCPP_INFO(rclcpp::get_logger("handover_demo"),
      "cup pour: total %.3f s, result=%s, code=%s, last=%s, phase=%s, execute=%s",
      *total_seconds_, result_.state.c_str(), result_.code.c_str(),
      result_.last_completed_step.c_str(), context_.snapshot().phase.c_str(),
      execute_ ? "true" : "false");
}

bool CupPourMotion::run(const MotionSequence & sequence) {
  std::string reason;
  if (!sequence_.start(sequence, reason, "Cup pour; poured contents are not sensor-verified")) {
    fail("NOT_READY", reason);
    return false;
  }
  return true;
}

bool CupPourMotion::arm_unmoved() const {
  const auto snapshot = context_.snapshot();
  const auto & names = robot_.arms.at(arm_).joints;
  if (guard_joints_.size() != names.size()) return false;
  for (size_t i = 0; i < names.size(); ++i) {
    const auto joint = snapshot.joints.find(names[i]);
    if (joint == snapshot.joints.end() ||
        std::abs(joint->second.position - guard_joints_[i]) >
            robot_.continuous_start_tolerance) {
      return false;
    }
  }
  return true;
}

void CupPourMotion::remember_joints() {
  guard_joints_.clear();
  const auto snapshot = context_.snapshot();
  for (const auto & name : robot_.arms.at(arm_).joints) {
    const auto joint = snapshot.joints.find(name);
    if (joint != snapshot.joints.end()) guard_joints_.push_back(joint->second.position);
  }
}

bool CupPourMotion::run_chain(const std::vector<Step> & steps) {
  phase(steps.front().name);
  std::string reason;
  if (!context_.ready(reason) || !executor_.ready(part(arm_, steps), reason)) {
    fail("NOT_READY", retries_ + reason);
    return false;
  }
  if (executor_.start_sequence(steps)) return true;
  const auto outcome = executor_.result();
  fail(outcome.code.empty() ? "COMMAND_REJECTED" : outcome.code, retries_ + outcome.detail);
  return false;
}

void CupPourMotion::tick_chain() {
  executor_.tick(); // Advances preparation, execution and timeouts; nothing else ticks it here.
  const auto outcome = executor_.result();
  if (!outcome.last_completed_step.empty()) {
    result_.last_completed_step = outcome.last_completed_step;
  }
  if (!outcome.phase.empty()) {
    context_.set_phase(outcome.phase, result_.last_completed_step);
  }
  result_.detail = outcome.detail;
  if (outcome.state == ExecutionState::Running || outcome.state == ExecutionState::Cancelling) {
    return;
  }
  if (outcome.state == ExecutionState::StopUnconfirmed) {
    fail(outcome.code, retries_ + outcome.detail);
    return;
  }
  const bool cancelling = result_.state == "CANCELLING";
  if (outcome.state == ExecutionState::Cancelled ||
      (cancelling && outcome.state != ExecutionState::Succeeded)) {
    finish_cancelled();
    return;
  }
  if (outcome.state != ExecutionState::Succeeded) {
    chain_failed(outcome);
    return;
  }
  if (cancelling) {
    finish_cancelled();
    return;
  }
  remember_joints(); // The lift fallback needs the arm still at the sweep end.
  start_after();
}

void CupPourMotion::start_after() {
  stage_ = Stage::After;
  auto after = parts_.afters[tilt_];
  if (!parts_.lifts.empty()) {
    // The other arm may have moved since build(): its line target is where it stands now.
    std::string reason;
    auto & line = after.steps.back();
    if (!read_joints(other_arm(arm_), other_target(line, arm_), reason)) {
      fail("NOT_READY", retries_ + reason + "; the cup may still be tilted over the basket");
      return;
    }
  }
  run(after);
}

bool CupPourMotion::start_fixed(std::string & reason) {
  try {
    const auto & saved = *fixed_;
    const auto live = fixed_node_->get_parameters(fixed_node_->list_parameters({}, 0).names);
    reason = settings_mismatch(saved.settings, settings_snapshot(live));
    if (!reason.empty()) return false;
    const auto & basket = parts_.basket;
    if (basket.header.frame_id != saved.frame) {
      reason = "Basket frame " + basket.header.frame_id + " differs from stored frame " + saved.frame;
      return false;
    }
    fixed_basket_distance_ = std::hypot(basket.pose.position.x - saved.basket[0],
        basket.pose.position.y - saved.basket[1]);
    const double tolerance = fixed_node_->get_parameter("pour_fixed.basket_tolerance").as_double();
    if (!std::isfinite(tolerance) || tolerance < 0) {
      throw std::invalid_argument("pour_fixed.basket_tolerance must be finite and nonnegative");
    }
    if (!std::isfinite(fixed_basket_distance_) || fixed_basket_distance_ > tolerance) {
      std::ostringstream out;
      out << "Basket XY distance " << fixed_basket_distance_ * 1000 << " mm exceeds "
          << tolerance * 1000 << " mm";
      reason = out.str();
      return false;
    }

    const auto snapshot = context_.snapshot();
    std::map<std::string, double> measured;
    for (const auto & name : saved.trajectory.joint_names) {
      const auto joint = snapshot.joints.find(name);
      if (joint == snapshot.joints.end() || !context_.joint_fresh(joint->second)) {
        throw std::runtime_error("Missing/stale joint state: " + name);
      }
      measured.emplace(name, joint->second.position);
    }
    SmoothPath path;
    auto & trajectory = path.trajectory.joint_trajectory;
    trajectory = saved.trajectory;
    replace_constant_joints(trajectory, measured, robot_.arms.at("right").joints);
    fixed_speed_scale_ = fixed_node_->get_parameter("pour_fixed.speed_scale").as_double();
    scale_time(trajectory, fixed_speed_scale_);

    std::vector<Step> steps;
    size_t point = 0;
    for (size_t stage = 0; stage < saved.segment_names.size(); ++stage) {
      const auto end_time = std::llround(saved.segment_end_times[stage] * 1e9);
      const auto end = std::lower_bound(saved.trajectory.points.begin() + point,
          saved.trajectory.points.end(), end_time, [](const auto & row, int64_t time) {
            return rclcpp::Duration(row.time_from_start).nanoseconds() < time;
          });
      if (end == saved.trajectory.points.end() ||
          rclcpp::Duration(end->time_from_start).nanoseconds() != end_time) {
        throw std::runtime_error("Missing stored endpoint for " + saved.segment_names[stage]);
      }
      const size_t index = end - saved.trajectory.points.begin();
      const auto & row = trajectory.points[index];
      path.point_steps.insert(path.point_steps.end(), index + 1 - point, stage);
      path.segment_end_times.push_back(rclcpp::Duration(row.time_from_start).seconds());
      point = index + 1;
      Step step;
      step.name = saved.segment_names[stage];
      step.type = "dual_joint";
      step.arm = "right";
      step.velocity_scale = step.acceleration_scale = 1.0;
      step.tolerance = M_PI / 180;
      for (const auto & [side, arm] : robot_.arms) {
        auto & target = side == "left" ? step.left_target : step.right_target;
        for (const auto & name : arm.joints) {
          const auto column = std::find(trajectory.joint_names.begin(), trajectory.joint_names.end(), name);
          if (column == trajectory.joint_names.end()) throw std::runtime_error("Stored path lacks " + name);
          target.push_back(row.positions[column - trajectory.joint_names.begin()]);
        }
      }
      steps.push_back(std::move(step));
    }
    if (point != trajectory.points.size()) throw std::runtime_error("Stored stage times leave points unmapped");
    remember_joints();
    if (!executor_.start_stored(path, steps)) {
      const auto outcome = executor_.result();
      if (outcome.state == ExecutionState::StopUnconfirmed) {
        fail(outcome.code, outcome.detail);
      }
      reason = outcome.detail.empty() ? "Executor refused the stored trajectory" : outcome.detail;
      return false;
    }
    stage_ = Stage::Fixed;
    phase(steps.front().name);
    RCLCPP_INFO(fixed_node_->get_logger(),
        "cup pour: fixed trajectory start basket_distance=%.1f mm speed_scale=%.3f duration=%.3f s generated=%s",
        fixed_basket_distance_ * 1000, fixed_speed_scale_, path.segment_end_times.back(),
        saved.generated.c_str());
    return true;
  } catch (const std::exception & error) {
    reason = error.what();
    return false;
  }
}

void CupPourMotion::fallback_fixed(const std::string & reason) {
  if (fixed_ || !fixed_load_warned_) {
    RCLCPP_WARN(fixed_node_->get_logger(), "fixed trajectory not used (%s)", reason.c_str());
    if (!fixed_) fixed_load_warned_ = true;
  }
  retries_ += "fixed trajectory not used (" + reason + "); ";
  if (run(parts_.before)) stage_ = Stage::Before;
  else result_.detail = retries_ + result_.detail;
}

void CupPourMotion::tick_fixed() {
  executor_.tick();
  const auto outcome = executor_.result();
  if (!outcome.last_completed_step.empty()) result_.last_completed_step = outcome.last_completed_step;
  if (!outcome.phase.empty()) context_.set_phase(outcome.phase, result_.last_completed_step);
  result_.detail = outcome.detail;
  if (outcome.state == ExecutionState::Running || outcome.state == ExecutionState::Cancelling) return;
  if (outcome.state == ExecutionState::StopUnconfirmed) {
    fail(outcome.code, outcome.detail);
    return;
  }
  if (result_.state == "CANCELLING" || outcome.state == ExecutionState::Cancelled) {
    finish_cancelled();
    return;
  }
  if (outcome.state == ExecutionState::Succeeded) {
    finish_sweep();
    return;
  }
  const auto code = outcome.code.empty() ? "EXECUTION_FAILED" : outcome.code;
  const auto reason = outcome.detail.empty() ? code : outcome.detail;
  std::string readiness;
  if (outcome.state == ExecutionState::Failed && outcome.retryable_before_motion &&
      !outcome.motion_sent && context_.ready(readiness) && arm_unmoved()) {
    fallback_fixed(reason);
    return;
  }
  fail(code, reason + "; the cup may still be tilted over the basket");
}

// Before any motion: the LIN tilt, then smaller end angles.
void CupPourMotion::chain_failed(const ExecutionResult & outcome) {
  std::string reason;
  const bool before_motion =
      outcome.state == ExecutionState::Failed && context_.ready(reason) && arm_unmoved();
  if (before_motion && stage_ == Stage::Chain && tilt_ + 1 < parts_.chains.size()) {
    std::ostringstream note;
    note << parts_.angles[tilt_] << " deg sweep (" << parts_.kinds[tilt_]
         << ") failed before moving (" << outcome.detail << "); ";
    retries_ += note.str();
    ++tilt_;
    run_chain(parts_.chains[tilt_]);
    return;
  }
  fail(outcome.code.empty() ? "EXECUTION_FAILED" : outcome.code, retries_ + outcome.detail);
}

void CupPourMotion::finish_sweep() {
  const bool stored = stage_ == Stage::Fixed;
  const char * how = stored ? "fixed trajectory" : stage_ == Stage::Rescue ? "LIN lift"
      : stage_ == Stage::After && !parts_.lifts.empty() ? "continuous" : "PTP lift";
  std::ostringstream detail;
  detail << arm_ << " hand poured sweeping " << pour_.sweep_start_angle_deg << " -> "
         << (stored ? fixed_->end_angle_deg : parts_.angles[tilt_]) << " deg ("
         << (stored ? fixed_->tilt_kind : parts_.kinds[tilt_])
         << ") and returned holding the cup (return: " << how << "); not sensor-verified";
  if (stored) detail << "; speed_scale=" << fixed_speed_scale_ << ", basket distance "
                     << fixed_basket_distance_ * 1000 << " mm";
  if (!retries_.empty()) detail << "; " << retries_;
  at_observation_pose_ = true;
  result_.state = "SUCCEEDED";
  result_.sequence_completed = true;
  result_.detail = detail.str();
  phase("CUP_POUR_COMPLETE");
}

void CupPourMotion::finish_cancelled() {
  result_.state = "CANCELLED";
  result_.code = "CANCELLED";
  result_.detail = "Stopped; the cup may still be tilted, no automatic untilt was issued";
}

void CupPourMotion::cancel() {
  if (!running()) {
    return;
  }
  result_.state = "CANCELLING";
  if (stage_ == Stage::Chain || stage_ == Stage::Fixed) {
    executor_.cancel();
  } else if (sequence_.running()) {
    sequence_.cancel();
  } else {
    finish_cancelled();
  }
  finish_timing();
}

void CupPourMotion::tick() {
  if (!running()) return;
  tick_pour();
  finish_timing();
}

void CupPourMotion::tick_pour() {
  if (!running()) {
    return;
  }
  if (!execute_) {
    // Preview: report the sweep end pose as the target; nothing moves.
    const auto & target = parts_.chains.front().back().target;
    approach_target_.header.frame_id = robot_.planning_frame;
    approach_target_.pose.position.x = target[0];
    approach_target_.pose.position.y = target[1];
    approach_target_.pose.position.z = target[2];
    approach_target_.pose.orientation.x = target[3];
    approach_target_.pose.orientation.y = target[4];
    approach_target_.pose.orientation.z = target[5];
    approach_target_.pose.orientation.w = target[6];
    result_.state = "SUCCEEDED";
    result_.sequence_completed = true;
    result_.detail = "Cup pour preview from the measured basket; nothing moved; "
                     "target_pose is the sweep end TCP pose";
    return;
  }
  if (stage_ == Stage::Idle) {
    if (fixed_node_ && arm_ == "right" &&
        fixed_node_->get_parameter("pour_fixed.enabled").as_bool()) {
      auto reason = fixed_load_error_;
      if ((!fixed_ || !start_fixed(reason)) && running()) fallback_fixed(reason);
      return;
    }
    if (run(parts_.before)) stage_ = Stage::Before;
    return;
  }
  if (stage_ == Stage::Fixed) {
    tick_fixed();
    return;
  }
  if (stage_ == Stage::Chain) {
    tick_chain();
    return;
  }
  sequence_.tick();
  if (sequence_.running()) {
    result_.detail = sequence_.result().detail;
    return;
  }
  const auto & outcome = sequence_.result();
  if (!outcome.last_completed_step.empty()) {
    result_.last_completed_step = outcome.last_completed_step;
  }
  if (outcome.code == "STOP_UNCONFIRMED") {
    fail(outcome.code, retries_ + outcome.detail);
    return;
  }
  if (outcome.state == "CANCELLED") {
    finish_cancelled();
    return;
  }
  if (outcome.state != "SUCCEEDED") {
    std::string reason;
    // Still at the sweep end: right after the hold (After) or before the PTP lift's first step.
    const bool at_lift_start = !parts_.afters.empty() &&
        ((stage_ == Stage::After && outcome.last_completed_step == parts_.hold.name) ||
            (stage_ == Stage::Lift && outcome.last_completed_step.empty()));
    const bool unmoved = at_lift_start && outcome.state == "FAILED" &&
        result_.state != "CANCELLING" && context_.ready(reason) && arm_unmoved();
    // Continuous return rejected before motion: the PTP lift, without a second hold.
    if (unmoved && stage_ == Stage::After && !parts_.lifts.empty()) {
      retries_ += "continuous return (pour_rise + pour_return_line) failed before moving (" +
          outcome.detail + "); ";
      stage_ = Stage::Lift;
      run(parts_.lifts[tilt_]);
      return;
    }
    // PTP lift rejected before motion: the LIN lift.
    if (unmoved) {
      retries_ += "pour_lift_mid (PTP) failed before moving (" + outcome.detail + "); ";
      stage_ = Stage::Rescue;
      run(parts_.safe_afters[tilt_]);
      return;
    }
    const bool lift_incomplete = at_lift_start ||
        (stage_ == Stage::Rescue && outcome.last_completed_step.empty()) ||
        (!parts_.afters.empty() && outcome.last_completed_step == "pour_lift_mid");
    fail(outcome.code.empty() ? "EXECUTION_FAILED" : outcome.code, retries_ + outcome.detail +
        (lift_incomplete ? "; the cup may still be tilted over the basket" : ""));
    return;
  }
  if (result_.state == "CANCELLING") {
    finish_cancelled();
    return;
  }
  if (stage_ == Stage::Before) {
    remember_joints();
    stage_ = Stage::Chain;
    run_chain(parts_.chains[tilt_]);
    return;
  }
  finish_sweep();
}
} // namespace demo_1f

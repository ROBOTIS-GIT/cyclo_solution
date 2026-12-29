#include "demo_1f/motions/initial/initial_pose_motion.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace demo_1f {
namespace {
const char * const sequence_detail = "Moving arms, head and lift to the DYNAMIXEL observation pose";
const char * const recovery_detail = "Slowly returning arms, head and lift to the initial pose (10 s)";

// Joint -> last target and tolerance in the initial_pose sequence.
std::map<std::string, std::pair<double, double>> initial_targets(const Config & config) {
  std::map<std::string, std::pair<double, double>> targets;
  const auto sequence = config.motion_sequences.find("initial_pose");
  if (sequence == config.motion_sequences.end()) return targets;
  for (const auto & step : sequence->second.steps) {
    std::vector<std::string> names;
    if (step.type == "joint_group") names = step.joint_names;
    else if (step.type == "joint" && config.arms.count(step.arm)) {
      names = config.arms.at(step.arm).joints;
    }
    for (size_t i = 0; i < names.size() && i < step.target.size(); ++i) {
      targets[names[i]] = {step.target[i], step.tolerance};
    }
  }
  return targets;
}
} // namespace

bool InitialPoseMotion::resolve_sequence(
    const std::string & sequence_name, MotionSequence & out, std::string & reason) const {
  const auto it = config_.motion_sequences.find(sequence_name);
  if (it != config_.motion_sequences.end() && !it->second.steps.empty()) {
    out = it->second;
    return true;
  }
  if (sequence_name == "recovery_pose") {
    const auto base = config_.motion_sequences.find("initial_pose");
    if (base != config_.motion_sequences.end() && !base->second.steps.empty()) {
      out = base->second;
      out.direction = "recovery_pose";
      for (auto & step : out.steps) {
        if (step.type == "joint_group") {
          step.min_duration = 10.0;
          step.timeout = std::max(step.timeout, 60.0);
        }
      }
      return true;
    }
  }
  reason = "Sequence is not configured: " + sequence_name;
  return false;
}

bool InitialPoseMotion::is_ready_to_start(
    std::string & reason, const std::string & sequence_name) const {
  MotionSequence sequence;
  if (!resolve_sequence(sequence_name, sequence, reason)) {
    return false;
  }
  if (releasing_) {
    reason = "Initial pose is releasing the held cup model";
    return false;
  }
  if (scene_ && !scene_->ready()) {
    reason = "Planning scene busy or unavailable";
    return false;
  }
  return SequenceMotion::is_ready_to_start(sequence, reason);
}

bool InitialPoseMotion::at_initial_pose(const std::string & arm, std::string & reason) const {
  return arm_at_initial_pose(config_, context_, arm, reason);
}

bool arm_at_initial_pose(const Config & config, const RobotContext & context,
    const std::string & arm, std::string & reason) {
  const auto sequence = config.motion_sequences.find("initial_pose");
  const auto side = config.arms.find(arm);
  if (sequence == config.motion_sequences.end() || side == config.arms.end()) {
    reason = "Initial pose or arm not configured: " + arm;
    return false;
  }
  const auto targets = initial_targets(config);
  auto names = side->second.joints;
  if (targets.count("lift_joint")) names.push_back("lift_joint"); // The lift carries both arms.
  const auto snapshot = context.snapshot();
  for (const auto & name : names) {
    const auto target = targets.find(name);
    const auto joint = snapshot.joints.find(name);
    if (target == targets.end()) {
      reason = "No initial pose target for " + name;
      return false;
    }
    if (joint == snapshot.joints.end()) {
      reason = "Missing joint feedback: " + name;
      return false;
    }
    if (std::abs(joint->second.position - target->second.first) > target->second.second) {
      reason = "Not at the initial pose: " + name;
      return false;
    }
    if (!context.joint_stationary(name, joint->second, reason)) return false;
  }
  reason.clear();
  return true;
}

std::optional<ArmTarget> initial_arm_target(
    const Config & config, const std::string & arm, std::string & reason) {
  const auto side = config.arms.find(arm);
  if (side == config.arms.end()) {
    reason = "Unknown arm: " + arm;
    return std::nullopt;
  }
  const auto targets = initial_targets(config);
  ArmTarget out{{}, INFINITY};
  for (const auto & name : side->second.joints) {
    const auto target = targets.find(name);
    if (target == targets.end()) {
      reason = "No initial pose target for " + name;
      return std::nullopt;
    }
    out.joints.push_back(target->second.first);
    out.tolerance = std::min(out.tolerance, target->second.second);
  }
  return out;
}

bool InitialPoseMotion::start(std::string & reason, const std::string & sequence_name) {
  if (!is_ready_to_start(reason, sequence_name)) return false;
  if (!resolve_sequence(sequence_name, active_sequence_, reason)) return false;
  active_detail_ = sequence_name == "recovery_pose" ? recovery_detail : sequence_detail;
  release_result_ = {};
  cancel_requested_ = false;
  if (!scene_) {
    return SequenceMotion::start(active_sequence_, reason, active_detail_);
  }
  if (!scene_->apply(make_cup_release_scene(config_))) {
    reason = "Cannot release held cup model";
    return false;
  }
  releasing_ = true;
  release_result_.state = "RUNNING";
  release_result_.detail = "Releasing held cup model before opening grippers";
  context_.set_phase("RELEASE_CUP_MODEL", {});
  return true;
}

void InitialPoseMotion::tick() {
  if (!releasing_) {
    SequenceMotion::tick();
    return;
  }
  const auto outcome = scene_->poll();
  if (outcome.state == ExecutionState::Running) return;
  releasing_ = false;
  if (outcome.state != ExecutionState::Succeeded) {
    release_result_.state = outcome.code == "SCENE_UNCONFIRMED" ? "FAULT" : "FAILED";
    release_result_.code = outcome.code;
    release_result_.detail = "RELEASE_CUP_MODEL: " + outcome.detail;
    return;
  }
  if (cancel_requested_) {
    release_result_.state = "CANCELLED";
    release_result_.code = "CANCELLED";
    release_result_.detail = "Cancelled before any motion";
    return;
  }
  std::string reason;
  if (!SequenceMotion::start(active_sequence_, reason, active_detail_)) {
    release_result_.state = "FAILED";
    release_result_.code = "NOT_READY";
    release_result_.detail = reason;
    return;
  }
  release_result_ = {}; // The sequence owns the result from here.
}

void InitialPoseMotion::cancel() {
  if (releasing_) {
    cancel_requested_ = true; // The scene call cannot be cancelled; stop before moving.
    release_result_.state = "CANCELLING";
    return;
  }
  SequenceMotion::cancel();
}
} // namespace demo_1f

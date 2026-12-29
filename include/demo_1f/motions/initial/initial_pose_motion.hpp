#pragma once
#include "demo_1f/motions/common/cup_scene.hpp"
#include "demo_1f/motions/common/sequence_motion.hpp"
#include <optional>

namespace demo_1f {
// One arm (and the lift) within the initial_pose sequence's tolerance and stationary.
bool arm_at_initial_pose(const Config & config, const RobotContext & context,
    const std::string & arm, std::string & reason);

struct ArmTarget {
  std::vector<double> joints; // In the arm's config joint order.
  double tolerance;           // Tightest initial_pose tolerance of those joints.
};
// One arm's initial_pose joint targets.
std::optional<ArmTarget> initial_arm_target(
    const Config & config, const std::string & arm, std::string & reason);

// Initial pose sequence. With a scene port, a held cup model is released before the grippers open.
class InitialPoseMotion : public SequenceMotion {
public:
  InitialPoseMotion(const Config & config, RobotContext & context, ExecutorPort & executor,
      ApproachScenePort * scene = nullptr)
      : SequenceMotion(config, context, executor), context_(context), scene_(scene) {}
  bool is_ready_to_start(
      std::string & reason, const std::string & sequence_name = "initial_pose") const;
  // One arm (and the lift) within the initial pose's tolerance and stationary.
  bool at_initial_pose(const std::string & arm, std::string & reason) const;
  bool start(std::string & reason, const std::string & sequence_name = "initial_pose");
  void tick();
  void cancel();
  bool running() const { return releasing_ || SequenceMotion::running(); }
  const MotionResult & result() const {
    return release_result_.state == "IDLE" ? SequenceMotion::result() : release_result_;
  }

private:
  bool resolve_sequence(
      const std::string & sequence_name, MotionSequence & out, std::string & reason) const;
  RobotContext & context_;
  ApproachScenePort * scene_;
  bool releasing_{false}, cancel_requested_{false};
  MotionSequence active_sequence_;
  std::string active_detail_;
  MotionResult release_result_; // IDLE unless the release step is running or ended the motion.
};
} // namespace demo_1f

#pragma once
#include "demo_1f/motions/common/cup_motion.hpp"
#include "demo_1f/motions/common/sequence_motion.hpp"

namespace demo_1f {
// Held cup moves between hands with taught YAML sequences cup_<giver>_to_<receiver> (transfer),
// *_grasp (insert and close) and *_release. Receiver contact is allowed only before the grasp;
// MoveIt's attached cup moves to the receiver before the release. Preview never moves.
// cup_handover_continuous (left giver): cup_ready + *_continuous insert as one smoothed path;
// rejected before motion -> contact revoked, then the separate steps above.
// Demo blend: the pick ran those steps after its lift; begin_after_insert() starts at the grasp.
class CupHandoverMotion final : public CupMotion {
public:
  CupHandoverMotion(const Config & robot,
      const ApproachConfig & config,
      RobotContext & context,
      ExecutorPort & executor,
      ApproachScenePort & scene,
      std::string giver = "left");
  bool is_ready_to_start(const std::string & arm,
      const std::string & cup_id,
      std::string & reason,
      bool execute = true) const override;
  bool start(const std::string & arm,
      const std::string & cup_id,
      std::string & reason,
      bool execute = true) override;
  void tick() override;
  void cancel() override;
  std::vector<Step> continuous_steps(std::string & reason) const override;
  void begin_after_insert() override; // Receiver contact was allowed by the pick.
  void set_side_callbacks(SideCallbacks side) override;
  std::string side_return_sequence() const override;
  bool side_return_started() const override { return side_return_started_; }

private:
  class CupSequence final : public SequenceMotion {
  public:
    CupSequence(const Config & robot, RobotContext & context, ExecutorPort & executor,
        CupHandoverMotion & motion)
        : SequenceMotion(robot, context, executor), motion_(motion) {}

  private:
    void step_started(const Step & step) override;
    void step_completed(const Step & step) override;
    CupHandoverMotion & motion_;
  };

  const char * initial_phase() const override {
    return "CUP_HANDOVER_TRANSFER";
  }

  bool supports_arm(const std::string & arm) const override {
    return arm == giver_;
  }

  void reset() override;
  const MotionSequence * sequence(const std::string & name, std::string & reason) const;
  bool start_sequence(const std::string & name);
  bool apply_swap_scene();
  void finish_cancelled();
  void start_continuous();
  void finish_continuous();
  void fall_back(const std::string & why);
  bool arms_unmoved() const;
  void start_return();
  void tick_return();
  void fallback_retreat(const std::string & reason);
  void discard_return_preparation();
  void complete_transfer();
  const std::string giver_, receiver_;
  CupSequence sequence_;
  SideCallbacks side_;
  MotionSequence fallback_release_;
  TimePoint release_completed_at_{};
  bool side_prepared_{false}, side_pending_{false}, side_return_started_{false};
  bool side_goal_sent_{false}, side_start_timed_out_{false};
  std::string running_sequence_;
  bool cancel_requested_{false};
  bool continuous_tried_{false}, inserted_{false};
  std::map<std::string, double> start_joints_;
};
} // namespace demo_1f

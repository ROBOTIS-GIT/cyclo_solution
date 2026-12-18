#pragma once
#include "demo_1f/motions/common/cup_motion.hpp"
#include "demo_1f/motions/common/sequence_motion.hpp"
#include "demo_1f/motions/pour/pour_fixed_trajectory.hpp"
#include "demo_1f/motions/pour/pour_geometry.hpp"

namespace demo_1f {
std::vector<Step> pour_sweep_steps(const PourSweepPlan & plan, size_t angle_index,
    const PourConfig & config, const std::string & arm, const std::string & frame);

// Pour over the measured basket: a tilt+sweep LIN chain (or the stored pour_fixed trajectory).
class CupPourMotion final : public CupMotion {
public:
  CupPourMotion(const Config & robot,
      const ApproachConfig & config,
      const PourConfig & pour,
      RobotContext & context,
      ExecutorPort & executor,
      ApproachScenePort & scene,
      rclcpp::Node * fixed_node = nullptr);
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
  void request_accepted(TimePoint time) override {
    accepted_at_ = time;
  }

  std::optional<double> total_duration() const {
    return total_seconds_;
  }

private:
  const char * initial_phase() const override {
    return "CUP_POUR";
  }

  bool supports_arm(const std::string & arm) const override {
    return arm == "right";
  }

  struct Parts {
    MotionSequence before;        // pour_above.
    std::vector<double> angles;   // Per chain: end angle, for retry notes and the result.
    Step hold, back;
    // Sweep, per end angle: joint-line tilt chain, then the slower all-LIN chain.
    std::vector<std::vector<Step>> chains;
    std::vector<std::string> kinds;        // Per chain: which tilt it uses, for retry notes.
    // Per chain: hold, PTP then LIN lift, return; two LIN steps if the PTP is rejected before motion.
    // Continuous return: afters = hold, pour_rise + pour_return_line; lifts = the PTP lift (no hold).
    std::vector<MotionSequence> afters, lifts, safe_afters;
    geometry_msgs::msg::PoseStamped basket; // Basket value the targets were built from.
    std::string targets;                    // Sweep lip targets for the start log.
  };

  void reset() override;
  std::optional<Parts> build(const std::string & arm, std::string & reason) const;
  bool build_sweep(const std::string & arm, const geometry_msgs::msg::Pose & tcp,
      const Step & back, const std::vector<double> & other_joints, Parts & parts,
      std::string & reason) const;
  bool read_joints(const std::string & side, std::vector<double> & joints,
      std::string & reason) const;
  void start_after();
  bool run(const MotionSequence & part);
  bool run_chain(const std::vector<Step> & steps);
  bool start_fixed(std::string & reason);
  void fallback_fixed(const std::string & reason);
  void tick_fixed();
  void tick_chain();
  void chain_failed(const ExecutionResult & outcome);
  void finish_sweep();
  void remember_joints();
  bool arm_unmoved() const;
  void finish_cancelled();
  void tick_pour();
  void finish_timing();
  const PourConfig & pour_;
  SequenceMotion sequence_;
  rclcpp::Node * fixed_node_;
  std::optional<PourFixedTrajectory> fixed_;
  std::string fixed_load_error_;
  bool fixed_load_warned_{false};
  double fixed_speed_scale_{1}, fixed_basket_distance_{0};
  Parts parts_;
  enum class Stage { Idle, Fixed, Before, Chain, After, Lift, Rescue } stage_{Stage::Idle};
  size_t tilt_{0};
  std::vector<double> guard_joints_; // Arm joints before the motion arm_unmoved() guards.
  std::string retries_;
  std::optional<TimePoint> accepted_at_, started_;
  std::optional<double> total_seconds_;
};
} // namespace demo_1f

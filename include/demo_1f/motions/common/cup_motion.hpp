#pragma once
#include "demo_1f/core/executor_port.hpp"
#include "demo_1f/core/motion_result.hpp"
#include "demo_1f/core/side_motion_port.hpp"
#include "demo_1f/motions/common/cup_scene.hpp"
#include "demo_1f/runtime/state/robot_context.hpp"

namespace demo_1f {
class CupMotion {
public:
  CupMotion(const Config & robot,
      const ApproachConfig & config,
      RobotContext & context,
      ExecutorPort & executor,
      ApproachScenePort & scene);
  virtual bool is_ready_to_start(const std::string & arm,
      const std::string & cup_id,
      std::string & reason,
      bool execute = true) const;
  virtual bool start(const std::string & arm,
      const std::string & cup_id,
      std::string & reason,
      bool execute = true);
  virtual ~CupMotion() = default;
  // Optional action acceptance timestamp; other cup motions keep the default no-op.
  virtual void request_accepted(TimePoint) {}
  virtual void tick() = 0;
  virtual void cancel();

  // Demo PICK_CUP -> HANDOVER_CUP blend; every hook is a no-op unless a motion overrides it.
  // Handover side: the steps a pick may run right after its lift (empty: why says).
  virtual std::vector<Step> continuous_steps(std::string & reason) const {
    reason = "not a blendable handover";
    return {};
  }
  // Pick side, after start(): run these steps after the lift in one path (false: unsupported).
  virtual bool continue_into(std::vector<Step>, std::string) { return false; }
  virtual bool continued_into_handover() const { return false; } // Last pick ran them.
  // Handover side, after start(): the receiver is already inserted; go straight to the grasp.
  virtual void begin_after_insert() {}
  virtual void set_side_callbacks(SideCallbacks) {}
  virtual std::string side_return_sequence() const { return {}; }
  virtual bool side_return_started() const { return false; }
  // A new /run_demo (not a resume): forget what earlier runs left.
  virtual void begin_demo_run() {}
  // After start(): use only a cup whose newest image is after this time (nullopt: any).
  // Set only by a cup recovery approach; the approach then never falls back to OMPL.
  virtual void require_cup_after(std::optional<TimePoint>) {}
  bool running() const;
  const std::string & current_phase() const { return phase_; }

  virtual bool blocks_other_motion() const {
    return running() || result_.code == "SCENE_UNCONFIRMED" || result_.code == "STOP_UNCONFIRMED";
  }

  const MotionResult & result() const {
    return result_;
  }

  const geometry_msgs::msg::PoseStamped & approach_target() const {
    return approach_target_;
  }

  const geometry_msgs::msg::PoseStamped & estimated_cup_pose() const {
    return estimated_cup_pose_;
  }

  bool at_observation_pose() const {
    return at_observation_pose_;
  }

protected:
  virtual const char * initial_phase() const = 0;

  virtual bool supports_arm(const std::string &) const {
    return true;
  }

  virtual void reset() = 0;
  bool execute_step(const Step & step);
  void phase(const std::string & name);
  void fail(const std::string & code, const std::string & detail);
  const Config & robot_;
  const ApproachConfig & config_;
  RobotContext & context_;
  ExecutorPort & executor_;
  ApproachScenePort & scene_;
  MotionResult result_;
  std::string arm_, cup_id_, phase_;
  TimePoint phase_started_;
  bool execute_{false}, moving_{false}, scene_pending_{false};
  bool at_observation_pose_{false};
  geometry_msgs::msg::PoseStamped approach_target_, estimated_cup_pose_;
};
} // namespace demo_1f

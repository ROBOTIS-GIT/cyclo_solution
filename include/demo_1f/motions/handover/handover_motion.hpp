#pragma once
#include "demo_1f/motions/common/sequence_motion.hpp"
#include "demo_1f/core/side_motion_port.hpp"

namespace demo_1f {
class HandoverMotion : public SequenceMotion {
public:
  using SideCallbacks = demo_1f::SideCallbacks;

  HandoverMotion(const Config & config, RobotContext & context, ExecutorPort & executor)
      : SequenceMotion(config, context, executor) {}
  bool is_ready_to_start(const std::string & direction, std::string & reason,
      bool prepare_only = false) const;
  bool start(const std::string & direction, std::string & reason, bool prepare_only = false,
      SideCallbacks side = {});
  void tick();
  void cancel();
  bool continuous_return_enabled() const { return continuous_return_; }
  bool side_return_started() const { return side_return_started_; }
  // The full sequence's first bundle, for a later start(direction) from this start pose.
  bool prepare(const std::string & direction, const std::map<std::string, double> & start);

private:
  bool before_step(Step & step) override;
  void step_started(const Step & step) override;
  void step_completed(const Step & step) override;
  void discard_side_preparation();
  void fallback(const std::string & reason);
  SideCallbacks side_;
  bool continuous_return_{false};
  bool side_return_started_{false};
  bool prepare_requested_{false};
  bool side_goal_sent_{false};
  bool side_start_timed_out_{false};
  TimePoint release_completed_at_{};
};
} // namespace demo_1f

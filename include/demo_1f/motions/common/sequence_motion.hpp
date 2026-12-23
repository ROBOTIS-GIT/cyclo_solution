#pragma once
#include "demo_1f/core/executor_port.hpp"
#include "demo_1f/core/motion_result.hpp"
#include "demo_1f/runtime/state/robot_context.hpp"

namespace demo_1f {
// Shared non-blocking sequence lifecycle for initialization and handover.
class SequenceMotion {
public:
  SequenceMotion(const Config & config, RobotContext & context, ExecutorPort & executor)
      : config_(config), context_(context), executor_(executor) {}
  virtual ~SequenceMotion() = default;
  bool is_ready_to_start(const MotionSequence & sequence, std::string & reason) const;
  bool start(const MotionSequence & sequence, std::string & reason, const std::string & detail);
  void tick();
  // First blended bundle of sequence prepared ahead from start (false: not started).
  bool prepare_first(const MotionSequence & sequence, const std::map<std::string, double> & start);
  void discard_prepared();
  void cancel();
  bool running() const;
  const MotionResult & result() const { return result_; }

protected:
  const Config & config_;
  virtual bool before_step(Step &) { return true; }
  virtual void step_started(const Step &) {}
  virtual void step_completed(const Step &) {}
  void fail(const std::string & code, const std::string & detail);

private:
  RobotContext & context_;
  ExecutorPort & executor_;
  MotionSequence selected_sequence_;
  size_t step_index_{0};
  bool step_active_{false};
  size_t active_step_count_{1};
  MotionResult result_;
};
} // namespace demo_1f

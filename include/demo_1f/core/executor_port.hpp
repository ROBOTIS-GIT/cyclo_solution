#pragma once
#include "demo_1f/core/types.hpp"

namespace demo_1f {
struct SmoothPath;

class ExecutorPort {
public:
  virtual ~ExecutorPort() = default;
  virtual bool ready(const MotionSequence & sequence, std::string & reason) const = 0;
  virtual bool start(const Step & step) = 0;

  virtual bool start_sequence(const std::vector<Step> &) {
    return false;
  }

  virtual bool start_stored(const SmoothPath &, const std::vector<Step> &) {
    return false;
  }

  // Prepares a start_sequence() path from a predicted start; false: not started (nothing changes).
  virtual bool prepare_sequence(
      const std::vector<Step> &, const std::map<std::string, double> &) {
    return false;
  }

  virtual void discard_prepared() {}

  // Planned end joints (config order) of a named step of the current or last operation.
  virtual std::optional<std::vector<double>> planned_step_end(
      const std::string &, const std::string &) const {
    return std::nullopt;
  }

  // One arm's pose step with the other arm's joint steps as one combined path (false: none).
  virtual bool start_paired(const Step &, const std::vector<Step> &) {
    return false;
  }

  // One arm's joint steps run beside the main operation (false: not started).
  virtual bool start_side(const std::vector<Step> &) {
    return false;
  }

  virtual bool prepare_side_ahead(const std::vector<Step> &, const Step &) { return false; }
  virtual void discard_prepared_side() {}

  virtual void tick_side() {}

  virtual void cancel_side(
      const std::string & = "CANCELLED", const std::string & = "Cancelled") {}

  virtual ExecutionResult side_result() const {
    return {};
  }
  // Measured progress on the accepted side path.
  virtual bool side_passed_step(const std::string &) const { return false; }
  virtual bool side_at_goal() const { return false; }

  virtual void tick() = 0;
  virtual void cancel(
      const std::string & code = "CANCELLED", const std::string & reason = "Cancelled") = 0;
  virtual ExecutionResult result() const = 0;
  // The main operation alone: result() also reports an unconfirmed side stop in its place.
  virtual ExecutionResult main_result() const { return result(); }
};

} // namespace demo_1f

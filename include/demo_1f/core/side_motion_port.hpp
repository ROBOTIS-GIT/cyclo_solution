#pragma once
#include "demo_1f/core/types.hpp"
#include <functional>
#include <string>

namespace demo_1f {
struct SideCallbacks {
  std::function<void(const std::string &, const Step &)> prepare;
  std::function<bool(const std::string &, std::string &)> start;
  std::function<ExecutionResult()> result;
  std::function<void()> cancel;
  std::function<void()> discard;
  std::function<bool(const std::string &)> passed_step;
};

// One arm's independent return beside the other arm's work; TaskManager ticks it every cycle.
class SideMotionPort {
public:
  virtual ~SideMotionPort() = default;
  virtual bool start(std::string & reason) = 0; // False: failed before any motion.
  virtual void tick() = 0;
  virtual void cancel() = 0;                     // Request only; result() reports the stop.
  virtual ExecutionResult result() const = 0;
  virtual std::string arm() const = 0; // Arm of the configured default sequence.
  // Starts another configured sequence in the same side slot; false: failed before any motion.
  virtual bool start_sequence(const std::string & sequence, std::string & reason) {
    reason = "Side port cannot run " + sequence;
    return false;
  }
  virtual bool prepare_sequence(const std::string &, const Step &) { return false; }
  virtual void discard_prepared() {}
  virtual bool passed_step(const std::string &) const { return false; }
  virtual bool at_goal() const { return false; }
  virtual std::string active_arm() const { return arm(); } // Arm of the last started sequence.
  // Arm of a configured sequence ("" = the default one); empty when unknown.
  virtual std::string sequence_arm(const std::string & sequence) const {
    return sequence.empty() ? arm() : std::string();
  }
};
} // namespace demo_1f

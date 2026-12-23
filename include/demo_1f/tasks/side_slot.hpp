#pragma once
#include "demo_1f/core/side_motion_port.hpp"
#include <functional>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace demo_1f {
// The one side slot: an arm's independent return beside the other arm's work (APPROACH_CUP,
// PLACE_CUP, handovers), or the left return after REFINE_CUP. Owns its failure and timings;
// the demo and the standalone actions decide what a failure means for them.
class SideSlot {
public:
  struct Failure {
    std::string code, detail;
    bool before_motion;
  };
  struct Hooks {
    std::function<bool()> faulted;           // A latched fault: no new return starts.
    std::function<std::string()> fault_code; // For the refusal message.
    std::function<void(const std::string &, const std::string &)> latch_fault;
  };
  SideSlot(rclcpp::Node & node, SideMotionPort * port, Hooks hooks);

  SideMotionPort * port() const { return port_; } // Null: no side return configured.
  bool active() const; // Running or stopping.
  void tick() { if (port_) port_->tick(); }
  // Empty sequence: the port's configured return; otherwise that sequence in the same slot.
  // Its arm (not the name) decides the left or right return rules.
  bool start(std::string & reason, const std::string & sequence = {});
  // A left return now, or once the return already running has succeeded (deferred).
  // false: it was refused now; true: started or deferred.
  bool request_left_return(const std::string & sequence);
  bool left_deferred() const { return left_deferred_; }
  void cancel_deferred_left() { left_deferred_ = false; }
  void start_deferred_left(bool may_start);
  void cancel(); // Request only; a deferred left return stays (cancel_deferred_left()).
  // Records the end of a watched return; true: a failure was recorded just now.
  bool watch();
  bool passed_step(const std::string & step); // Notes cup_exit of cup_back_right_return.
  bool blocks_cup(const std::string & name, const std::string & arm) const;
  // PLACE_CUP (no argument) or HANDOVER_CUP_BACK (its own return sequence) may use the right return.
  bool cup_return_ready(std::string & reason,
      const std::optional<std::string> & back_sequence = std::nullopt) const;
  // PLACE_CUP's right return; keeps the one HANDOVER_CUP_BACK already started.
  bool start_place(std::string & reason);

  const std::string & sequence() const { return sequence_; } // Of the last started return.
  bool left() const { return left_; } // The last started return was a left one.
  bool exit_confirmed() const { return exit_confirmed_; } // cup_back_right_return passed cup_exit.

  // Read and cleared by whoever reports it (a demo stage, a standalone action).
  std::optional<Failure> failure;
  bool stage_stop_sent{false}; // The stage or action was stopped once for this failure.
  double right_seconds{-1}; // Last right return, for the round summary.
  double left_seconds{-1};  // Last left return, reported in the next round summary.
  std::string place_sequence; // approach.place_return_sequence; empty: the port's default.

private:
  friend class TaskManagerTestAccess;
  bool start_left(const std::string & sequence); // Logs a refusal.
  rclcpp::Node & node_;
  SideMotionPort * port_;
  Hooks hooks_;
  std::string sequence_;
  bool exit_confirmed_{false};
  bool watching_{false}, cancel_requested_{false};
  bool left_{false};
  bool left_deferred_{false};
  std::string left_sequence_; // The deferred left return; set with left_deferred_.
  TimePoint started_at_{};
};
} // namespace demo_1f

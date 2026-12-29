#pragma once
#include "demo_1f/tasks/demo_flow.hpp"
#include <chrono>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace demo_1f {
enum class BasketVerdict { Unknown, HasCell, EmptyConfirmed };

// One demo run: its stage, command mode, round and cycle counters and stage times. No ROS.
// A new command starts a fresh run; resume keeps it (see start() and resume()).
struct DemoRun {
  using Time = std::chrono::steady_clock::time_point; // TimePoint, without the ROS types.
  Stage stage{Stage::None}, completed{Stage::None};
  bool pick_only{false}, initial_only{false}, recovery_pose{false}, loop{false}, stop_after_cycle{false};
  int cycles{0};       // Completed cycles of this loop run.
  int rounds{0};       // Toward demo.max_cell_rounds; a resume after the limit restarts it.
  int total_rounds{0}; // Cell rounds in this cycle.
  bool round_limit_hit{false};
  BasketVerdict basket{BasketVerdict::Unknown};
  // Stage times, keyed by the stage name as the logs print them.
  std::map<std::string, double> round_stage_seconds; // Cell stages of the current round.
  double cell_seconds{0}, cup_seconds{0};
  std::vector<std::pair<std::string, double>> stage_seconds; // Non-cell stages, in order.
  Time started{}, stage_entered{};
  Time loop_started{}; // The command itself; started moves with every cycle.

  struct RoundTimes {
    int number;
    double seconds, pick, handover, approach, refine;
  };

  void enter(Stage next, Time now);
  void start(const std::string & command, Time now); // Any command but resume.
  void resume(Time now);
  void record_success(Time now); // The stage succeeded: its time and the checkpoint.
  RoundTimes finish_round();     // REFINE_CUP done: count the round and close its times.
  void drop_round(Time now);     // Empty basket: the unfinished round's time, no count.
  void add_round_time(Time now); // Cup recovery: the failed stage's time stays in the round.
  void start_cycle(Time now);    // Loop: per-cycle records reset, starts at PICK_DYNAMIXEL.
  bool loop_continues() const { return loop && !stop_after_cycle; }
  DemoConditions conditions(int cells_per_basket, int max_cell_rounds, bool place_gate) const;
  std::string feedback_detail(const std::string & detail) const; // "Round N: " inside a round.
};
} // namespace demo_1f

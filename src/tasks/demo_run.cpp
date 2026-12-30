#include "demo_1f/tasks/demo_run.hpp"

namespace demo_1f {
namespace {
double seconds_between(DemoRun::Time from, DemoRun::Time to) {
  return std::chrono::duration<double>(to - from).count();
}
} // namespace

void DemoRun::enter(Stage next, Time now) {
  stage = next;
  stage_entered = now;
}

void DemoRun::start(const std::string & command, Time now) {
  *this = DemoRun{}; // Nothing carries over from an earlier run.
  pick_only = command == "pick";
  recovery_pose = command == "recovery";
  initial_only = command == "initial" || recovery_pose;
  loop = command == "loop"; // Resume keeps it.
  started = loop_started = now;
  enter(pick_only ? Stage::PickDynamixel : Stage::InitializeRobot, now);
}

void DemoRun::resume(Time now) {
  pick_only = false;
  if (round_limit_hit) rounds = 0; // New round batch after CELL_ROUND_LIMIT.
  round_limit_hit = false;
  stage_entered = now; // Stage times exclude the operator pause.
}

void DemoRun::record_success(Time now) {
  const double seconds = seconds_between(stage_entered, now);
  const auto & name = to_string(stage);
  // Summed: a cup recovery runs APPROACH_CUP and REFINE_CUP again in the same round.
  if (is_cell_stage(stage)) round_stage_seconds[name] += seconds;
  if (is_cup_stage(stage)) cup_seconds += seconds;
  if (!is_cell_stage(stage)) stage_seconds.emplace_back(name, seconds);
  completed = stage;
}

DemoRun::RoundTimes DemoRun::finish_round() {
  ++rounds;
  ++total_rounds;
  const auto of = [this](Stage cell) {
    const auto it = round_stage_seconds.find(to_string(cell));
    return it == round_stage_seconds.end() ? 0.0 : it->second;
  };
  RoundTimes times{total_rounds, 0, of(Stage::PickDynamixel), of(Stage::Handover),
      of(Stage::ApproachCup), of(Stage::RefineCup)};
  for (const auto & [name, value] : round_stage_seconds) times.seconds += value;
  cell_seconds += times.seconds;
  round_stage_seconds.clear();
  return times;
}

void DemoRun::drop_round(Time now) {
  cell_seconds += seconds_between(stage_entered, now);
  round_stage_seconds.clear();
}

void DemoRun::add_round_time(Time now) {
  round_stage_seconds[to_string(stage)] += seconds_between(stage_entered, now);
}

void DemoRun::start_cycle(Time now) {
  // The robot is already at the initial pose, so INITIALIZE_ROBOT is skipped.
  rounds = total_rounds = 0;
  round_limit_hit = false;
  basket = BasketVerdict::Unknown;
  round_stage_seconds.clear();
  cell_seconds = cup_seconds = 0;
  stage_seconds.clear();
  started = now;
  enter(Stage::PickDynamixel, now);
}

DemoConditions DemoRun::conditions(int cells_per_basket, int max_cell_rounds,
    bool place_gate) const {
  DemoConditions c;
  c.initial_only = initial_only;
  c.pick_only = pick_only;
  c.loop = loop;
  c.stop_after_cycle = stop_after_cycle;
  c.rounds = rounds;
  c.total_rounds = total_rounds;
  c.cells_per_basket = cells_per_basket;
  c.max_cell_rounds = max_cell_rounds;
  c.place_return_gate = place_gate;
  return c;
}

std::string DemoRun::feedback_detail(const std::string & detail) const {
  const bool in_round = !pick_only && !initial_only && is_cell_stage(stage);
  return in_round ? "Round " + std::to_string(total_rounds + 1) + ": " + detail : detail;
}
} // namespace demo_1f

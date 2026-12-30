#include "demo_1f/tasks/demo_run.hpp"
#include <gtest/gtest.h>

namespace demo_1f {
namespace {
using namespace std::chrono_literals;
const DemoRun::Time t0{std::chrono::seconds(100)};

// A run with every record set, as after a few rounds of a loop.
DemoRun busy() {
  DemoRun run;
  run.stage = run.completed = Stage::RefineCup;
  run.pick_only = run.initial_only = run.loop = run.stop_after_cycle = true;
  run.cycles = 2;
  run.rounds = 3;
  run.total_rounds = 4;
  run.round_limit_hit = true;
  run.basket = BasketVerdict::HasCell;
  run.round_stage_seconds = {{"HANDOVER", 1.0}};
  run.cell_seconds = run.cup_seconds = 5;
  run.stage_seconds = {{"PICK_CUP", 2.0}};
  run.started = run.loop_started = run.stage_entered = t0 - 50s;
  return run;
}

TEST(DemoRunTest, ANewCommandStartsFromNothing) {
  for (const std::string command : {"start", "loop", "initial", "pick"}) {
    auto run = busy();
    run.start(command, t0);
    EXPECT_EQ(run.stage, command == "pick" ? Stage::PickDynamixel : Stage::InitializeRobot);
    EXPECT_EQ(run.completed, Stage::None) << command;
    EXPECT_EQ(run.pick_only, command == "pick");
    EXPECT_EQ(run.initial_only, command == "initial");
    EXPECT_EQ(run.loop, command == "loop");
    EXPECT_FALSE(run.stop_after_cycle);
    EXPECT_EQ(run.cycles, 0);
    EXPECT_EQ(run.rounds, 0);
    EXPECT_EQ(run.total_rounds, 0);
    EXPECT_FALSE(run.round_limit_hit);
    EXPECT_EQ(run.basket, BasketVerdict::Unknown);
    EXPECT_TRUE(run.round_stage_seconds.empty());
    EXPECT_EQ(run.cell_seconds, 0);
    EXPECT_EQ(run.cup_seconds, 0);
    EXPECT_TRUE(run.stage_seconds.empty());
    EXPECT_EQ(run.started, t0);
    EXPECT_EQ(run.loop_started, t0);
    EXPECT_EQ(run.stage_entered, t0);
  }
}

TEST(DemoRunTest, ResumeKeepsTheRunAndRestartsRoundsOnlyAfterTheLimit) {
  auto run = busy();
  run.resume(t0);
  EXPECT_EQ(run.stage, Stage::RefineCup);
  EXPECT_EQ(run.completed, Stage::RefineCup);
  EXPECT_FALSE(run.pick_only); // A resumed pick goes on with the handover.
  EXPECT_TRUE(run.initial_only);
  EXPECT_TRUE(run.loop);
  EXPECT_TRUE(run.stop_after_cycle);
  EXPECT_EQ(run.cycles, 2);
  EXPECT_EQ(run.rounds, 0); // CELL_ROUND_LIMIT: a new batch of rounds.
  EXPECT_EQ(run.total_rounds, 4);
  EXPECT_FALSE(run.round_limit_hit);
  EXPECT_EQ(run.round_stage_seconds.at("HANDOVER"), 1.0);
  EXPECT_EQ(run.started, t0 - 50s);
  EXPECT_EQ(run.stage_entered, t0); // The operator pause is not stage time.

  auto unlimited = busy();
  unlimited.round_limit_hit = false;
  unlimited.resume(t0);
  EXPECT_EQ(unlimited.rounds, 3);
}

TEST(DemoRunTest, SuccessTimesGoToTheRoundTheCupSectionOrTheStageList) {
  DemoRun run;
  run.enter(Stage::Handover, t0);
  run.record_success(t0 + 2s);
  EXPECT_EQ(run.completed, Stage::Handover);
  EXPECT_EQ(run.round_stage_seconds.at("HANDOVER"), 2.0);
  EXPECT_TRUE(run.stage_seconds.empty());
  run.enter(Stage::PourCup, t0);
  run.record_success(t0 + 3s);
  EXPECT_EQ(run.cup_seconds, 3.0);
  ASSERT_EQ(run.stage_seconds.size(), 1u);
  EXPECT_EQ(run.stage_seconds[0], (std::pair<std::string, double>{"POUR_CUP", 3.0}));
  run.enter(Stage::InitializeRobot, t0);
  run.record_success(t0 + 1s);
  EXPECT_EQ(run.cup_seconds, 3.0);
  ASSERT_EQ(run.stage_seconds.size(), 2u);
  EXPECT_EQ(run.stage_seconds[1], (std::pair<std::string, double>{"INITIALIZE_ROBOT", 1.0}));
  EXPECT_EQ(run.completed, Stage::InitializeRobot);
}

TEST(DemoRunTest, ACupRecoveryAddsTheFailedStageTimeToTheRound) {
  DemoRun run;
  run.enter(Stage::RefineCup, t0);
  run.record_success(t0 + 1s);
  run.enter(Stage::RefineCup, t0);
  run.add_round_time(t0 + 2s);
  EXPECT_EQ(run.round_stage_seconds.at("REFINE_CUP"), 3.0);
}

TEST(DemoRunTest, FinishRoundCountsItAndClosesItsTimes) {
  DemoRun run;
  run.rounds = 1;
  run.total_rounds = 2;
  run.cell_seconds = 1;
  run.round_stage_seconds = {{"PICK_DYNAMIXEL", 1.0}, {"HANDOVER", 2.0}, {"REFINE_CUP", 4.0}};
  const auto round = run.finish_round();
  EXPECT_EQ(round.number, 3);
  EXPECT_EQ(round.seconds, 7.0);
  EXPECT_EQ(round.pick, 1.0);
  EXPECT_EQ(round.handover, 2.0);
  EXPECT_EQ(round.approach, 0.0); // Not run this round.
  EXPECT_EQ(round.refine, 4.0);
  EXPECT_EQ(run.rounds, 2);
  EXPECT_EQ(run.total_rounds, 3);
  EXPECT_EQ(run.cell_seconds, 8.0);
  EXPECT_TRUE(run.round_stage_seconds.empty());
}

TEST(DemoRunTest, AnEmptyBasketDropsTheRoundWithoutCountingIt) {
  DemoRun run;
  run.total_rounds = 2;
  run.round_stage_seconds = {{"HANDOVER", 9.0}};
  run.enter(Stage::PickDynamixel, t0);
  run.drop_round(t0 + 4s);
  EXPECT_EQ(run.total_rounds, 2);
  EXPECT_EQ(run.cell_seconds, 4.0); // The unfinished pick only.
  EXPECT_TRUE(run.round_stage_seconds.empty());
}

TEST(DemoRunTest, ANewCycleResetsOnlyThePerCycleRecords) {
  auto run = busy();
  run.start_cycle(t0);
  EXPECT_EQ(run.stage, Stage::PickDynamixel);
  EXPECT_EQ(run.stage_entered, t0);
  EXPECT_EQ(run.started, t0);
  EXPECT_EQ(run.rounds, 0);
  EXPECT_EQ(run.total_rounds, 0);
  EXPECT_FALSE(run.round_limit_hit);
  EXPECT_EQ(run.basket, BasketVerdict::Unknown);
  EXPECT_TRUE(run.round_stage_seconds.empty());
  EXPECT_EQ(run.cell_seconds, 0);
  EXPECT_EQ(run.cup_seconds, 0);
  EXPECT_TRUE(run.stage_seconds.empty());
  // The loop itself goes on.
  EXPECT_EQ(run.loop_started, t0 - 50s);
  EXPECT_EQ(run.cycles, 2);
  EXPECT_TRUE(run.loop);
  EXPECT_TRUE(run.stop_after_cycle);
  EXPECT_TRUE(run.pick_only);
  EXPECT_TRUE(run.initial_only);
  EXPECT_EQ(run.completed, Stage::RefineCup);
}

TEST(DemoRunTest, ConditionsCarryTheRunAndTheSettings) {
  auto run = busy();
  const auto c = run.conditions(6, 7, true);
  EXPECT_TRUE(c.initial_only && c.pick_only && c.loop && c.stop_after_cycle);
  EXPECT_EQ(c.rounds, 3);
  EXPECT_EQ(c.total_rounds, 4);
  EXPECT_EQ(c.cells_per_basket, 6);
  EXPECT_EQ(c.max_cell_rounds, 7);
  EXPECT_TRUE(c.place_return_gate);
  EXPECT_FALSE(run.conditions(6, 7, false).place_return_gate);
  EXPECT_FALSE(run.loop_continues()); // Stop after this cycle was asked.
  run.stop_after_cycle = false;
  EXPECT_TRUE(run.loop_continues());
}

TEST(DemoRunTest, FeedbackNamesTheRoundOnlyInsideAFullDemoRound) {
  DemoRun run;
  run.total_rounds = 2;
  run.stage = Stage::Handover;
  EXPECT_EQ(run.feedback_detail("x"), "Round 3: x");
  run.stage = Stage::PourCup;
  EXPECT_EQ(run.feedback_detail("x"), "x");
  run.stage = Stage::PickDynamixel;
  run.pick_only = true;
  EXPECT_EQ(run.feedback_detail("x"), "x");
  run.pick_only = false;
  run.initial_only = true;
  EXPECT_EQ(run.feedback_detail("x"), "x");
}
} // namespace
} // namespace demo_1f

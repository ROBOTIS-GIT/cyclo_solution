#include "demo_1f/tasks/demo_flow.hpp"
#include <gtest/gtest.h>
#include <set>
#include <vector>

namespace demo_1f {
namespace {
using Kind = DemoStep::Kind;

struct Row {
  const char * name;
  Stage succeeded;
  DemoConditions conditions;
  Kind kind;
  Stage stage;
};

DemoConditions base() {
  DemoConditions c;
  c.max_cell_rounds = 5;
  return c;
}
template <class Change>
DemoConditions with(Change change) {
  auto c = base();
  change(c);
  return c;
}

// Each row is one branch of TaskManager::enter_next_stage() before Phase 3.
const std::vector<Row> & rows() {
  static const std::vector<Row> table{
      {"initial: start", Stage::InitializeRobot, base(), Kind::Continue, Stage::PickDynamixel},
      {"initial: loop", Stage::InitializeRobot, with([](auto & c) { c.loop = true; }),
          Kind::Continue, Stage::PickDynamixel},
      {"initial: initial only ends there", Stage::InitializeRobot,
          with([](auto & c) { c.initial_only = true; }), Kind::InitialDone,
          Stage::InitializeRobot},
      {"pick: start", Stage::PickDynamixel, base(), Kind::Continue, Stage::Handover},
      {"pick: pick only ends with the HANDOVER checkpoint", Stage::PickDynamixel,
          with([](auto & c) { c.pick_only = true; }), Kind::PickDone, Stage::Handover},
      {"handover", Stage::Handover, base(), Kind::Continue, Stage::ApproachCup},
      {"handover: loop", Stage::Handover, with([](auto & c) { c.loop = true; }),
          Kind::Continue, Stage::ApproachCup},
      {"approach", Stage::ApproachCup, base(), Kind::Continue, Stage::RefineCup},
      {"refine: basket check at the next pick", Stage::RefineCup,
          with([](auto & c) { c.rounds = c.total_rounds = 1; }), Kind::Continue,
          Stage::PickDynamixel},
      {"refine: round limit reached", Stage::RefineCup,
          with([](auto & c) { c.rounds = c.total_rounds = 5; }), Kind::RoundLimit,
          Stage::PickDynamixel},
      {"refine: past the round limit", Stage::RefineCup,
          with([](auto & c) { c.rounds = c.total_rounds = 6; }), Kind::RoundLimit,
          Stage::PickDynamixel},
      {"refine: the limit counts rounds since the resume, not the cycle", Stage::RefineCup,
          with([](auto & c) { c.rounds = 1; c.total_rounds = 6; }), Kind::Continue,
          Stage::PickDynamixel},
      {"refine: counted cells not yet done", Stage::RefineCup,
          with([](auto & c) { c.cells_per_basket = 3; c.rounds = c.total_rounds = 2; }),
          Kind::Continue, Stage::PickDynamixel},
      {"refine: counted cells done", Stage::RefineCup,
          with([](auto & c) { c.cells_per_basket = 3; c.rounds = c.total_rounds = 3; }),
          Kind::Continue, Stage::PickCup},
      {"refine: counted cells past", Stage::RefineCup,
          with([](auto & c) { c.cells_per_basket = 3; c.rounds = c.total_rounds = 4; }),
          Kind::Continue, Stage::PickCup},
      {"refine: counted cells win over the round limit", Stage::RefineCup,
          with([](auto & c) { c.cells_per_basket = 5; c.rounds = c.total_rounds = 5; }),
          Kind::Continue, Stage::PickCup},
      {"refine: counted cells count the cycle", Stage::RefineCup,
          with([](auto & c) { c.cells_per_basket = 3; c.rounds = 1; c.total_rounds = 3; }),
          Kind::Continue, Stage::PickCup},
      {"refine: round limit before the counted cells", Stage::RefineCup,
          with([](auto & c) { c.cells_per_basket = 8; c.rounds = c.total_rounds = 5; }),
          Kind::RoundLimit, Stage::PickDynamixel},
      {"cup pick", Stage::PickCup, base(), Kind::Continue, Stage::HandoverCup},
      {"cup handover", Stage::HandoverCup, base(), Kind::Continue, Stage::PourCup},
      {"pour", Stage::PourCup, base(), Kind::Continue, Stage::HandoverCupBack},
      {"cup handover back", Stage::HandoverCupBack, base(), Kind::Continue, Stage::PlaceCup},
      {"place: no loop", Stage::PlaceCup, base(), Kind::Continue, Stage::ReturnInitial},
      {"place: loop without the gate", Stage::PlaceCup, with([](auto & c) { c.loop = true; }),
          Kind::Continue, Stage::ReturnInitial},
      {"place: loop with the gate", Stage::PlaceCup,
          with([](auto & c) { c.loop = true; c.place_return_gate = true; }), Kind::Continue,
          Stage::PickDynamixel},
      {"place: stop after the cycle", Stage::PlaceCup,
          with([](auto & c) { c.loop = c.stop_after_cycle = true; }), Kind::Continue,
          Stage::ReturnInitial},
      {"return: start completes", Stage::ReturnInitial, base(), Kind::Completed,
          Stage::ReturnInitial},
      {"return: loop starts the next cycle", Stage::ReturnInitial,
          with([](auto & c) { c.loop = true; }), Kind::NextCycle, Stage::PickDynamixel},
      {"return: loop stopped after the cycle", Stage::ReturnInitial,
          with([](auto & c) { c.loop = c.stop_after_cycle = true; }), Kind::Completed,
          Stage::ReturnInitial},
      {"return: stop request without a loop", Stage::ReturnInitial,
          with([](auto & c) { c.stop_after_cycle = true; }), Kind::Completed,
          Stage::ReturnInitial},
      {"no stage", Stage::None, base(), Kind::Completed, Stage::None},
  };
  return table;
}

TEST(DemoFlowTest, EachRowGivesItsNextStageOrEnd) {
  for (const auto & row : rows()) {
    const auto step = next_demo_step(row.succeeded, row.conditions);
    EXPECT_EQ(step.kind, row.kind) << row.name;
    EXPECT_EQ(step.stage, row.stage) << row.name;
  }
}

TEST(DemoFlowTest, EveryStageHasARow) {
  std::set<Stage> covered;
  for (const auto & row : rows()) covered.insert(row.succeeded);
  for (const auto stage : kStages) EXPECT_TRUE(covered.count(stage)) << to_string(stage);
}

// Conditions that do not belong to a stage never change its step.
TEST(DemoFlowTest, OnlyTheStageOwnConditionsMatter) {
  const auto noisy = with([](auto & c) {
    c.pick_only = c.initial_only = false;
    c.rounds = c.total_rounds = 9;
    c.cells_per_basket = 1;
    c.place_return_gate = true;
  });
  for (const auto stage : {Stage::Handover, Stage::ApproachCup, Stage::PickCup,
           Stage::HandoverCup, Stage::PourCup, Stage::HandoverCupBack}) {
    const auto plain = next_demo_step(stage, base());
    const auto step = next_demo_step(stage, noisy);
    EXPECT_EQ(step.kind, plain.kind) << to_string(stage);
    EXPECT_EQ(step.stage, plain.stage) << to_string(stage);
  }
}

// The names cross ROS, demo.yaml head_poses and the logs.
TEST(DemoStageTest, NamesAreTheOldStageStrings) {
  const std::vector<std::pair<Stage, std::string>> names{{Stage::None, ""},
      {Stage::InitializeRobot, "INITIALIZE_ROBOT"}, {Stage::PickDynamixel, "PICK_DYNAMIXEL"},
      {Stage::Handover, "HANDOVER"}, {Stage::ApproachCup, "APPROACH_CUP"},
      {Stage::RefineCup, "REFINE_CUP"}, {Stage::PickCup, "PICK_CUP"},
      {Stage::HandoverCup, "HANDOVER_CUP"}, {Stage::PourCup, "POUR_CUP"},
      {Stage::HandoverCupBack, "HANDOVER_CUP_BACK"}, {Stage::PlaceCup, "PLACE_CUP"},
      {Stage::ReturnInitial, "RETURN_INITIAL"}};
  ASSERT_EQ(names.size(), kStages.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    EXPECT_EQ(kStages[i], names[i].first);
    EXPECT_EQ(to_string(names[i].first), names[i].second);
  }
}

TEST(DemoStageTest, CellAndCupStagesAreTheOldGroups) {
  for (const auto stage : kStages) {
    const auto & name = to_string(stage);
    EXPECT_EQ(is_cell_stage(stage), name == "PICK_DYNAMIXEL" || name == "HANDOVER" ||
        name == "APPROACH_CUP" || name == "REFINE_CUP") << name;
    EXPECT_EQ(is_cup_stage(stage), name == "PICK_CUP" || name == "HANDOVER_CUP" ||
        name == "POUR_CUP" || name == "HANDOVER_CUP_BACK" || name == "PLACE_CUP") << name;
  }
}
} // namespace
} // namespace demo_1f

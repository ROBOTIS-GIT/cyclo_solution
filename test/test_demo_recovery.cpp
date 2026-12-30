#include "demo_1f/tasks/recovery/demo_recovery.hpp"
#include <gtest/gtest.h>
#include <vector>

namespace demo_1f {
namespace {
struct EndRow {
  const char * name;
  StageEnd end;
  StageEndAction action;
};
template <class Change>
StageEnd ended(Stage stage, bool success, Change change) {
  StageEnd end;
  end.stage = stage;
  end.success = success;
  change(end);
  return end;
}

// The priority table (docs/task_manager_refactoring.md, Phase 6), rows 1-4, and their overlaps.
TEST(DemoRecoveryTest, StageEndFollowsThePriorityTable) {
  using Action = StageEndAction;
  const auto pick = Stage::PickDynamixel;
  const std::vector<EndRow> rows{
      {"success", ended(pick, true, [](auto &) {}), Action::NextStage},
      {"1: empty grasp", ended(pick, true, [](auto & e) { e.empty_grasp = true; }),
          Action::PickAgain},
      {"1+2: empty grasp, side failure", ended(pick, true, [](auto & e) {
         e.empty_grasp = e.side_failed = true; }), Action::EndForSide},
      {"1+2: empty grasp, side failure before motion", ended(pick, true, [](auto & e) {
         e.empty_grasp = e.side_failed = e.side_before_motion = true; }), Action::EndForSide},
      {"1+3: empty grasp, cancel", ended(pick, true, [](auto & e) {
         e.empty_grasp = e.cancelled = true; }), Action::Stop},
      {"1+2+3: empty grasp, side failure, cancel", ended(pick, true, [](auto & e) {
         e.empty_grasp = e.side_failed = e.cancelled = true; }), Action::Stop},
      {"2: side failure, stage succeeded", ended(Stage::RefineCup, true, [](auto & e) {
         e.side_failed = true; }), Action::EndForSide},
      {"2: side failure, stage failed", ended(Stage::RefineCup, false, [](auto & e) {
         e.side_failed = true; }), Action::EndForSide},
      {"2: before motion at APPROACH_CUP", ended(Stage::ApproachCup, false, [](auto & e) {
         e.side_failed = e.side_before_motion = true; }), Action::SideFailsStage},
      {"2: before motion, APPROACH_CUP succeeded", ended(Stage::ApproachCup, true, [](auto & e) {
         e.side_failed = e.side_before_motion = true; }), Action::SideFailsStage},
      {"2: after motion at APPROACH_CUP", ended(Stage::ApproachCup, false, [](auto & e) {
         e.side_failed = true; }), Action::EndForSide},
      {"2: before motion elsewhere", ended(Stage::RefineCup, false, [](auto & e) {
         e.side_failed = e.side_before_motion = true; }), Action::EndForSide},
      {"2+3: side failure, cancel", ended(Stage::RefineCup, false, [](auto & e) {
         e.side_failed = e.cancelled = true; }), Action::Stop},
      {"2+3: before motion at APPROACH_CUP, cancel", ended(Stage::ApproachCup, false,
         [](auto & e) { e.side_failed = e.side_before_motion = e.cancelled = true; }),
          Action::Stop},
      {"2+4: side failure, empty basket", ended(pick, false, [](auto & e) {
         e.side_failed = e.basket_empty = true; }), Action::EndForSide},
      {"3: cancel, stage succeeded", ended(Stage::PourCup, true, [](auto & e) {
         e.cancelled = true; }), Action::Stop},
      {"3: cancel, stage failed", ended(Stage::PourCup, false, [](auto & e) {
         e.cancelled = true; }), Action::Stop},
      {"3+4: cancel, empty basket", ended(pick, false, [](auto & e) {
         e.cancelled = e.basket_empty = true; }), Action::Stop},
      {"4: empty basket", ended(pick, false, [](auto & e) { e.basket_empty = true; }),
          Action::CheckBasket},
      {"5-9: stage failure", ended(Stage::PourCup, false, [](auto &) {}), Action::StageFailure},
  };
  for (const auto & row : rows) EXPECT_EQ(decide_stage_end(row.end), row.action) << row.name;
}

// decide_stage_end() never sees the stage's code: a side failure hides an unconfirmed stop, so the
// demo ends with SIDE_ARM_FAILED and latches nothing (the known limit of Phase 6a).
TEST(DemoRecoveryTest, ASideFailureWinsOverTheStagesUnconfirmedStop) {
  StageFailure own;
  own.stage = Stage::Handover;
  own.code = "STOP_UNCONFIRMED";
  auto end = ended(own.stage, false, [](auto &) {});
  ASSERT_EQ(decide_stage_end(end), StageEndAction::StageFailure); // Alone: row 5.
  EXPECT_EQ(decide_stage_failure(own), FailureAction::End);
  end.side_failed = true;
  EXPECT_EQ(decide_stage_end(end), StageEndAction::EndForSide);
}

struct FailureRow {
  const char * name;
  StageFailure failure;
  FailureAction action;
};
template <class Change>
StageFailure failed(Stage stage, const char * code, bool retryable, Change change) {
  StageFailure failure;
  failure.stage = stage;
  failure.code = code;
  failure.retryable = retryable;
  failure.max_retries = failure.recovery_limit = 2;
  failure.side_port = true;
  change(failure);
  return failure;
}

// Rows 5-9 of the same table.
TEST(DemoRecoveryTest, StageFailureFollowsThePriorityTable) {
  using Action = FailureAction;
  const auto same = [](auto &) {};
  const auto blocked = [](auto & f) { f.blocked = true; };
  const auto retried = [](auto & f) { f.retries = 2; };
  const auto recovered = [](auto & f) { f.recoveries = 2; };
  const std::vector<FailureRow> rows{
      {"5: stop unconfirmed", failed(Stage::Handover, "STOP_UNCONFIRMED", false, same),
          Action::End},
      {"5+6: stop unconfirmed reported as retryable",
          failed(Stage::PickDynamixel, "STOP_UNCONFIRMED", true, same), Action::End},
      {"5+6: scene unconfirmed reported as retryable",
          failed(Stage::ApproachCup, "SCENE_UNCONFIRMED", true, same), Action::End},
      {"6: first retry", failed(Stage::ApproachCup, "CUP_NOT_FOUND", true, same), Action::Retry},
      {"6: last retry", failed(Stage::ApproachCup, "CUP_NOT_FOUND", true,
         [](auto & f) { f.retries = 1; }), Action::Retry},
      {"6: retries used up", failed(Stage::ApproachCup, "CUP_NOT_FOUND", true, retried),
          Action::OperatorWait},
      {"6: no retries configured", failed(Stage::ApproachCup, "CUP_NOT_FOUND", true,
         [](auto & f) { f.max_retries = 0; }), Action::OperatorWait},
      {"6: basket not seen", failed(Stage::PickDynamixel, "BASKET_UNKNOWN", true, same),
          Action::Retry},
      {"6: blocked", failed(Stage::ApproachCup, "CUP_NOT_FOUND", true, blocked), Action::End},
      {"7: cup moved", failed(Stage::RefineCup, "CUP_MOVED", false, same), Action::CupRecovery},
      {"7: cup view failed", failed(Stage::ApproachCup, "CUP_VIEW_FAILED", false, same),
          Action::CupRecovery},
      {"7: retries of the stage do not count", failed(Stage::RefineCup, "CUP_MOVED", false, retried),
          Action::CupRecovery},
      {"7: last recovery", failed(Stage::RefineCup, "CUP_MOVED", false,
         [](auto & f) { f.recoveries = 1; }), Action::CupRecovery},
      {"7: recoveries used up", failed(Stage::RefineCup, "CUP_MOVED", false, recovered),
          Action::OperatorWait},
      {"7: view recoveries used up", failed(Stage::ApproachCup, "CUP_VIEW_FAILED", false, recovered),
          Action::OperatorWait},
      {"7: recovery off", failed(Stage::RefineCup, "CUP_MOVED", false,
         [](auto & f) { f.recovery_limit = 0; }), Action::OperatorWait},
      {"7: no side port", failed(Stage::RefineCup, "CUP_MOVED", false,
         [](auto & f) { f.side_port = false; }), Action::OperatorWait},
      {"7: blocked", failed(Stage::RefineCup, "CUP_MOVED", false, blocked), Action::End},
      {"8: cup grasp empty", failed(Stage::PickCup, "CUP_GRASP_EMPTY", false, same),
          Action::OperatorWait},
      {"8: blocked", failed(Stage::PickCup, "CUP_GRASP_EMPTY", false, blocked), Action::End},
      {"9: anything else", failed(Stage::PourCup, "EXECUTION_FAILED", false, same), Action::End},
      {"9: the code of another stage", failed(Stage::PourCup, "CUP_MOVED", false, same),
          Action::End},
  };
  for (const auto & row : rows) EXPECT_EQ(decide_stage_failure(row.failure), row.action) << row.name;
}

// The operator message counts the recoveries only for CUP_MOVED.
TEST(DemoRecoveryTest, OnlyAMovedCupReportsItsUsedRecoveries) {
  EXPECT_TRUE(demo_recoveries_used_up("REFINE_CUP", "CUP_MOVED", 2, 2));
  EXPECT_FALSE(demo_recoveries_used_up("REFINE_CUP", "CUP_MOVED", 1, 2));
  EXPECT_FALSE(demo_recoveries_used_up("REFINE_CUP", "CUP_MOVED", 0, 0)); // Recovery off.
  EXPECT_FALSE(demo_recoveries_used_up("APPROACH_CUP", "CUP_VIEW_FAILED", 2, 2));
}

TEST(DemoRecoveryTest, CellRecoveryTriggersOnlyAfterRetriesOnClusterBlocked) {
  using Action = FailureAction;
  auto cluster_failure = [](int retries, int used, int limit, bool blocked = false) {
    StageFailure f;
    f.stage = Stage::PickDynamixel;
    f.code = "PICK_CLUSTER_BLOCKED";
    f.retryable = true;
    f.blocked = blocked;
    f.retries = retries;
    f.max_retries = 2;
    f.cell_recoveries = used;
    f.cell_recovery_limit = limit;
    return f;
  };
  // Normal stage retries run first before any separation motion.
  EXPECT_EQ(decide_stage_failure(cluster_failure(0, 0, 1)), Action::Retry);
  EXPECT_EQ(decide_stage_failure(cluster_failure(1, 0, 1)), Action::Retry);
  // Once retries are exhausted and limit allows, trigger CellRecovery.
  EXPECT_EQ(decide_stage_failure(cluster_failure(2, 0, 1)), Action::CellRecovery);
  // Already used in this round -> OperatorWait (never push twice when limit is 1).
  EXPECT_EQ(decide_stage_failure(cluster_failure(2, 1, 1)), Action::OperatorWait);
  // Disabled (limit 0) -> OperatorWait.
  EXPECT_EQ(decide_stage_failure(cluster_failure(2, 0, 0)), Action::OperatorWait);
  // Unlimited (-1) keeps trying after any number of prior recoveries.
  EXPECT_EQ(decide_stage_failure(cluster_failure(2, 0, -1)), Action::CellRecovery);
  EXPECT_EQ(decide_stage_failure(cluster_failure(2, 5, -1)), Action::CellRecovery);
  // Blocked / faulted -> End even when unlimited.
  EXPECT_EQ(decide_stage_failure(cluster_failure(2, 0, 1, true)), Action::End);
  EXPECT_EQ(decide_stage_failure(cluster_failure(2, 0, -1, true)), Action::End);
  // Generic PICK_PLAN_FAILED does NOT trigger CellRecovery.
  auto generic = cluster_failure(2, 0, -1);
  generic.code = "PICK_PLAN_FAILED";
  EXPECT_EQ(decide_stage_failure(generic), Action::OperatorWait);
  EXPECT_TRUE(cell_recovery_config_error(-1).empty());
  EXPECT_TRUE(cell_recovery_config_error(0).empty());
  EXPECT_TRUE(cell_recovery_config_error(1).empty());
  EXPECT_FALSE(cell_recovery_config_error(-2).empty());
}
} // namespace
} // namespace demo_1f

#pragma once
#include "demo_1f/tasks/demo_stage.hpp"
#include <cmath>
#include <string>

namespace demo_1f {
// Retry only before irreversible stages. Execution failures need operator inspection.
inline bool demo_can_retry(const std::string & stage, const std::string & code) {
  if (stage == "INITIALIZE_ROBOT") return code == "SCENE_UNAVAILABLE";
  if (stage == "APPROACH_CUP") {
    // SIDE_BEFORE_MOTION: the other arm's return failed before sending anything.
    // RECOVERY_APPROACH_FAILED is never retried: the same PTP would fail again.
    return code == "CUP_NOT_FOUND" || code == "CUP_CHANGED" || code == "SCENE_UNAVAILABLE" ||
           code == "SIDE_BEFORE_MOTION";
  }
  if (stage == "REFINE_CUP") {
    return code == "WRIST_NOT_READY" || code == "WRIST_INPUT_MISSING" ||
           code == "RIM_NOT_CONFIRMED";
  }
  if (stage == "PICK_CUP") return code == "CUP_NOT_FOUND"; // Before any arm motion.
  return false;
}

// Already retried inside the stage, or the cup moved with the cell still held:
// wait for the operator (resume), no stage retry.
inline bool demo_operator_only(const std::string & stage, const std::string & code) {
  return (stage == "PICK_CUP" && code == "CUP_GRASP_EMPTY") ||
         (stage == "REFINE_CUP" && code == "CUP_MOVED") ||
         (stage == "APPROACH_CUP" && code == "CUP_VIEW_FAILED");
}

// Recovery approach: left arm (still holding the cell) to left_return's via first.
// Left-arm joint steps only; checked at startup when approach.cup_moved_recoveries > 0.
constexpr const char * kCupRecoverVia = "left_recover_via";

// CUP_MOVED (release check) or CUP_VIEW_FAILED (cup view found no usable cup) with recoveries
// left: left arm home holding the cell, new cup, APPROACH_CUP again (without the view).
inline bool demo_cup_recovery(
    const std::string & stage, const std::string & code, int used, int limit) {
  const bool lost = (stage == "REFINE_CUP" && code == "CUP_MOVED") ||
                    (stage == "APPROACH_CUP" && code == "CUP_VIEW_FAILED");
  return lost && used < limit;
}

// PICK_CLUSTER_BLOCKED after stage retries are used up: push one exposed edge cell to open grasp
// space, return to observe, and resume PICK_DYNAMIXEL in the same round.
// limit < 0 means unlimited attempts; 0 disables cell recovery.
inline bool demo_cell_recovery(
    const std::string & stage, const std::string & code, int used, int limit) {
  return stage == "PICK_DYNAMIXEL" && code == "PICK_CLUSTER_BLOCKED" &&
         (limit < 0 || used < limit);
}

// CUP_MOVED again after the last recovery of the round: the operator message counts them.
inline bool demo_recoveries_used_up(
    const std::string & stage, const std::string & code, int used, int limit) {
  return stage == "REFINE_CUP" && code == "CUP_MOVED" && limit > 0 && used >= limit;
}

// The arms or the planning scene may not be where the demo believes: latched as a fault.
inline bool demo_stop_unconfirmed(const std::string & code) {
  return code == "STOP_UNCONFIRMED" || code == "SCENE_UNCONFIRMED";
}

// What a finished stage leads to. The order in decide_stage_end() is the priority.
struct StageEnd {
  Stage stage{Stage::None};
  bool success{false};
  bool cancelled{false};          // Operator, shutdown, pick timeout or a latched fault.
  bool side_failed{false};        // The other arm's return failed meanwhile.
  bool side_before_motion{false}; // That return had not moved yet.
  bool empty_grasp{false};        // The pick succeeded but its grasp check found nothing.
  bool basket_empty{false};       // The pick stopped before motion: no object in the basket.
};
enum class StageEndAction {
  Stop,           // Cancelled: also over a side failure.
  SideFailsStage, // Before motion at APPROACH_CUP: decide_stage_failure() with the side's code.
  EndForSide,     // No resume. Known limit: hides an unconfirmed stop of the stage itself.
  PickAgain,      // Empty grasp.
  NextStage,
  CheckBasket,
  StageFailure,   // decide_stage_failure() with the stage's code.
};
inline StageEndAction decide_stage_end(const StageEnd & end) {
  if (end.cancelled) return StageEndAction::Stop;
  if (end.side_failed) {
    return end.side_before_motion && end.stage == Stage::ApproachCup ?
        StageEndAction::SideFailsStage : StageEndAction::EndForSide;
  }
  if (end.success) return end.empty_grasp ? StageEndAction::PickAgain : StageEndAction::NextStage;
  return end.basket_empty ? StageEndAction::CheckBasket : StageEndAction::StageFailure;
}

struct StageFailure {
  Stage stage{Stage::None};
  std::string code;
  bool retryable{false}; // As the pick backend or demo_can_retry() reports it.
  bool blocked{false};   // Cancelled, a latched fault or a cup module without a confirmed stop.
  int retries{0}, max_retries{0};
  bool side_port{false}; // The cup recovery needs the left return.
  int recoveries{0}, recovery_limit{0};
  int cell_recoveries{0}, cell_recovery_limit{0};
};
enum class FailureAction {
  Retry,        // The same stage after demo.retry_delay.
  CupRecovery,  // Left arm home holding the cell, new cup, APPROACH_CUP again.
  CellRecovery, // Closed-finger eccentric diagonal push, return to observe, pick again.
  OperatorWait, // The demo ends; resume continues at this stage.
  End,          // The demo ends without resume.
};
inline FailureAction decide_stage_failure(const StageFailure & failure) {
  const auto & stage = to_string(failure.stage);
  const bool operator_only = demo_operator_only(stage, failure.code);
  if (failure.blocked || demo_stop_unconfirmed(failure.code) ||
      !(failure.retryable || operator_only)) return FailureAction::End;
  if (!operator_only && failure.retries < failure.max_retries) return FailureAction::Retry;
  if (failure.side_port && demo_cup_recovery(stage, failure.code, failure.recoveries,
          failure.recovery_limit)) return FailureAction::CupRecovery;
  if (demo_cell_recovery(stage, failure.code, failure.cell_recoveries,
          failure.cell_recovery_limit)) return FailureAction::CellRecovery;
  return FailureAction::OperatorWait;
}

// Empty when approach.cup_moved_recoveries and approach.cup_recover_timeout are valid.
inline std::string cup_recovery_config_error(int recoveries, double timeout) {
  if (recoveries < 0 || recoveries > 5) return "approach.cup_moved_recoveries must be 0..5";
  if (!std::isfinite(timeout) || timeout <= 0 || timeout > 30) {
    return "approach.cup_recover_timeout must be in (0, 30] s";
  }
  return {};
}

// Empty when demo.cell_recovery_limit is valid (-1 = unlimited, 0 = off, >0 = max per round).
inline std::string cell_recovery_config_error(int recoveries) {
  if (recoveries < -1) return "demo.cell_recovery_limit must be >= -1 (-1 = unlimited, 0 = off)";
  return {};
}
} // namespace demo_1f

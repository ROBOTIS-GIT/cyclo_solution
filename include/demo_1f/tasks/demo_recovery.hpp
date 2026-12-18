#pragma once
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

// Empty when approach.cup_moved_recoveries and approach.cup_recover_timeout are valid.
inline std::string cup_recovery_config_error(int recoveries, double timeout) {
  if (recoveries < 0 || recoveries > 5) return "approach.cup_moved_recoveries must be 0..5";
  if (!std::isfinite(timeout) || timeout <= 0 || timeout > 30) {
    return "approach.cup_recover_timeout must be in (0, 30] s";
  }
  return {};
}
} // namespace demo_1f

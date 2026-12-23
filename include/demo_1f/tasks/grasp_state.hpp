#pragma once
#include <optional>

namespace demo_1f {
enum class GraspState { Held, Empty, Unknown };

struct GraspLimits {
  double empty_angle{0.96}; // rad: closed this far = nothing between the fingers
  double min_near{0.5};     // Share of the wrist depth roi a held object fills.
};

// angle: gripper joint after closing; near: check_grasp share. Missing = not measured.
inline GraspState judge_grasp(const std::optional<double> & angle,
    const std::optional<double> & near, const GraspLimits & limits) {
  if (!angle) return GraspState::Unknown;
  if (*angle >= limits.empty_angle) return GraspState::Empty; // Closed fingertips also look near.
  if (!near) return GraspState::Unknown;
  return *near < limits.min_near ? GraspState::Empty : GraspState::Held; // Not near: a folded finger.
}

inline const char * grasp_state_name(GraspState state) {
  return state == GraspState::Held ? "HELD" : state == GraspState::Empty ? "EMPTY" : "UNKNOWN";
}
} // namespace demo_1f

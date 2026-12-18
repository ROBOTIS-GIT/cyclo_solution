#pragma once

namespace demo_1f {
// A measured joint value this far past its URDF bound is treated as at the bound (rad, or m
// for prismatic joints). Home poses put arm joint2 exactly on its bound (0.0), so a resting
// motor reads a little past it (1.2e-5 rad stalled a left open-gripper path).
// Only measured start values are snapped, fresh for every path, so nothing accumulates.
// Must not exceed continuous_start_tolerance (0.01): the executor rejects a path whose first
// point differs from the measured start by more.
inline constexpr double kMeasuredBoundTolerance = 0.01;
} // namespace demo_1f

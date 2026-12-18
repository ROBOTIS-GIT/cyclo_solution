#pragma once

#include <moveit/planning_interface/planning_request_adapter.hpp>

namespace demo_1f {
// Snap planning start values within kMeasuredBoundTolerance past a bound onto it (Gazebo
// roundoff, a resting motor on a home-pose bound); never change robot limits.
class SnapStartStateBounds : public planning_interface::PlanningRequestAdapter {
public:
  std::string getDescription() const override {
    return "SnapStartStateBounds";
  }

  moveit::core::MoveItErrorCode adapt(const planning_scene::PlanningSceneConstPtr & scene,
      planning_interface::MotionPlanRequest & request) const override;
};
} // namespace demo_1f

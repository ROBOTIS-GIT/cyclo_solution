#pragma once
#include <array>
#include <string>

namespace demo_1f {
// Demo stages. Their names cross ROS (RunDemo feedback.stage, result.last_completed_stage,
// ~/status), demo.yaml head_poses keys and the logs: to_string must keep them byte for byte.
enum class Stage {
  None, // No demo stage yet: an empty name.
  InitializeRobot,
  PickDynamixel,
  Handover,
  ApproachCup,
  RefineCup,
  PickCup,
  HandoverCup,
  PourCup,
  HandoverCupBack,
  PlaceCup,
  ReturnInitial,
};

inline constexpr std::array<Stage, 12> kStages{Stage::None, Stage::InitializeRobot,
    Stage::PickDynamixel, Stage::Handover, Stage::ApproachCup, Stage::RefineCup, Stage::PickCup,
    Stage::HandoverCup, Stage::PourCup, Stage::HandoverCupBack, Stage::PlaceCup,
    Stage::ReturnInitial};

inline const std::string & to_string(Stage stage) {
  static const std::array<std::string, kStages.size()> names{"", "INITIALIZE_ROBOT",
      "PICK_DYNAMIXEL", "HANDOVER", "APPROACH_CUP", "REFINE_CUP", "PICK_CUP", "HANDOVER_CUP",
      "POUR_CUP", "HANDOVER_CUP_BACK", "PLACE_CUP", "RETURN_INITIAL"};
  return names[static_cast<std::size_t>(stage)];
}

// A cell round: pick a cell, hand it over, put it in the cup.
inline bool is_cell_stage(Stage stage) {
  return stage == Stage::PickDynamixel || stage == Stage::Handover ||
         stage == Stage::ApproachCup || stage == Stage::RefineCup;
}

inline bool is_cup_stage(Stage stage) {
  return stage == Stage::PickCup || stage == Stage::HandoverCup || stage == Stage::PourCup ||
         stage == Stage::HandoverCupBack || stage == Stage::PlaceCup;
}
} // namespace demo_1f

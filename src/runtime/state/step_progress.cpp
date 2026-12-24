#include "demo_1f/runtime/state/step_progress.hpp"
#include <algorithm>
#include <map>
#include <utility>

namespace demo_1f {
namespace {
// Only group phases that describe the same operator-visible step. The order
// describes the diagram, not a schedule or a robot command.
using Names = std::vector<std::string>;
const Names initial{"open_left", "open_right", "observe_robot"};
const Names fill{"find_cup", "move_to_observe", "find_rim", "correct_center", "release_cell"};
const std::map<std::string, Names> layouts{
    {"INITIALIZE_ROBOT", initial},
    {"RETURN_INITIAL", initial},
    {"PICK_DYNAMIXEL", {"detect_cell", "plan_pick", "open", "approach_cell", "close", "lift"}},
    {"HANDOVER", {"face_each_other", "open_approach", "receiver_close", "giver_release", "retreat_together"}},
    {"APPROACH_CUP", {"find_cup", "move_to_observe"}},
    {"REFINE_CUP", {"find_rim", "correct_center", "release_cell"}},
    {"PICK_CUP", {"pick_open", "observe_cup", "approach_grasp", "grasp_cup", "lift_cup"}},
    {"HANDOVER_CUP", {"cup_ready", "approach_right", "close_right", "release_left", "withdraw"}},
    {"POUR_CUP", {"pour_above", "pour_tilt", "pour_sweep", "pour_hold", "pour_shake", "pour_return"}},
    {"HANDOVER_CUP_BACK", {"receiver_open", "approach_left", "close_left", "release_right", "withdraw"}},
    {"PLACE_CUP", {"place_carry", "place_lower", "place_open", "place_retreat"}},
};
const Names insert{"CUP_HANDOVER_CONTINUOUS", "CUP_CONTACT_SCENE", "CUP_HANDOVER_GRASP",
    "cup_insert", "cup_insert_joint"};
const Names grasp{"receiver_close", "CUP_DETACH", "CUP_ATTACH"};
const Names release{"CUP_HANDOVER_RELEASE", "giver_release"};
const std::map<std::string, Names> aliases{
    {"detect_cell", {"PICK_OBSERVATION_POSE", "PICK_OBSERVE", "PICK_RESELECT"}},
    {"plan_pick", {"PICK_PLAN", "PICK_HOLD"}},
    {"open", {"OPEN"}}, {"close", {"CLOSE"}}, {"lift", {"LIFT"}},
    {"approach_cell", {"APPROACH"}},
    {"retreat_together", {"left_retreat", "right_retreat"}},
    {"find_cup", {"FIND_CUP", "MOVE_TO_CUP_VIEW", "VIEW_CUP"}},
    // PREPARE_SCENE also runs before the cup view. Keep the current step
    // through scene updates until the arm actually starts moving to observe.
    {"move_to_observe", {"MOVE_TO_OBSERVE", "OBSERVATION_READY"}},
    {"find_rim", {"FIND_WRIST_RIM", "TILT_TO_OBSERVE", "CHECK_CUP_RIM"}},
    {"correct_center", {"PREPARE_REFINED_SCENE", "CORRECT_TO_CUP_CENTER"}},
    {"release_cell", {"OPEN_GRIPPER", "RELEASE_COMPLETE"}},
    {"pick_open", {"PICK_OPEN"}},
    {"observe_cup", {"PICK_OBSERVE", "PICK_SCENE"}},
    {"approach_grasp", {"PICK_CONTINUOUS_SCENE", "PICK_CONTINUOUS", "PICK_STEP_SCENE",
        "PICK_CLEAR", "PICK_PREGRASP", "PICK_LOWER", "PICK_CONTACT_SCENE", "PICK_INSERT"}},
    {"grasp_cup", {"PICK_CLOSE", "PICK_ATTACH"}},
    {"lift_cup", {"PICK_LIFT", "PICK_HANDOVER_SCENE", "PICK_TO_HANDOVER", "PICK_HANDOVER_REVOKE"}},
    {"cup_ready", {"CUP_HANDOVER_TRANSFER", "CUP_CONTINUOUS_SCENE", "CUP_CONTACT_REVOKE_SCENE"}},
    {"receiver_open", {"CUP_HANDOVER_TRANSFER"}},
    {"approach_right", insert}, {"approach_left", insert},
    {"close_right", grasp}, {"close_left", grasp},
    {"release_left", release}, {"release_right", release},
    {"withdraw", {"cup_retreat", "cup_exit", "cup_clear", "CUP_WAIT_RIGHT_EXIT", "giver_via", "giver_home"}},
    {"pour_tilt", {"pour_lower"}}, {"pour_sweep", {"pour_sweep_mid"}},
    {"pour_return", {"pour_rise", "pour_lift_mid", "pour_lift", "pour_return_line"}},
    {"place_carry", {"PLACE_CARRY"}}, {"place_lower", {"PLACE_LOWER"}},
    {"place_open", {"PLACE_OPEN", "PLACE_DETACH"}}, {"place_retreat", {"PLACE_RETREAT", "PLACE_CLEAR"}},
};
} // namespace

StepProgress::StepProgress(std::string stage, Entry entry)
    : stage_(std::move(stage)), inserted_(entry == Entry::AfterInsert) {
  const auto layout = layouts.find(stage_);
  if (layout == layouts.end()) return;
  const bool combined = entry != Entry::Standalone &&
      (stage_ == "APPROACH_CUP" || stage_ == "REFINE_CUP");
  for (const auto & name : combined ? fill : layout->second) {
    auto & step = steps_.emplace_back();
    step.name = name;
    // These two paths have already completed work in the preceding stage.
    if (steps_.size() <= 2 && (entry == Entry::AfterApproach || inserted_))
      step.state = Step::COMPLETED;
  }
}

int StepProgress::index(const std::string & phase) const {
  if (phase.empty()) return -1;
  for (int i = 0; i < static_cast<int>(steps_.size()); ++i) {
    const auto & name = steps_[i].name;
    if (name == phase) return i;
    const auto it = aliases.find(name);
    if (it != aliases.end() && std::find(it->second.begin(), it->second.end(), phase) != it->second.end())
      return i;
  }
  return -1;
}

void StepProgress::skip(const std::string & name) {
  const int i = index(name);
  if (i >= 0) steps_[i].state = Step::SKIPPED;
}

void StepProgress::observe(const std::string & phase, const std::string & completed,
    bool opening_during_approach) {
  if (steps_.empty()) return;
  if (stage_ == "PICK_CUP" && phase.rfind("PICK_RECOVER_", 0) == 0) {
    for (auto & step : steps_) step.state = Step::PENDING;
    return;
  }
  const auto slash = phase.find('/');
  const bool segment = stage_ == "PICK_DYNAMIXEL" && phase.rfind("APPROACH_", 0) == 0 &&
      slash != std::string::npos && slash > 9 && slash + 1 < phase.size() &&
      phase.find_first_not_of("0123456789", 9) == slash &&
      phase.find_first_not_of("0123456789", slash + 1) == std::string::npos;
  const int current = index(segment ? "APPROACH" : phase);
  const int last = index(completed);
  if (last >= 0 && (current < 0 || last < current) && steps_[last].state != Step::SKIPPED) {
    // A successful blended bundle can report only its last step.
    for (int i = 0; i < last; ++i) {
      if (steps_[i].state == Step::RUNNING) steps_[i].state = Step::COMPLETED;
    }
    steps_[last].state = Step::COMPLETED;
  }
  if (current < 0 || (inserted_ && current < 2)) return;

  // The first pick feedback may race the goal acknowledgement. pick_once
  // validates the observation before PICK_PLAN, and dispatches OPEN or the
  // first trajectory only after finding a path. These are explicit backend
  // milestones, even when the matching start notification was lost.
  if (stage_ == "PICK_DYNAMIXEL") {
    const bool path_ready = phase == "PICK_HOLD" || phase == "OPEN" || segment;
    for (auto & step : steps_) {
      if ((step.name == "detect_cell" && (phase == "PICK_PLAN" || path_ready)) ||
          (step.name == "plan_pick" && path_ready)) step.state = Step::COMPLETED;
    }
  }

  // Only advance steps the server actually entered. Never backfill a gap
  // merely because a step with a higher number appeared.
  auto & step = steps_[current];
  if (step.state == Step::SKIPPED) return;
  if (step.state != Step::RUNNING) {
    for (int i = 0; i < current; ++i) {
      if (steps_[i].state == Step::RUNNING) steps_[i].state = Step::COMPLETED;
    }
    for (size_t i = current + 1; i < steps_.size(); ++i) {
      if (steps_[i].state != Step::SKIPPED) steps_[i].state = Step::PENDING;
    }
    step.state = Step::RUNNING;
  }
  // The pick backend reports a trajectory and then its dispatch with the
  // same phase. Keep both steps active through that first merged segment.
  if (step.name == "approach_cell") {
    const int opening = index("open");
    if (opening < 0) return;
    auto & open = steps_[opening];
    if (opening_during_approach && (!segment || phase.rfind("APPROACH_1/", 0) == 0))
      open.state = Step::RUNNING;
    else if (segment && phase.rfind("APPROACH_1/", 0) != 0 && open.state == Step::RUNNING)
      open.state = Step::COMPLETED;
  }
  if (phase == "PICK_HOLD" || phase == "OBSERVATION_READY" || phase == "RELEASE_COMPLETE")
    step.state = Step::COMPLETED;
  if (step.name == "pour_return") {
    const int shake = index("pour_shake");
    if (shake >= 0 && steps_[shake].state == Step::PENDING) steps_[shake].state = Step::SKIPPED;
  }
}
} // namespace demo_1f

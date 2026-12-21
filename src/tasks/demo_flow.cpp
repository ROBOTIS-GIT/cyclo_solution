#include "demo_1f/tasks/demo_flow.hpp"

namespace demo_1f {
DemoStep next_demo_step(Stage succeeded, const DemoConditions & c) {
  using Kind = DemoStep::Kind;
  switch (succeeded) {
    case Stage::InitializeRobot:
      if (c.initial_only) return {Kind::InitialDone, succeeded};
      return {Kind::Continue, Stage::PickDynamixel};
    case Stage::PickDynamixel: // Pick only stops after it: resume hands the cell over.
      return {c.pick_only ? Kind::PickDone : Kind::Continue, Stage::Handover};
    case Stage::Handover: return {Kind::Continue, Stage::ApproachCup};
    case Stage::ApproachCup: return {Kind::Continue, Stage::RefineCup};
    case Stage::RefineCup:
      // Counted cells, no basket check: the cup section follows the last round.
      if (c.cells_per_basket > 0 && c.total_rounds >= c.cells_per_basket) {
        return {Kind::Continue, Stage::PickCup};
      }
      if (c.rounds >= c.max_cell_rounds) return {Kind::RoundLimit, Stage::PickDynamixel};
      return {Kind::Continue, Stage::PickDynamixel}; // The basket check runs at the pick.
    case Stage::PickCup: return {Kind::Continue, Stage::HandoverCup};
    case Stage::HandoverCup: return {Kind::Continue, Stage::PourCup};
    case Stage::PourCup: return {Kind::Continue, Stage::HandoverCupBack};
    case Stage::HandoverCupBack: return {Kind::Continue, Stage::PlaceCup};
    case Stage::PlaceCup: // Without the gate the cycle ends at the initial pose.
      // Only the gate decides, not loop: the caller sets it only while the loop continues.
      return {Kind::Continue, c.place_return_gate ? Stage::PickDynamixel : Stage::ReturnInitial};
    case Stage::ReturnInitial:
      if (c.loop && !c.stop_after_cycle) return {Kind::NextCycle, Stage::PickDynamixel};
      break;
    case Stage::None: break;
  }
  return {Kind::Completed, succeeded};
}
} // namespace demo_1f

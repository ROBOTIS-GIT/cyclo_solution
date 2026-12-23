#pragma once
#include "demo_1f/tasks/demo_stage.hpp"

namespace demo_1f {
// What the demo knows when a stage has succeeded. Read after the caller's own steps for that
// stage: the round counters after REFINE_CUP's round was counted, the gate after PLACE_CUP
// tried to start place_left_return.
struct DemoConditions {
  bool initial_only{false}, pick_only{false}, loop{false}, stop_after_cycle{false};
  int rounds{0};       // Cell rounds since the start or the last CELL_ROUND_LIMIT resume.
  int total_rounds{0}; // Cell rounds in this cycle.
  int cells_per_basket{0}, max_cell_rounds{0};
  bool place_return_gate{false}; // PLACE_CUP: the next pick waits for place_left_return.
};

struct DemoStep {
  enum class Kind {
    Continue,    // Start stage on a later tick.
    NextCycle,   // Loop: a new cycle starts at stage (PICK_DYNAMIXEL).
    InitialDone, // initial only: success.
    PickDone,    // pick only: success; resume continues at stage (HANDOVER).
    RoundLimit,  // CELL_ROUND_LIMIT: resumable at stage (PICK_DYNAMIXEL).
    Completed,   // The whole demo (or the last loop cycle) succeeded.
  };
  Kind kind;
  Stage stage; // demo_stage_ afterwards: the next stage, or the checkpoint when the demo ends.
};

// DemoFlow: after a successful stage, the next stage or the end of the demo.
DemoStep next_demo_step(Stage succeeded, const DemoConditions & conditions);
} // namespace demo_1f

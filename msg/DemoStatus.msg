string task_state
string direction
string phase
string last_completed_step
string execution_state
# Compatibility field only: always UNVERIFIED; never gates execution.
string holding_state
string error_code
string detail
bool robot_state_fresh
# RunDemo stage. Empty for standalone actions.
string stage
# Loop run only; 0 otherwise.
uint32 loop_cycle    # Current cycle, from 1.
float64 loop_elapsed # s since the loop command, operator pauses included.
# Cells per cycle; 0: until the basket looks empty.
uint32 cells_per_cycle      # Running demo; 0 when idle.
uint32 next_cells_per_cycle # demo.cells_per_basket: read when a demo or the next cycle starts.
# Complete, ordered snapshot for this task attempt. Empty when idle.
DemoStepStatus[] steps

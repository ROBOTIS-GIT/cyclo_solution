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
# Complete, ordered snapshot for this task attempt. Empty when idle.
DemoStepStatus[] steps

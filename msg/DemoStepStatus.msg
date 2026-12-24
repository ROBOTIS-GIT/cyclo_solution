# Stable, language-independent ID of a display step in the current task.
string name
# A completed step records execution progress, never a sensor-verified grasp.
uint8 PENDING=0
uint8 RUNNING=1
uint8 COMPLETED=2
uint8 SKIPPED=3
uint8 state

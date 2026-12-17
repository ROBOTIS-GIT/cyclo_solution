# Plan-only pour feasibility check

`check_pour_plans` checks the current transfer-hold state, plans the approach, then independently plans 130°, 115°, and 100° from the same hypothetical pre-tilt joint state. It never invokes `/pour_cup`, constructs a `TrajectoryExecutor`, sends controller/gripper commands, or requests trajectory execution. Its only action client is the configured MoveGroup endpoint; every goal has `plan_only=true`, `replan=false`, and `look_around=false`. A timeout may cancel that planning goal.

## Inputs and reuse

- Read parameters from the running `/handover_demo` (override with `config_node`). The tool resolves the live
  `speeds.*` parameters, including `speeds.override`, through the same resolver and config loaders as the demo.
  Missing required live parameters are errors. The tool uses 130°, 115°, and 100° for the round-trip check and
  the live angles for sweep mode.
- Call the existing `plan_pour` for the approach and all three tilt poses. The request helper matches the ordinary pose/LIN branch in `src/runtime/execution/moveit_goal.cpp`: group, TCP, pipeline, planning time/attempts, position/orientation tolerances, and speed/acceleration. The helper is separate from the production executor, whose success callbacks can dispatch execution. Future changes to that production branch must be reflected in this helper.
- Read the live URDF/SRDF from the same parameter snapshot. Require fresh, finite feedback for every independent model joint; non-gripper joints must have a known stationary velocity. Preserve scene attachments, world objects, transforms, octomap, and allowed collision matrix. Require `demo_place_cup` geometry attached to the right TCP (override ID with `attached_cup_id`). No object is attached or moved in the live scene.
- Require the current TCP to be within the production transfer-hold tolerance. Always plan `pour_above` with PTP, followed by `pour_lower` with LIN when `plan_pour` requires it. Apply each returned final joint position to the complete local robot state, preserving other joints and attached bodies. Check trajectory structure using the existing round-trip validator, and reject a changed planning start.
- Freeze the resulting complete pre-tilt state. Each angle gets its own copy, so a previous tilt result cannot become the next angle's start. Each MoveGroup request carries the complete private scene and explicit non-diff robot state.

## Sweep mode (`pour.sweep_enabled: true`)

With the live config in sweep mode the tool calls `plan_pour_sweep` instead of `plan_pour` and prints the start/end lip
targets (at `sweep_clearance` above the wall top), their `clamped` flags, the start `raise`, and each end angle's
end-TCP raise. After `pour_above` (the upright cup stays raised above the walls) it freezes the pre-tilt
state and, for each live end angle (`angle_deg`, then `fallback_angles_deg`) from its own copy of that state:

1. `pour_tilt end_angle=N` (PTP, `speeds.pour.sweep_tilt_lift_mid`) to `sweep_high_angle_deg` with the lip straight above the start
   target, then `pour_lower end_angle=N` (LIN) down onto the start at `sweep_start_angle_deg`. If the fast chain is
   rejected during planning or validation, retry with one LIN tilt to the start.
2. `pour_sweep_mid end_angle=N` then `pour_sweep end_angle=N` (LIN, `speeds.pour.sweep_lin`) through the
   middle and right edge of the sweep. Smooth the entire tilt-to-sweep chain and check joint limits, collisions, and
   the lip's distance from its target line and reverse travel. Each lip-path limit is 5 mm.
3. `pour_lift_mid end_angle=N` uses `speeds.pour.sweep_tilt_lift_mid` for PTP. Its LIN fallback and
   `pour_lift end_angle=N` use `speeds.pour.tilt_lift_lin`. The two steps raise the TCP by `max(sweep_lift, end raise)` while bringing the cup upright.
   The second step checks the straight TCP rise from the planned midpoint before the return.
4. `pour_return end_angle=N` (joint PTP, `speeds.pour.return`) to the transfer-hold joints.

Each angle ends with one line `sweep end_angle=N result=OK|CHAIN_FAILED|LIFT_FAILED|RETURN_FAILED`. Exit 0 means every
end angle plans through the return. The tool uses production smoothing and validation on the tilt-to-sweep chain.
Each lift is planned from the previous step's planned joint state. Production plans each lift from live joint feedback.

### Continuous return grid

After each end angle whose chain passed, the tool also checks the continuous return. It starts from the chain end state
and tries every pair of rise height `h` from `rise_heights` (default `[0.04, 0.06, 0.08]`) and inward move `d` from
`rise_inwards` (default `[0.0, 0.03, 0.06]`). Inward is the horizontal direction from the end lip target back toward the
start target. Each pair also runs every untilt share `u` from `rise_untilts` (default `[0.5]`, `pour.sweep_rise_untilt`).
`plan_pour_sweep` gives `rises[i]`, the end TCP raised by `h` and moved inward by `d`, with the tilt slerped `u` of the
way to upright (`u = 0.5` is the `pour_lift_mid` orientation). The tool builds the executor's mixed path from two steps:

1. `pour_rise`: a PTP pose step at `speeds.pour.tilt_lift_lin` that keeps only its endpoints and leaves along its
   line. The TCP must stay within `sweep_rise_line_tolerance` of the straight rise.
2. `pour_return_line`: a coordinated two-point joint line from the rise end to the transfer-hold right-arm joints,
   with the left arm unchanged and no planner, at `speeds.pour.return`.

The tool smooths and validates the path the same way production does. It prints one line per pair:
`continuous end_angle=N rise=H inward=D untilt=U result=OK|PLAN_FAILED|REJECTED duration=<s> min_distance=<m>
first_hit=<t>s(rise|line,dz=<m>)|none rise_end=<s> lowest_dz=<m>@<s> reason="..."`. `first_hit` is the first
sampled point in collision under the scene allowances, in which segment, and the TCP height change from the start
there; `lowest_dz` is the lowest TCP point relative to the start.
`min_distance` is the smallest signed distance between the robot, including the attached cup, and the `basket_*`
objects over the sampled path. Scene allowances are ignored for this number. The grid never changes the exit code.
Override the grid with `--ros-args -p rise_heights:="[0.06]" -p rise_inwards:="[0.03]" -p rise_untilts:="[0.5]"`.

## Fixed trajectory

Run `full_demo.launch.py` and stop the menu sequence at the end of step 7, with the robot stationary at the
transfer hold and the cup attached to the right TCP. Wait for the basket measurement and its planning scene update.
Enable `pour.sweep_enabled`, `pour.sweep_continuous_return`, and `smooth_motion` in the live configuration.

With the workspace sourced in a second container terminal, compare the returns and save the direct return to a
temporary file.

```bash
ros2 run demo_1f check_pour_plans --ros-args \
  -p save_trajectory:=true \
  -p return_via_raise:=-1.0 \
  -p save_path:=/tmp/pour_fixed_baseline.mcap
```

`save_trajectory` defaults to `false`. The default `save_path` is `config/trajectories/pour_base.mcap` relative to
the current directory. Use a path with an existing parent directory. The tool still prints the usual checks for
all configured angles. Saving uses the primary `pour.angle_deg` and the live `pour.sweep_rise`,
`pour.sweep_rise_inward`, and `pour.sweep_rise_untilt` settings.

The tool compares the direct return and every height in `return_via_raises` (default `[0.0, 0.03, 0.06]` m).
Every candidate shares one `pour_rise` plan. The via pose is `return_via_fraction` of the way from the planned
rise endpoint to the home TCP position, plus the requested vertical raise. `return_via_untilt` sets the share
of the shortest rotation from the rise to the home orientation. Both shares default to `0.5` and accept `[0, 1]`.
Via heights accept `[0, 0.2]` m. `return_via_raise` selects the candidate to save and defaults to `-1.0` for the direct
return. A selected height outside the comparison list is included in the same run.

`soft_tilt_entry` (default `false`) joins `pour_above` to `pour_tilt` with the ordinary blend speed. Otherwise the straight
`pour_tilt` is entered at its own line speed and the wrist first winds up backwards.
`fixed_trajectory step_min_distance` lists the nearest basket clearance and bodies of every step.

```text
fixed_return via_raise=none|0.030 fraction=0.50 untilt=0.50 result=OK|PLAN_FAILED|REJECTED return_duration=<s> cup_lowest_dz=<m> tcp_lowest_dz=<m> cup_down_travel=<m> min_distance=<m> via_joint_offset=<rad>|n/a reason="..."
```

Metrics cover the smoothed path from the start of `pour_rise` to home. The lowest cup-bottom and TCP heights are
relative to their final heights. `cup_down_travel` sums all sampled downward movement, including the final descent.
`min_distance` is the signed basket clearance. `via_joint_offset` reports the largest right-arm joint offset from
the interpolated rise-to-home joint position. It is reported only; a wrist flip shows as several rad.

Choose an `OK` row using the height and clearance metrics, then rerun with that height to save and preview it.
This example selects a 30 mm raise.

```bash
ros2 run demo_1f check_pour_plans --ros-args \
  -p save_trajectory:=true \
  -p return_via_raise:=0.03 \
  -p save_path:=/root/ros2_ws/src/demo_1f/config/trajectories/pour_base.mcap
```

The file contains a single coordinated trajectory. The approach, tilt, and sweep are smoothed together, followed
by a stationary `pour.sweep_hold` interval and the blended rise and joint-line return. The return targets the
starting transfer-hold joints. A via return adds `pour_return_via` to the stage timing line. The tool checks the
joins and validates the final trajectory in the captured scene.
The summary and segment end times use seconds and the basket clearance uses metres.

```text
fixed_trajectory result=SAVED|REJECTED end_angle=125 tilt=high|low duration=<s> hold=<s>..<s> points=<n> min_distance=<m> path="..." reason="..."
fixed_trajectory segment_end_times pour_above=<s> pour_tilt=<s> ... pour_hold=<s> pour_rise=<s> pour_return_line=<s>
```

Unavailable diagnostics are printed as `n/a`. The segment line appears once a path has been assembled.
`REJECTED` exits nonzero and preserves any existing file at `save_path`. With `SAVED`, the exit code still reflects
the regular sweep checks, which also cover the fallback angles and the two-part lift and return.

For RViz, enable **MotionPlanning** before running the tool and set **Planned Path → Trajectory Topic** to
`/display_planned_path`. For a dedicated preview topic use `-p preview_topic:=/demo/pour_fixed_preview` and set
the same topic in RViz. After saving, the tool publishes a transient-local `DisplayTrajectory` with the start
state and keeps the publisher alive for `preview_hold_s` seconds (default `5.0`). Set **State Display Time** to
**1x** to view the hold at its recorded duration.

The tool saves a standalone MCAP in an existing directory. The file contains one
`/motion/trajectory` message (`trajectory_msgs/msg/JointTrajectory`) with joint names, positions,
velocities, accelerations and point times. The `/motion/metadata` message (`std_msgs/msg/String`)
contains JSON with the trajectory checksum, angle, tilt kind, frame, basket pose, start positions,
UTC generation time and settings. A base trajectory has a null `inputs_sha256`.
After replacing the base file, regenerate both shake profiles as described in
[cup_pick_handover.md](cup_pick_handover.md). The base file itself can be selected with
`pour_fixed_config`. Derived MCAPs require their matching YAML profile.

Stage ends and the two hold times are stored in seconds. Regenerate after changing `pour.*`, `speeds.*`,
joint limits, or other saved settings. The optional `generator` array records the selected raise, fraction, and
untilt as generation metadata. Replay settings comparison uses `settings`. Older files can omit `generator`.

## Basket evidence

The tool plans from the retained `/demo/basket_pose` observation, as `/pour_cup` does; it must be a valid pose in the live planning frame. It prints the basket, `pour.shift`, the lip target, and whether the lip target was clamped inside the rim. The scene must already hold the `basket_*` collision objects for that observation; the tool does not move them. Confirm the observer's scene update succeeded before checking.

Read-only inspection in the container:

```bash
ros2 topic echo /demo/basket_pose --once --qos-durability transient_local
ros2 param get /handover_demo planning_frame
```

## Build and run

Sync the changed C++ sources, launch files, and YAMLs to `/root/ros2_ws/src/demo_1f` in the demo container.
Build and install the package so that `config/speeds.yaml` is available in the installed package. Run the check with
the updated demo idle in the right-hand transfer hold, with the cup attached and MoveIt available.

Build in the container:

```bash
cd /root/ros2_ws
source install/setup.bash
colcon build --base-paths src/demo_1f src/demo_1f/modules/dynamixel_pick/ffw_* \
  --packages-select demo_1f --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
```

Launch the updated `full_demo.launch.py` before the check. With the demo at the transfer hold, run this from a second
terminal in the same container with `install/setup.bash` sourced.

```bash
set -o pipefail
ros2 run demo_1f check_pour_plans 2>&1 | tee /tmp/check_pour_plans.log
```

Use the same ROS domain, middleware, and service remappings as the existing demo. The tool reads its ROS clock mode from the live configuration. Do not start another demo or MoveIt node for this check.

## Interpretation and limits

Output includes the frozen initial and pre-tilt joint values, scene object IDs/positions, target poses, planning settings, and each angle's MoveIt code, symbolic name, action status, planning duration, source, and message. If MoveIt returns generic 99999 without a message, the output explicitly says the reason is unavailable; consult the corresponding move_group logs rather than interpreting 99999 as necessarily NO_IK_SOLUTION.

Exit 0 means all three tilt plans passed the structural checks; exit 1 means at least one planner failed; exit 2 means the check was incomplete (missing input, attachment, feedback, approach failure, rejected goal, timeout, or malformed result). Every uncompleted angle gets an INCOMPLETE line. Ordinary planning failures still allow the other angles to be checked. Missing prerequisites never cause planning directly from the transfer hold to the tilted target.

This is a current scene snapshot simulation, not an exact replay of the old failure. It does not reproduce tracking error or alternative IK branches produced by a physically executed approach. It does not prove return-path collision validation, controller execution, settling, cup retention, or successful pouring. The source's round-trip shape checks are stricter than a bare MoveIt success, including at-rest endpoints. The tool requires complete fresh single-variable joint feedback and will reject unsupported/incomplete states instead of filling them with defaults.

The planning request helper was reviewed against the current production source. No build, test execution, live planning request, container copy, node restart, or commit was performed during implementation. Existing passing tests reported before this tool was added do not validate the new tool.

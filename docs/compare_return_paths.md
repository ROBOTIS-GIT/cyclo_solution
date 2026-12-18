# Arm return path comparison (plan-only)

`compare_return_paths` builds the right_return motion (right arm back to `giver_home` after a right-to-left handover) three ways. Every result goes through the runtime `smooth_segments` and `validate_smooth_path`, and the tool compares the final trajectories.

| Method | Path source | Runs |
|---|---|---|
| `straight_via` | Runtime side path: S → `giver_home_via` → `giver_home`, two straight joint segments (same as `prepare_side`) | 1 |
| `ompl` | MoveGroup plan_only, `ompl` / `RRTConnectkConfigDefault`, goal `giver_home` (no via) | `--runs` (20) |
| `stomp` | MoveGroup plan_only, `stomp` pipeline, goal `giver_home` (no via) | `--runs` (20) |
| `stomp_seed` | As `stomp`, seeded with the straight S → `giver_home_via` → `giver_home` path (`trajectory_constraints`, `stomp.num_timesteps` points, group joint order) | `--runs` (20) |
| `via_N` | As `straight_via` with a via from `--via q1,...,q7` or `--via-alpha a1,...,a7` (via = S + a (H - S) per joint) | 1 each |

- `direct` (S → home, no via) is evaluated for every start as well.
- `--planners ompl,stomp,stomp_seed` picks planner methods (default all for right_return, none for left_return); `--skip-planners` runs none.

### `--sequence left_return`

The left return starts where REFINE_CUP leaves the arm: the fixed approach pose over the cup (`refine_observe: false` opens the gripper there). That pose has a fixed height and orientation; only the cup x/y changes it. The tool therefore builds one start per cup shift instead of reading a configured pose:

- Cup BODY (cup middle): the scene's `demo_place_cup` (registered by the last approach), or `--cup x,y,z`.
- Grid: `--cup-dx` (default -0.05,-0.025,0) × `--cup-dy` (default -0.025,0,0.025) metres, applied to a private scene copy that moves the cup.
- Per shift: `approach_tcp_target` + `approach_fixed_orientation`, then move_group `/compute_ik` seeded with the runtime PTP start (left at `retreat_together`, right at `giver_home`, grippers open). Runtime Pilz PTP may still choose another IK branch.
- Extra method `lift_N` (`--lift-mm`, default 50,100): via = the start TCP raised N mm with the same orientation (IK seeded with the start), then home. It differs per start, so the runtime would need to compute it.
- `--tcp-via dx,dy,dz` (mm, repeatable): via = the start TCP moved by that offset in the planning frame, same orientation (`lift_N` is `0,0,N`).
- `--via-alpha` is relative to each start (a token `=v` sets that joint to the absolute value v); `--via` is absolute.
- Summary rows carry `start`, `cup_dx`, `cup_dy`; `run` is the start index.
- `--padding-mm X` grows world primitives by X on every side in the planning requests only (box sizes +2X, cylinder radius +X and height +2X, sphere radius +X; meshes unchanged). Validation and clearance use the real scene.
- The tool prints the `/move_group` STOMP settings it planned with. It never changes them; set `stomp.num_iterations_after_valid` with `ros2 param set` between runs. Whether STOMP picks up a changed value without a restart is unverified; compare the printed value with the results.

## Safety

- The tool is read-only. All MoveGroup goals use `plan_only=true`, `replan=false`, `look_around=false`.
- The tool never sends a controller/gripper goal or `/execute_trajectory`, never publishes, and never applies or changes the planning scene. It does not construct a `TrajectoryExecutor`.
- A timeout can cancel the tool's own planning goal.
- If the server reports an executed trajectory, the tool aborts.

## Inputs

- **Configuration:** all parameters are read from the running `/handover_demo` (`--config-node`) and passed to `load_config`. The robot model comes from the same snapshot.
- **Planning scene:** `/get_planning_scene` is read once. The tool prints the read time, the world objects and the attached objects. It stops if `demo_table`, `basket_wall_*` or `basket_slope_*` is missing.
- **Start state** (shared by all methods):
  - right arm: `right_to_left/retreat_together` right_target
  - left arm: left_target
  - right gripper: `giver_release` target
  - left gripper: `receiver_close` target
  - lift, head and attachments: scene values
- **`--from-current`:** start from one snapshot of measured `joint_states` instead. Every joint must be fresh, and every non-gripper joint must be stopped.
  With `--sequence left_return` it replaces the cup-shift grid with that one start (for example the menu 0 end pose). The placed `demo_place_cup` keeps its hand contacts allowed in the scene after menu 0; the tool removes that allowance in its local copy so the cup counts in validation and clearance.
- **Start in collision:** if the start state is in collision, nothing is evaluated. The tool prints the contact pairs and exits with status 2.
- **ompl/stomp requests** copy the single-arm `joint` branch of `moveit_goal.cpp`:
  - group: right arm
  - goal: joint constraints with the step's `planning_tolerance`, or `tolerance` when that is unset
  - speed and acceleration: the step's scales
  - planning time: the step value, falling back to the global value
  - attempts: `ompl_planning_attempts` for OMPL, 1 otherwise
  - Each request carries the complete private scene and an explicit non-diff start state.

## Metrics (validated runs, smoothed trajectory)

- **Timing:** `plan_time`, `duration`.
- **Point counts:** `raw_points` is the planner output (4 for `straight_via`: two segments of two points). `simplified_points` is `SmoothPath::knots`.
- **`min_mid_speed`:** the minimum right-arm joint speed norm between 10 % and 90 % of the duration. This is the main metric.
- **`stop_count`:** within the same window, the number of times the speed norm drops below `--stop-threshold` (default 0.05 rad/s).
- **`reversing_joints`:** joints whose velocity changes sign (|v| > 1e-3 rad/s).
- **Path length:** `joint_path_len` is the sum of |Δq| over joints. `tcp_path_len` is in the planning frame.
- **Clearance:** `min_clearance_mm`, with the link, the object and the position as % of the duration.
  - Computed with FCL `distanceRobot`: the global minimum signed distance between the updated links of the right-arm group (gripper included) and world objects.
  - The scene ACM is applied.
  - Sampled at intervals of at most 0.05 s.
  - Negative values are penetration estimates.

Failures are recorded by stage:
- `plan`: the MoveIt error name
- `smooth`: a smoother exception
- `validate`: collision pairs or the limit that was exceeded

## Output (`--out-dir`, default `/tmp/return_compare`)

- `summary.csv`: one row per run.
- `samples.csv`: every smoothed sample of each validated run. `clearance_mm` is filled only at the clearance samples.
- `scene_objects.csv`: shapes and poses in the planning frame, used to draw outlines.
- The console shows each method's success count, failure counts by reason, and median [min, max] of each metric.

`tools/plot_return_compare.py` reads only these CSVs (matplotlib, no ROS) and writes five plots:
- `1_joints.png`
- `2_speed.png`
- `3_tcp_path.png`
- `4_clearance.png`
- `5_metrics.png`

In each plot, the median-duration run of each method is drawn bold.

## STOMP pipeline

`launch/sg2_moveit.launch.py` now also loads `stomp`. `ffw_moveit_config` has no `stomp_planning.yaml`, so MoveIt uses the `moveit_configs_utils` default:
- 60 timesteps, 40 iterations
- request adapters include `CheckStartStateBounds`

`SnapStartStateBounds` is inserted before that adapter, or first if the adapter is missing. The default planning pipeline is unchanged (`ompl`). The default yaml defines no planner configuration ID, so the STOMP `planner_id` is empty unless you set `--stomp-planner`. move_group must be restarted (restart full_demo) to load the pipeline.

## Limits

- By default the start is the configured `retreat_together` target. On the real robot the start is the measured retreat pose, which differs slightly.
- The left arm is a static obstacle. Simultaneous left-arm motion and the main/side pair check are not reproduced.
- The runtime side return never calls a planner. Using ompl or stomp at runtime needs separate work in the side preparation stage. This tool only previews that result.
- Clearance covers world objects only: no self-distance or attached-object distance.
- Outlines in `3_tcp_path.png` are box hulls. Cylinders are drawn as their bounding box, and meshes are not drawn.

## Results and decision (2026-11-23)

Both side returns use a fixed via only. STOMP was evaluated as a fallback for a blocked via path and not adopted.

| Arm | Method | Validated | Plan | Motion | Stops | Clearance |
|---|---|---|---|---|---|---|
| right | via ([handover.yaml](../config/handover.yaml) `giver_home_via`) | 1/1 | 0 | 5.3 s | 0 | 60 mm |
| right | stomp | 17/20 | | | 0 | 4.5 mm (`demo_table`) |
| right | stomp, 30 mm padding | 12-14/20 | 4-5 s | 10.3 s | 0 | ~40 mm |
| right | stomp_seed (via path) | 20/20 | | 7.3 s | at via | |
| left | via (`left_home_via`), 9 cup positions | 9/9 | 0 | 4.2-4.6 s | 0 | 40 mm |
| left | stomp | 39/45 | 1.2 s | 7.1 s | 0 | 4.6 mm, min 0.6 mm (`demo_place_cup`) |
| left | stomp, 30 mm padding | 31/45 | 2.9 s | 8.5 s | 0 | 42 mm |
| left | stomp_seed (via path) | 45/45 | 0.3 s | 6.6 s | 2 | 40 mm |

Values are medians; left runs are 5 per cup position.

Why STOMP was not added as a fallback:
- STOMP's collision cost is binary, so plain STOMP ends millimetres from obstacles. 30 mm padding fixes the clearance, but 30-40 % of plans fail even when the via path is free, and plan plus motion takes about twice as long as the via.
- STOMP output seeded with the via path has small joint reversals; the runtime smoother stops at each one. Using it needs a separate smoother for dense paths.
- STOMP does not know the other arm's motion, so it cannot resolve `SIDE_PAIR_COLLISION`. The main arm also waits while the side path plans.
- A fallback would add a planner call to side preparation for a case not yet seen on the robot. The demo keeps one behaviour: a blocked via path stops safely before motion (right: `SIDE_BEFORE_MOTION`, resumable; left: warning, arm stays).

The `stomp` pipeline stays loaded in `sg2_moveit.launch.py` so this tool can repeat the comparison.

Menu 0 (`PLACE_CUP`) returns the right arm with `cup_right_return`, one joint line from `cup_retreat` to home (the reverse of the menu 7 approach); set `approach.place_return_sequence: ""` to go back to `right_return`. Menu 4 keeps `right_return` with via_2, because a straight line from there hits `demo_table`.

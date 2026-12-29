"""ffw_grasp poses -> MoveIt scene -> searched approach and lift; --run picks with them.

Scene: table and basket (floor + four sloped walls) where ffw_grasp measured them, and the
printed extensions on the moving URDF finger links. The approach is searched until one
passes both collision checks and per-joint motion limits:
  grasp options (ffw_grasp: every usable candidate x free tilt) x both gripper yaws, by TCP turn
  from initial pose 3. Try the larger turn only if the smaller one fails. Rank paths by joint travel and
  elbow and wrist motion. For each pose, find a low-motion path over the available
  analytic IK solutions (analytic_ik): joint path to the line start, straight to the grasp and
  straight up (lift); colliding solutions are left out until one passes. Backup options
  (ffw_grasp narrow openings and rolls) only when no normal one passes, in ffw_grasp's order;
  OMPL to the line start last. Every path is collision checked by move_group and shown in RViz
  (Planned Path).
  Without --run the arm is not moved.

--run: open -> approach -> close -> lift (replanned from where the arm stopped) -> hold.
--put-back then goes straight down, releases, and returns up the finger axis to the start pose.
--release-home instead opens the gripper up there and returns to HOME (initial pose 3);
--cycles N repeats plan -> pick -> release -> HOME (0 = until the basket is empty, a cycle
fails or Ctrl+C). Recovery: a failed plan = ffw_grasp already tried the other
objects; a camera/TF failure or a still settling object is planned again; NO SOLUTION = that
object is skipped (ffw_grasp skip_last) and another one planned; empty fingers = start over
(skips cleared); no object seen twice = basket empty (exit 0). A summary line closes the run.
--step asks before every motion; Ctrl+C cancels the running motion (the arm stops there).
Needs bringup (robot_description), pick_demo (grasp planner) and move_group; movej must not run.
"""
import argparse
import contextlib
import copy
import math
import os
import sys
import time

from ffw_pick.analytic_ik import ArmIK, Line, line_points, rot
from ffw_pick.clearance import (
    gripper_parts, line_poses, part_text, path_clearance, sampled_parts, shifted, thin, tip_z)
from ffw_pick.config import (
    ArmConfig, COMMAND_LINE, from_file, PickConfig, require, ros_parameters)
from ffw_pick.gripper import joint_for, load_gripper
from ffw_pick.hold import (
    HOLD_MAX_AGE, HOLD_TIMEOUT, joints_moved, wait_for_release)
from ffw_pick.kinematics import Chain, FLIP, link_boxes, pose_parts, tip, urdf_links
from ffw_pick.resources import PickResources
import numpy as np

FINGER_OBJECT = 'finger_extension'  # id of the attached finger extension boxes
PILZ = 'pilz_industrial_motion_planner'
DESCRIPTION_TOPIC = '/robot_description'
# ffw_grasp task (+ calibration) keys the scene and the fingertip use
TASK_KEYS = ('basket_length', 'basket_width', 'basket_height', 'basket_wall', 'floor_height',
             'basket_inner_top', 'basket_inner_floor', 'table_margin', 'table_thick',
             'tip_below_end_effector', 'finger_tip', 'finger_thick', 'taper_height',
             'finger_max', 'finger_width', 'finger_overlap', 'finger_layers', 'hover_height')
WALL_BOXES = ('wall', 'slope')  # basket_boxes ids the fingers are checked against
LINE_STEP = 0.005  # m between IK points on a straight line
JOINT_STEP = 0.02  # rad between states of a joint-space path
LINE_JUMP = 0.15  # rad: a bigger joint change between line points = wrist flip
SAMPLE_DT = 0.05  # s between trajectory points
CORNER = 6  # path points on each side of a corner that are rounded
START_TRIES = 6  # line starts whose joint path collides, per grasp option, before OMPL
HOME_EXTRA_LIFTS = 2  # --release-home: times it goes home_lift higher when HOME has no path
BAN_TRIES = 30  # colliding solutions left out of one line before it is given up
BOUND_SLACK = 0.02  # rad: a grasp option is skipped once its least possible joint motion is
# this much above the best found (the search grid may undercut it by about that)
GRIPPER_KEYS = 6  # searched line points solved at a time while looking for a gripper contact
CHECK_BATCH = 8  # state validity requests in flight at once (first_bad); the service queue
# keeps 10 (16 lost requests, each batch waited out its timeout)
CHECK_WAIT = 2.0  # s for a batch; requests still unanswered are sent again one at a time
WALL_SAMPLE = 0.01  # m between gripper positions checked against the basket walls (wall_gap)
RAISE_STEPS = 12  # Newton steps of raise_joints
RAISE_TOLERANCE = 1e-4  # m and rad
RAISE_DELTA = 1e-5  # rad
LIMIT_SLACK = 1e-3  # rad a raised path may be nearer to a joint limit than the direct one
OPENED_BELOW = 0.1  # rad: recover counts the gripper as open under this
COMMAND_WINDOW = 1.0  # s with no arm controller command before a pick moves
COMMAND_DRAIN = 0.05  # s always spun before that check so queued commands are counted


def pick_result_code(status, hooks=None):
    """The demo requires a completed plan/motion sequence, never an empty basket."""
    if hooks is not None:
        if status == 'ok':
            hooks.error_code = ''
            hooks.message = ''
            return 0
        if status == 'basket empty':
            hooks.error_code = 'BASKET_EMPTY'  # Not retryable; the demo checks the basket view.
            hooks.message = 'Basket empty in consecutive observations'
        elif status == 'cluster':
            hooks.error_code = 'PICK_CLUSTER_BLOCKED'
            hooks.message = hooks.message or 'Cells clustered: no collision-free grasp pose'
        elif status == 'stuck':
            hooks.error_code = 'PICK_PLAN_FAILED'
            hooks.message = hooks.message or 'No remaining graspable DYNAMIXEL'
        return 1
    return 0 if status in ('ok', 'basket empty') else 1


def basket_boxes(task):
    """[(id, dims, center, rotation)] in the basket frame (x long side, z up, origin = outer
    bottom center on the table). Each side: a vertical wall_* (inner face at the inner rim size,
    floor to basket_wall_height) and a slope_* slab from the inner floor edge (on the floor) up to
    the inner rim size at basket_slope_height; both thick inward by basket_wall_margin."""
    length, width, height = task['basket_length'], task['basket_width'], task['basket_height']
    wall, floor = task['basket_wall'], task['floor_height']
    wall_height = task.get('basket_wall_height', height)
    slope_height = task.get('basket_slope_height', height)
    margin = task.get('basket_wall_margin', 0.0)  # walls grow inward by this much
    wall += margin
    top_l, top_w = (v - 2 * margin for v in task['basket_inner_top'])
    floor_l, floor_w = (v - 2 * margin for v in task['basket_inner_floor'])
    boxes = [('floor', (length, width, floor), np.array([0.0, 0.0, floor / 2]), np.eye(3))]
    up = np.array([0.0, 0.0, 1.0])
    sides = (('x+', np.array([1.0, 0, 0]), top_l / 2, floor_l / 2, width),
             ('x-', np.array([-1.0, 0, 0]), top_l / 2, floor_l / 2, width),
             ('y+', np.array([0, 1.0, 0]), top_w / 2, floor_w / 2, length),
             ('y-', np.array([0, -1.0, 0]), top_w / 2, floor_w / 2, length))
    for side, out, top_half, _, span in sides:
        center = out * (top_half + wall / 2) + up * (floor + wall_height) / 2
        boxes.append((f'wall_{side}', (wall, span, wall_height - floor), center,
                      np.column_stack((out, np.cross(up, out), up))))
    for side, out, top_half, floor_half, span in sides:
        bottom = out * floor_half + up * floor
        top = out * top_half + up * slope_height
        z = (top - bottom) / np.linalg.norm(top - bottom)
        x = out - (out @ z) * z  # slab thickness points outward and down, under the slope
        x /= np.linalg.norm(x)
        rotation = np.column_stack((x, np.cross(z, x), z))
        boxes.append((f'slope_{side}', (wall, span, float(np.linalg.norm(top - bottom))),
                      (bottom + top) / 2 + x * wall / 2, rotation))
    margin, thick = task['table_margin'], task['table_thick']
    table = (length + 2 * margin, width + 2 * margin, thick)
    boxes.append(('table', table, np.array([0.0, 0.0, -thick / 2]), np.eye(3)))
    return boxes


def finger_boxes(task, opening):
    """[(dims, center)] of the two fingers' printed extensions in the end effector frame
    (y closes, z up the fingers), from the real tip up into the URDF fingers. Layers follow the
    taper ffw_grasp checks (finger_tip -> finger_thick over taper_height, finger_width ->
    finger_width_root over finger_length); each layer is as thick and wide as its top."""
    below = task['tip_below_end_effector']
    tip, thick, taper = task['finger_tip'], task['finger_thick'], task['taper_height']
    width, root = task['finger_width'], task.get('finger_width_root') or task['finger_width']
    length = task.get('finger_length') or 1.0
    top = below + task['finger_overlap']  # into the URDF fingers
    edges = [h for h in task['finger_layers'] if h < top] + [top]
    boxes = []
    for low, high in zip(edges[:-1], edges[1:]):
        t = min(tip + (thick - tip) * high / taper, task['finger_max'])
        w = width + (root - width) * min(high / length, 1.0)
        z = -below + (low + high) / 2
        boxes += [((w, t, high - low), np.array([0.0, side * (opening / 2 + t / 2), z]))
                  for side in (1, -1)]
    return boxes


def box_gaps(a_center, a_rot, a_half, b_centers, b_rot, b_half):
    """Separating-axis gap (m) of box a to box b at each of b_centers (one rotation; b_half one
    row or one per center): > 0 = apart by at least that, <= 0 = overlapping."""
    axes = np.vstack([a_rot.T, b_rot.T, np.cross(a_rot.T[:, None], b_rot.T[None]).reshape(9, 3)])
    norms = np.linalg.norm(axes, axis=1)
    axes = axes[norms > 1e-9] / norms[norms > 1e-9, None]
    reach = (np.abs(axes @ a_rot) @ a_half)[None] + np.atleast_2d(b_half) @ np.abs(axes @ b_rot).T
    return (np.abs((np.asarray(b_centers) - a_center) @ axes.T) - reach).max(axis=1)


def wall_gap(option, rotation, lift, basket, task, fingers):
    """Least gap (m) between the finger boxes and the basket walls from the hover down to the
    grasp and lift m up; < 0 = a finger overlaps a wall there (MoveIt likely rejects it)."""
    grasp = option['position']
    points = line_points(option['hover'], grasp, WALL_SAMPLE)
    if lift:
        points += line_points(grasp, grasp + np.array([0.0, 0.0, lift]), WALL_SAMPLE)[1:]
    poses = np.tile(np.eye(4), (len(points), 1, 1))
    poses[:, :3, :3] = rotation
    poses[:, :3, 3] = points
    return path_gap(poses, fingers, basket, task)


def path_gap(tcp_poses, fingers, basket, task):
    """Least gap (m) of the finger boxes (kinematics.link_boxes, TCP frame) to the basket walls
    over 4x4 TCP poses; < 0 = overlap."""
    position, base = basket
    walls = [(position + base @ center, base @ rot, np.array(dims) / 2)
             for name, dims, center, rot in basket_boxes(task) if name.startswith(WALL_BOXES)]
    poses = np.array(tcp_poses)
    jobs = []  # (least possible gap, pose, finger group, wall): nearest first, the rest skipped
    for f, (_, centers, halves) in enumerate(fingers):
        middle = (centers.min(axis=0) + centers.max(axis=0)) / 2
        radius = (np.linalg.norm(centers - middle, axis=1)
                  + np.linalg.norm(halves, axis=1)).max()
        at = poses[:, :3, :3] @ middle + poses[:, :3, 3]
        for w, (center, rot, half) in enumerate(walls):
            away = np.linalg.norm(np.maximum(np.abs((at - center) @ rot) - half, 0.0), axis=1)
            jobs += [(b, p, f, w) for p, b in enumerate(away - radius)]
    least = math.inf
    for bound, p, f, w in sorted(jobs):
        if bound >= least:
            break
        pose, (rotation, centers, halves) = poses[p], fingers[f]
        center, rot, half = walls[w]
        least = min(least, box_gaps(center, rot, half, pose[:3, 3] + centers @ pose[:3, :3].T,
                                    pose[:3, :3] @ rotation, halves).min())
    return float(least)


def wall_order(entries, gaps):
    """(entries with those of an option whose wall gap is < 0 moved to the end, both parts in
    their order; index where those start). Only the order changes: MoveIt still decides."""
    clear = [e for e in entries if gaps.get(e[1], math.inf) >= 0]
    return clear + [e for e in entries if gaps.get(e[1], math.inf) < 0], len(clear)


def trajectory_values(traj, now):
    """[(t, {joint: value})] of a RobotTrajectory, other joints from now."""
    jt = traj.joint_trajectory
    out = []
    for p in jt.points:
        values = dict(now)
        values.update(zip(jt.joint_names, p.positions))
        out.append((p.time_from_start.sec + p.time_from_start.nanosec * 1e-9, values))
    return out


def ramp(t, start, end, duration):
    """(position, velocity, acceleration) at t of a rest-to-rest cosine move start -> end over
    duration s, held at end afterwards."""
    if t >= duration:
        return end, 0.0, 0.0
    w, d = math.pi / duration, end - start
    return (start + d * (1 - math.cos(w * t)) / 2, d * w * math.sin(w * t) / 2,
            d * w * w * math.cos(w * t) / 2)


def add_joint_ramp(jt, name, start, end, duration):
    """Adds joint name to a JointTrajectory, moving it start -> end (ramp) along its time."""
    jt.joint_names = list(jt.joint_names) + [name]
    for p in jt.points:
        q, v, a = ramp(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9,
                       start, end, duration)
        p.positions = list(p.positions) + [q]
        if len(p.velocities):
            p.velocities = list(p.velocities) + [v]
        if len(p.accelerations):
            p.accelerations = list(p.accelerations) + [a]
    return jt


def summary_lines(name, samples, chain, joints, tip_below, floor_z):
    """Duration, joint travel, fastest joint, lowest fingertip and the slowest interior point."""
    times = np.array([t for t, _ in samples])
    q = np.array([[v[n] for n in joints] for _, v in samples])
    travel = np.abs(q[-1] - q[0])
    rates = np.abs(np.diff(q, axis=0)) / np.maximum(np.diff(times), 1e-9)[:, None]
    speed = np.linalg.norm(rates, axis=1)  # whole arm, for finding a stop
    fastest = int(np.argmax(rates.max(axis=0)))
    tips = np.array([tip(chain, v, tip_below)[2] for _, v in samples])
    lines = [f'{name}: {times[-1]:.1f} s, {len(samples)} points, joint travel (rad) '
             + ', '.join(f'{n[-1]}:{d:.2f}' for n, d in zip(joints, travel)),
             f'  fastest joint {joints[fastest][-1]} {rates[:, fastest].max():.2f} rad/s,'
             f' lowest fingertip {(tips.min() - floor_z) * 1000:.0f} mm above the basket floor']
    inner = speed[len(speed) // 10:len(speed) - len(speed) // 10]
    if len(inner):
        lines.append(f'  slowest in the middle {inner.min():.3f} rad/s'
                     f' ({"stops" if inner.min() < 0.01 else "no stop"})')
    return lines


def turn_between(a, b):
    """Rotation angle from rotation a to rotation b, rad."""
    return math.acos(max(-1.0, min(1.0, (np.trace(a.T @ b) - 1.0) / 2.0)))


def search_tiers(options, home_rot):
    """Normal then backup (turn, option index, flip) entries: normal by TCP turn from home_rot,
    backups (narrow openings, rolls) in the given order (ffw_grasp's)."""
    entries = [(turn_between(home_rot, o['rotation'] @ f), oi, flip)
               for oi, o in enumerate(options)
               for flip, f in ((False, np.eye(3)), (True, FLIP))]
    normal = sorted((e for e in entries if not options[e[1]].get('backup')),
                    key=lambda e: (e[0], e[1], e[2]))
    backups = sorted((e for e in entries if options[e[1]].get('backup')),
                     key=lambda e: (e[1], e[0]))
    return normal, backups


PLAN_KINDS = ('empty', 'unsure', 'objects', 'cluster', 'skipped', 'view')  # of a failed ffw_grasp plan


def bounded_arm(arm, start, cfg):
    """Restrict the IK grid for this pick without mutating the shared arm or URDF limits."""
    local = copy.copy(arm)
    excursion = math.radians(cfg.max_excursion_deg)
    local.lower = np.maximum(arm.lower, start - excursion)
    local.upper = np.minimum(arm.upper, start + excursion)
    return local


def lift_arm(arm, joints, pick_start, approach, here, cfg):
    """Keep the original pick origin and subtract motion already used by the approach."""
    origin = np.array([pick_start[n] for n in joints])
    actual = np.array([here[n] for n in joints])
    path = [origin]
    for segment in approach:
        path.extend([q[n] for n in joints] for _, q in trajectory_values(segment, pick_start))
    path.append(actual)
    if not np.isfinite(path).all():
        raise RuntimeError('invalid measured lift start')
    local = bounded_arm(arm, origin, cfg)
    remaining = math.radians(cfg.max_travel_deg) - np.abs(np.diff(path, axis=0)).sum(axis=0)
    for i, name in enumerate(joints):
        if abs(actual[i] - origin[i]) > math.radians(cfg.max_excursion_deg) or remaining[i] < 0:
            raise RuntimeError(f'{name} already exceeds pick motion limits at lift start')
    # Necessary bounds only. Reversals are checked on the complete timed trajectory.
    local.lower = np.maximum(local.lower, actual - remaining)
    local.upper = np.minimum(local.upper, actual + remaining)
    return local


def pick_motion(arm, joints, start, trajectories, cfg):
    """Score all planned samples including the actual start and the lift, in joint order.

    No wrap modulo 2*pi: these are commanded positions of limited revolute joints.
    Penalize peak and mean travel plus the elbow and wrist paths in shoulder coordinates.
    """
    path = [[start[n] for n in joints]]
    for segment in trajectories:
        jt = segment.joint_trajectory
        if (not set(joints).issubset(jt.joint_names)
                or len(set(jt.joint_names)) != len(jt.joint_names)
                or any(len(pt.positions) != len(jt.joint_names) for pt in jt.points)):
            return math.inf, 'incomplete arm trajectory'
        rows = trajectory_values(segment, start)
        if not rows:
            return math.inf, 'empty arm trajectory'
        path.extend([state[n] for n in joints] for _, state in rows)
    q = np.asarray(path)
    if len(q) < 2 or not np.isfinite(q).all():
        return math.inf, 'invalid arm trajectory'
    delta = np.abs(np.diff(q, axis=0))
    travel = delta.sum(axis=0)
    peak = np.abs(q - q[0]).max(axis=0)
    for label, values, limit in (('excursion', peak, cfg.max_excursion_deg),
                                 ('travel', travel, cfg.max_travel_deg)):
        i = int(values.argmax())
        if values[i] > math.radians(limit):
            return math.inf, f'{joints[i]} {label} {math.degrees(values[i]):.1f} > {limit:g} deg'
    # Same shoulder, elbow and wrist offsets as ArmIK.check. Normalize Cartesian
    # path lengths by arm span so that the score is independent of length units.
    r3 = rot(1, q[:, 0]) @ rot(0, q[:, 1]) @ rot(2, q[:, 2])
    elbow = r3 @ arm.c
    wrist = elbow + (r3 @ rot(1, q[:, 3])) @ arm.e
    sweep = sum(np.linalg.norm(np.diff(x, axis=0), axis=1).sum() for x in (elbow, wrist))
    span = np.linalg.norm(arm.c) + np.linalg.norm(arm.e)
    score = delta.max(axis=1).sum() + travel.mean() + travel.max() + sweep / span
    return float(score), ('peak deg ' + np.array2string(np.degrees(peak), precision=1)
                          + ' travel deg ' + np.array2string(np.degrees(travel), precision=1))


def yaw_attempts(entries, clear, backup, window_deg, solved):
    """The caller marks an option solved only after collision and motion checks pass."""
    if not entries:
        return
    window = entries[0][0] + math.radians(window_deg)
    for k, (turn, oi, flip) in enumerate(entries):
        if solved and (backup or turn > window or k >= clear):
            break
        if oi not in solved:
            yield turn, oi, flip


def plan_kind(message):
    """What a failed ffw_grasp plan says to do (PLAN_KINDS); an older message = view."""
    word = message.split(':', 1)[0].strip()
    return word if word in PLAN_KINDS else 'view'


def command_wait(watched_from, now, window=COMMAND_WINDOW):
    """s still to watch the controller topic: the search time already watched counts."""
    return max(0.0, window - (now - watched_from))


def recent_commands(times, now, window=COMMAND_WINDOW):
    """Commands received (monotonic times) within the last window s."""
    return sum(1 for t in times if now - t <= window)


def summary_line(tally, ended):
    """One line for the end of a run: tally counts (picked, empty_hand, switch, replan)."""
    return (f'summary: {tally.get("cycle", 0)} cycles, {tally.get("picked", 0)} picked,'
            f' {tally.get("empty_hand", 0)} empty fingers, {tally.get("switch", 0)} other'
            f' objects after NO SOLUTION, {tally.get("replan", 0)} plans again; ended: {ended}')


class PickTiming:
    """Seconds per phase of one pick request, closed by line() (no ROS here)."""
    PHASES = ('wait', 'search', 'hold', 'open', 'approach', 'close', 'lift')

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.started = clock()
        self.init = None  # s from main entry to the first plan request
        self.plans = []  # s per plan call, frame collection included
        self.spent = dict.fromkeys(self.PHASES, 0.0)

    def mark_init(self):
        if self.init is None:
            self.init = self.clock() - self.started

    @contextlib.contextmanager
    def measure(self, phase):
        """Adds the block's seconds to phase ('plan' = one more plan call), even on errors."""
        begun = self.clock()
        try:
            yield
        finally:
            seconds = self.clock() - begun
            if phase == 'plan':
                self.plans.append(seconds)
            else:
                self.spent[phase] += seconds

    def line(self, result):
        total = self.clock() - self.started
        init = total if self.init is None else self.init
        plan = sum(self.plans)
        calls = f'{len(self.plans)} call' + ('' if len(self.plans) == 1 else 's')
        if len(self.plans) > 1:
            calls += ': ' + ' + '.join(f'{s:.1f}' for s in self.plans)
        other = total - init - plan - sum(self.spent.values())
        parts = [f'init {init:.1f}', f'plan {plan:.1f} ({calls})']
        parts += [f'{name} {self.spent[name]:.1f}' for name in self.PHASES]
        parts.append(f'other {max(other, 0.0):.1f}')  # pose wait, scene, checks, spins
        return f'pick timing: {", ".join(parts)}, total {total:.1f} s, result {result}'


def first_gripper_hit(line, contacts, chunk=GRIPPER_KEYS, first=0):
    """(searched point, contacts(q)) at the first point not '', else None (or line.why).
    One IK solution per point is enough (pose-only contacts): when Line.probe finds one for
    every point, points from line point first on are checked before the ones above it and a
    no-hit line is left for path() to solve; otherwise the line is solved in order as before."""
    probe = None if line.why else line.probe()
    if probe is not None:  # every point reachable: a full solve would not set line.why
        order = sorted(range(len(line.keys)), key=lambda n: line.keys[n] < first)
        for n in order:
            text = contacts(probe[n])
            if text:
                return line.keys[n], text
        return None
    checked = 0
    while not line.why and checked < len(line.keys):
        line.solve(checked + chunk)  # a few points at a time: stops at the first hit
        for n in range(checked, checked if line.why else len(line.layers)):
            text = contacts(line.layers[n][0][0])
            if text:
                if not line.reachable():  # the rest may lack a solution: solve as before
                    line.solve()
                return None if line.why else (line.keys[n], text)
        checked = len(line.layers)
    return None


def limit_margin(chain, joints, values):
    """Smallest distance of an arm joint to its URDF limit, rad."""
    return min(min(values[n] - lo, hi - values[n])
               for n, (lo, hi) in ((n, chain.limits(n)) for n in joints))


def joint_path(joints, start, goal, step=JOINT_STEP):
    """Straight joint-space states start -> goal (start excluded)."""
    count = max(1, int(math.ceil(max(abs(goal[n] - start[n]) for n in joints) / step)))
    return [{**start, **{n: start[n] + (goal[n] - start[n]) * i / count for n in joints}}
            for i in range(1, count + 1)]


def raise_joints(chain, joints, values, height, fixed=''):
    """(n,) least joint change that lifts the TCP of values by height (m), its rotation and joint
    fixed kept, or None when it does not converge."""
    used = [k for k, n in enumerate(joints) if n != fixed]
    target = chain.fk(values)
    target[2, 3] += height
    q0 = np.array([values[n] for n in joints])
    q = q0.copy()
    for _ in range(RAISE_STEPS):
        pose = chain.fk({**values, **dict(zip(joints, q))})
        error = np.concatenate((target[:3, 3] - pose[:3, 3], turn_vector(pose, target)))
        if np.abs(error).max() < RAISE_TOLERANCE:
            return q - q0
        jacobian = np.empty((6, len(joints)))
        for k in used:
            moved = q.copy()
            moved[k] += RAISE_DELTA
            other = chain.fk({**values, **dict(zip(joints, moved))})
            jacobian[:3, k] = (other[:3, 3] - pose[:3, 3]) / RAISE_DELTA
            jacobian[3:, k] = turn_vector(pose, other) / RAISE_DELTA
        q[used] += np.linalg.lstsq(jacobian[:, used], error, rcond=1e-3)[0]
    return None


def turn_vector(a, b):
    """Small rotation (rad, base frame) from pose a to pose b."""
    r = b[:3, :3] @ a[:3, :3].T
    return np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / 2


def raised_path(chain, joints, start, goal, height, margin):
    """joint_path start -> goal with its middle lifted by height (sin^2 along the path, both ends
    kept), or None when the lift has no solution near the middle. A joint that starts within
    margin of its limit (joint 2 at initial pose 3) is not used for the lift."""
    states = joint_path(joints, start, goal)
    if not height:
        return states
    middle = {**start, **{n: (start[n] + goal[n]) / 2 for n in joints}}
    room = {n: min(start[n] - low, high - start[n])
            for n, (low, high) in ((n, chain.limits(n)) for n in joints)}
    tight = min(room, key=room.get)
    change = raise_joints(chain, joints, middle, height, tight if room[tight] < margin else '')
    if change is None:
        return None
    share = [math.sin(math.pi * i / len(states)) ** 2 for i in range(1, len(states) + 1)]
    return [{**s, **{n: s[n] + w * d for n, d in zip(joints, change)}}
            for s, w in zip(states, share)]


def past_limits(chain, joints, states, direct, margin):
    """Name of the first joint that a state takes nearer than margin to its URDF limit and nearer
    than the same state of the direct path, or ''."""
    for n in joints:
        low, high = chain.limits(n)
        for s, d in zip(states, direct):
            least = min(margin, d[n] - low, high - d[n])
            if min(s[n] - low, high - s[n]) < least - LIMIT_SLACK:
                return n
    return ''


def round_corners(joints, states, corners, half=CORNER):
    """Joint states with each corner index replaced by a quadratic Bezier over +-half points
    (tangent at both ends, so the motion need not stop there). Returns (states, changed idx)."""
    q = np.array([[s[n] for n in joints] for s in states])
    changed = []
    for c in corners:
        a, b = c - half, c + half
        if a < 0 or b >= len(q):
            continue
        p0, p1, p2 = q[a].copy(), q[c].copy(), q[b].copy()
        for i in range(a, b + 1):
            t = (i - a) / (b - a)
            q[i] = (1 - t) ** 2 * p0 + 2 * (1 - t) * t * p1 + t ** 2 * p2
            changed.append(i)
    out = [{**s, **dict(zip(joints, row))} for s, row in zip(states, q)]
    return out, changed


def time_path(chain, joints, states, tip_below, speed, accel, limits, dt=SAMPLE_DT):
    """[(t, values, velocities)] along states from rest to rest: each step at the joint and
    fingertip speed limits, then a quintic time scaling so no joint passes them (approx.).
    limits = (joint rad/s, joint rad/s^2, fingertip m/s), scaled by speed and accel."""
    q = np.array([[s[n] for n in joints] for s in states])
    tips = np.array([tip(chain, s, tip_below) for s in states])
    v, a, vc = limits[0] * speed, limits[1] * accel, limits[2] * speed
    seg = np.maximum(np.abs(np.diff(q, axis=0)).max(axis=1) / v,
                     np.linalg.norm(np.diff(tips, axis=0), axis=1) / vc)
    u = np.concatenate(([0.0], np.cumsum(seg)))
    total_u = max(u[-1], 1e-6)
    # quintic: peak rate 1.875 u/T, peak acceleration 5.77 u/T^2 (dq/du <= v)
    duration = max(1.875 * total_u, math.sqrt(5.77 * total_u * v / a), dt)
    times = np.append(np.arange(0.0, duration, dt), duration)
    tau = times / duration
    s = total_u * (10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5)
    pos = np.column_stack([np.interp(s, u, q[:, j]) for j in range(q.shape[1])])
    vel = np.gradient(pos, times, axis=0)
    vel[0] = vel[-1] = 0.0
    return [(float(t), {**states[0], **dict(zip(joints, p))}, list(map(float, w)))
            for t, p, w in zip(times, pos, vel)]


def main(argv=None, hooks=None):
    resources = getattr(hooks, 'resources', None)
    owned = resources is None
    if owned:
        resources = PickResources()
    try:
        return _main(argv, hooks, resources)
    finally:
        resources.end_request()
        if owned:
            resources.close()


def _main(argv, hooks, resources):
    timing = PickTiming()  # One 'pick timing' line per request (server) or plan (command line).
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', default='',
                        help='URDF file (default: the robot_description topic)')
    parser.add_argument('--arm', default='', help='arm file (default: installed arm_r.yaml)')
    parser.add_argument('--config', default='',
                        help='pick settings (default: installed pick.yaml); options below win')
    parser.add_argument('--task', default='', help='ffw_grasp task file (default: installed)')
    parser.add_argument('--calibration', default='',
                        help='ffw_grasp robot calibration file (default: installed)')
    parser.add_argument('--ns', help='ffw_grasp grasp_planner namespace')
    parser.add_argument('--no-plan', action='store_true',
                        help='use the last published poses instead of calling plan')
    parser.add_argument('--above', type=float,
                        help='joint path target this far behind the hover along the finger axis')
    parser.add_argument('--lift', type=float, help='straight up after closing, m')
    parser.add_argument('--speed', type=float, help='velocity scaling 0-1')
    parser.add_argument('--accel', type=float, help='acceleration scaling 0-1')
    parser.add_argument('--turn-window', type=float,
                        help='deg: grasp options turned up to this much more than the least'
                             ' turned one are compared by joint travel and arm sweep')
    parser.add_argument('--budget', type=float,
                        help='s of approach search before giving up (stops early on success)')
    parser.add_argument('--verbose', action='store_true', help='print every tried combination')
    parser.add_argument('--allow-finger-walls', action='store_true',
                        help='fingers may touch the basket walls (default: they may not)')
    parser.add_argument('--no-finger-boxes', action='store_true',
                        help='no attached finger extension (after the URDF fingers are updated)')
    parser.add_argument('--run', action='store_true', help='move the arm (plan only without it)')
    parser.add_argument('--step', action='store_true', help='with --run: ask before every motion')
    parser.add_argument('--put-back', action='store_true',
                        help='with --run: after holding, put the object back and return')
    parser.add_argument('--release-home', action='store_true',
                        help='with --run: after holding, release up there and return to HOME')
    parser.add_argument('--cycles', type=int, default=1,
                        help='with --release-home: picks in a row (0 = until one fails or Ctrl+C)')
    parser.add_argument('--hold', type=float,
                        help='s held up before --put-back or --release-home')
    parser.add_argument('--table', default='',
                        help='gripper opening table (default: installed gripper_table.yaml)')
    parser.add_argument('--gripper-time', type=float,
                        help='s to open or close (default: the gripper table file)')
    parser.add_argument('--check-state', action='store_true',
                        help="only compare move_group's robot state with /joint_states and exit")
    parser.add_argument('--home', action='store_true',
                        help='only take the arm to HOME (up first; asks before each move)')
    parser.add_argument('--home-lift', type=float,
                        help='m straight up before --home and --release-home go to HOME'
                             ' (0 = none)')
    parser.add_argument('--gripper', type=float, default=None,
                        help='only move the gripper to this joint value (rad, 0 = open) and exit')
    parser.add_argument('--close-joint', type=float,
                        help='gripper close command, rad (default: the gripper table file)')
    args = parser.parse_args(argv)
    if args.release_home and (args.put_back or not args.run):
        parser.error('--release-home needs --run and excludes --put-back')
    if args.cycles != 1 and (not args.release_home or args.no_plan):
        parser.error('--cycles needs --release-home and a new plan each cycle (no --no-plan)')

    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from geometry_msgs.msg import Pose, PoseArray, PoseStamped
    from moveit_msgs.action import ExecuteTrajectory, MoveGroup, MoveGroupSequence
    from moveit_msgs.msg import (
        AttachedCollisionObject, CollisionObject, Constraints, DisplayTrajectory,
        JointConstraint, MotionPlanRequest, MotionSequenceItem, PlanningScene, RobotState,
        RobotTrajectory)
    from moveit_msgs.msg import AllowedCollisionEntry, PlanningSceneComponents
    from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import Float64, Float64MultiArray, Int32, String
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from visualization_msgs.msg import Marker, MarkerArray
    from ffw_grasp.grasp_planner import matrix_to_quat

    from ament_index_python.packages import get_package_share_directory

    def installed(package, name):
        return os.path.join(get_package_share_directory(package), 'config', name)
    args.arm = args.arm or installed('ffw_pick', 'arm_r.yaml')
    args.config = args.config or installed('ffw_pick', 'pick.yaml')
    args.table = args.table or installed('ffw_pick', 'gripper_table.yaml')
    args.task = args.task or installed('ffw_grasp', 'dynamixel_top_grasp.yaml')
    args.calibration = args.calibration or installed('ffw_grasp', 'robot_calibration.yaml')
    try:
        arm_cfg = from_file(ArmConfig, args.arm)
        pick_cfg = from_file(PickConfig, args.config)
        gripper = load_gripper(args.table)
        # this robot's calibration wins over a task file that still has it
        task = {**ros_parameters(args.task), **ros_parameters(args.calibration)}
        require(task, TASK_KEYS, f'{args.task} + {args.calibration}')
    except (OSError, ValueError, KeyError) as error:
        if hooks:
            hooks.message = str(error)
            hooks.error_code = 'CONFIGURATION_ERROR'
        print(f'settings: {error}')
        return 1
    for name in COMMAND_LINE:
        if getattr(args, name) is None:
            setattr(args, name, getattr(pick_cfg, name))
    if args.gripper_time is None:
        args.gripper_time = gripper.move_time
    if args.close_joint is None:
        args.close_joint = gripper.close_command
    tip_below = task['tip_below_end_effector']
    arm_joints, home_pose = list(arm_cfg.arm_joints), list(arm_cfg.home)
    finger_parts = [FINGER_OBJECT] + list(arm_cfg.finger_links)

    resources.start(signal_handlers=hooks is None)
    ros_context, node, worker_executor = resources.context, resources.node, resources.executor
    got, poses = {}, {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    if args.urdf:
        with open(args.urdf) as f:
            urdf = f.read()
    else:  # what robot_state_publisher (bringup) holds now
        resources.subscribe(String, DESCRIPTION_TOPIC,
                            lambda m: got.update(urdf=m.data), latched)
        end = time.time() + 5.0
        while 'urdf' not in got and time.time() < end:
            worker_executor.spin_once(timeout_sec=0.1)
        if 'urdf' not in got:
            if hooks:
                hooks.error_code = 'ROBOT_DESCRIPTION_UNAVAILABLE'
                hooks.message = f'No {DESCRIPTION_TOPIC}; bringup must publish the robot model'
            print(f'no {DESCRIPTION_TOPIC}: is bringup running? (or give --urdf)')
            return 1
        urdf = got.pop('urdf')
    # The standalone CLI can also load the shared model. Never attach a second extension.
    if 'demo_extension_0' in urdf:
        args.no_finger_boxes = True
    chain = Chain(urdf, arm_cfg.base_frame, arm_cfg.end_effector_link)
    arm = ArmIK(chain, arm_joints, margin=arm_cfg.joint_margin)
    # joint speed from the URDF, acceleration and fingertip speed from the arm file
    limits = (min(chain.velocity(n) for n in arm_joints), arm_cfg.max_acceleration,
              arm_cfg.max_fingertip_speed)
    robot_links = urdf_links(urdf)
    wrist_part = urdf_links(urdf, arm_cfg.wrist_link) | {FINGER_OBJECT}
    home_rot = chain.fk(dict(zip(arm_joints, home_pose)))[:3, :3]
    if args.verbose:
        print(f'settings: arm {args.arm}, pick {args.config}, gripper {args.table}, task'
              f' {args.task}, calibration {args.calibration}; joint limits {limits[0]:.2f} rad/s'
              f' {limits[1]:.2f} rad/s^2, fingertip {limits[2]:.2f} m/s')
    from rclpy.qos import qos_profile_sensor_data

    def receive_joints(message):
        got.setdefault('joints', {}).update(zip(message.name, message.position))
        now = time.monotonic()
        for name in message.name:
            got.setdefault('joint_times', {})[name] = now
    resources.subscribe(JointState, '/joint_states', receive_joints, qos_profile_sensor_data)
    for name in ('grasp', 'hover', 'basket'):
        resources.subscribe(PoseStamped, f'{args.ns}/{name}_pose',
                            (lambda key: lambda m: poses.update({key: m}))(name), latched)
    resources.subscribe(Float64, f'{args.ns}/gripper_opening',
                        lambda m: got.update(opening=m.data), latched)
    resources.subscribe(PoseArray, f'{args.ns}/grasp_candidates',
                        lambda m: got.update(candidates=m), latched)
    resources.subscribe(Float64MultiArray, f'{args.ns}/grasp_candidate_info',
                        lambda m: got.update(info=list(m.data)), latched)
    # object boxes and the basket ceiling: only logged against the chosen path (clearance_line)
    resources.subscribe(MarkerArray, f'{args.ns}/scene_objects',
                        lambda m: got.update(scene=m), latched)
    plan_client = resources.client(Trigger, f'{args.ns}/plan')
    skip_client = resources.client(Trigger, f'{args.ns}/skip_last')
    clear_client = resources.client(Trigger, f'{args.ns}/clear_skips')
    scene_client = resources.client(ApplyPlanningScene, '/apply_planning_scene')
    get_scene_client = resources.client(GetPlanningScene, '/get_planning_scene')
    valid_client = resources.client(GetStateValidity, '/check_state_validity')
    sequence = resources.action(MoveGroupSequence, '/sequence_move_group')
    move_group = resources.action(MoveGroup, '/move_action')
    display = resources.publisher(DisplayTrajectory, '/display_planned_path', 1)
    selected_pub = resources.publisher(Int32, f'{args.ns}/selected_option', 10)
    execute = resources.action(ExecuteTrajectory, '/execute_trajectory')
    follow = resources.action(FollowJointTrajectory, arm_cfg.gripper_action)
    active = {}  # goal handle of the motion running now, cancelled on Ctrl+C
    commands = []  # receive times of other arm controller commands (movej, teleoperation)
    resources.subscribe(JointTrajectory, arm_cfg.controller_topic,
                        lambda m: commands.append(time.monotonic()), 10)
    scene_opening = {}  # finger boxes currently in the scene
    finger_state = {}  # URDF fingers: gripper joint value collision checks use ('value')
    spent = {'checks': 0, 'check_s': 0.0, 'scene_s': 0.0, 'resent': 0,
             'rim_s': 0.0, 'rim_calls': 0, 'rim_states': 0, 'fk_s': 0.0}  # collision checks, scene, rim gap
    finger_cache = {}  # opening -> finger boxes (fingers_at)

    def spin(seconds, until=lambda: False, check_cancel=True):
        end = time.monotonic() + seconds
        while rclpy.ok(context=ros_context) and time.monotonic() < end and not until():
            if hooks and check_cancel:
                hooks.check_cancel()
            worker_executor.spin_once(timeout_sec=0.05)

    def cancel_active():
        handle = active.get('handle')
        if handle is None:
            return not (hooks and not hooks.stop_confirmed)
        handle.cancel_goal_async()
        done = active.get('result') or handle.get_result_async()
        spin(5.0, done.done, check_cancel=False)
        if not done.done() or done.result() is None:
            return False
        active.clear()
        return True

    def call(client, request, seconds=10.0):
        future = client.call_async(request)
        try:
            spin(seconds, future.done)
        finally:
            if hooks and client is scene_client and not future.done():
                hooks.error_code = 'SCENE_UNCONFIRMED'
                hooks.message = 'Planning-scene update outcome is unknown'
            if not future.done():
                client.remove_pending_request(future)
        return future.result()

    def current():
        stale = [n for n in chain.moving() if time.monotonic() - got.get('joint_times', {}).get(n, 0) > 1.0]
        if stale:
            raise RuntimeError(f'Stale joint feedback: {stale}')
        return {n: got['joints'][n] for n in chain.moving()}

    def gripper_now():
        return got.get('joints', {}).get(arm_cfg.gripper_joint, float('nan'))

    def pose(position, rotation):
        p = Pose()
        p.position.x, p.position.y, p.position.z = map(float, position)
        o = p.orientation
        o.x, o.y, o.z, o.w = matrix_to_quat(rotation)
        return p

    def box(dims):
        return SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(d) for d in dims])

    def apply_scene(basket_position, basket_rotation, opening):
        """Basket, table and the finger boxes for opening."""
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        for name, dims, center, rotation in basket_boxes(task):
            obj = CollisionObject(id=f'basket_{name}', operation=CollisionObject.ADD)
            obj.header.frame_id = arm_cfg.base_frame
            obj.pose = pose(basket_position + basket_rotation @ center,
                            basket_rotation @ rotation)
            obj.primitives = [box(dims)]
            obj.primitive_poses = [pose(np.zeros(3), np.eye(3))]
            scene.world.collision_objects.append(obj)
        fingers = AttachedCollisionObject(link_name=arm_cfg.end_effector_link,
                                          touch_links=list(arm_cfg.touch_links))
        fingers.object.id = FINGER_OBJECT
        fingers.object.header.frame_id = arm_cfg.end_effector_link
        if args.no_finger_boxes:  # the URDF fingers already have the real length
            fingers.object.operation = CollisionObject.REMOVE
        else:
            fingers.object.operation = CollisionObject.ADD
            for dims, center in finger_boxes(task, opening):
                fingers.object.primitives.append(box(dims))
                fingers.object.primitive_poses.append(pose(center, np.eye(3)))
        scene.robot_state.attached_collision_objects = [fingers]
        result = call(scene_client, ApplyPlanningScene.Request(scene=scene))
        if result is None or not result.success:
            return False
        return finger_walls(args.allow_finger_walls)

    def state_mismatch():
        """'' if move_group's robot state matches /joint_states on the lift and arm joints
        (collision checks use its state, our IK uses /joint_states), else what differs."""
        if not get_scene_client.wait_for_service(timeout_sec=5.0):
            return 'no /get_planning_scene: is move_group running?'
        spin(2.0, lambda: 'joints' in got)
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ROBOT_STATE
        result = call(get_scene_client, request)
        if result is None:
            return 'no answer from /get_planning_scene'
        js = result.scene.robot_state.joint_state
        theirs = dict(zip(js.name, js.position))
        ours = got.get('joints', {})
        rows = []
        for n in chain.moving():
            if n not in theirs or n not in ours:
                rows.append(f'{n}: move_group {theirs.get(n, "missing")}, joint_states'
                            f' {ours.get(n, "missing")}')
            elif abs(theirs[n] - ours[n]) > pick_cfg.state_tolerance:
                rows.append(f'{n}: move_group {theirs[n]:+.3f}, joint_states {ours[n]:+.3f}')
        return '; '.join(rows)

    def finger_walls(allowed):
        """Finger-wall contacts allowed or not in move_group's collision matrix, written both
        ways when they differ (move_group keeps what an earlier run set). Checked by default.
        The whole matrix is sent back (a diff
        replaces it)."""
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        result = call(get_scene_client, request)
        if result is None:
            return False
        acm = result.scene.allowed_collision_matrix
        known = len(acm.entry_names)
        walls = [f'basket_{n}' for n, *_ in basket_boxes(task) if n.startswith(WALL_BOXES)]
        for name in finger_parts + walls:
            if name not in acm.entry_names:
                for row in acm.entry_values:
                    row.enabled.append(False)
                acm.entry_names.append(name)
                acm.entry_values.append(AllowedCollisionEntry(
                    enabled=[False] * len(acm.entry_names)))
        index = {n: i for i, n in enumerate(acm.entry_names)}
        changed = len(acm.entry_names) != known  # names added above
        for f in finger_parts:
            for w in walls:
                for a, b in ((f, w), (w, f)):
                    changed |= acm.entry_values[index[a]].enabled[index[b]] != allowed
                    acm.entry_values[index[a]].enabled[index[b]] = allowed
        if not changed:  # no write: a stale whole-matrix write could undo another node's entries
            return True
        scene = PlanningScene(is_diff=True, allowed_collision_matrix=acm)
        scene.robot_state.is_diff = True
        result = call(scene_client, ApplyPlanningScene.Request(scene=scene))
        return result is not None and result.success

    def fingers_for(opening, force=False):
        """Finger boxes in the scene match this opening (the scene is re-applied if not)."""
        if args.no_finger_boxes:  # URDF fingers: checked at the joint the gripper opens to
            finger_state['value'] = joint_for(gripper.table, opening)
        if force or scene_opening.get('value') != round(opening, 4):
            started = time.time()
            if not apply_scene(scene_opening['basket'][0], scene_opening['basket'][1], opening):
                raise RuntimeError('planning scene not applied')
            scene_opening['value'] = round(opening, 4)
            spent['scene_s'] += time.time() - started

    def joint_goal(values):
        c = Constraints()
        c.joint_constraints = [JointConstraint(joint_name=n, position=float(values[n]),
                                               tolerance_above=1e-3, tolerance_below=1e-3,
                                               weight=1.0) for n in arm_joints]
        return c

    def state_of(values):
        s = RobotState(is_diff=True)
        s.joint_state.name = list(arm_joints)
        s.joint_state.position = [float(values[n]) for n in arm_joints]
        return s

    def request(planner, goal, start=None, pipeline=PILZ):
        r = MotionPlanRequest(group_name=arm_cfg.group, pipeline_id=pipeline, planner_id=planner,
                              num_planning_attempts=1, allowed_planning_time=3.0,
                              max_velocity_scaling_factor=args.speed,
                              max_acceleration_scaling_factor=args.accel)
        r.goal_constraints = [goal]
        if start is not None:
            r.start_state = start
        return r

    def action_result(client, goal, seconds, label):
        if hooks:
            hooks.check_cancel()
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f'{label}: no action server (is move_group running?)')
        moving = client is execute or client is follow
        if hooks and moving:
            hooks.motion_started = True
            hooks.stop_confirmed = False
            hooks.phase(label.upper().replace(' ', '_'), label)
        send = client.send_goal_async(goal)
        # A pending acceptance must be resolved before cancellation can target its handle.
        spin(5.0, send.done, check_cancel=False)
        if not send.done():
            raise RuntimeError(f'{label}: goal acceptance unknown')
        handle = send.result()
        if handle is None or not handle.accepted:
            if hooks and moving:
                hooks.stop_confirmed = True
            raise RuntimeError(f'{label}: goal rejected')
        active['handle'] = handle
        done = handle.get_result_async()
        active['result'] = done
        spin(seconds, done.done)
        if not done.done() or done.result() is None:
            confirmed = cancel_active()
            if hooks:
                hooks.stop_confirmed = confirmed
            raise RuntimeError(f'{label}: timed out; stop confirmed={confirmed}')
        active.clear()
        if hooks and moving:
            hooks.stop_confirmed = True
        return done.result().result

    def plan_sequence(items, start=None):
        """Pilz [(request, blend radius)] -> (RobotTrajectory, None) or (None, reason)."""
        goal = MoveGroupSequence.Goal()
        goal.request.items = [MotionSequenceItem(req=r, blend_radius=float(b)) for r, b in items]
        goal.request.items[0].req.start_state = start or RobotState(is_diff=True)
        goal.planning_options.plan_only = True
        result = action_result(sequence, goal, 30.0, 'Pilz')
        response = result.response
        if response.error_code.val != 1 or not response.planned_trajectories:
            return None, f'Pilz error {response.error_code.val} (see move_group log)'
        return response.planned_trajectories[0], None

    def plan_ompl(goal_values, start=None, seconds=3.0):
        goal = MoveGroup.Goal()
        goal.request = request('', joint_goal(goal_values), start, pipeline='ompl')
        goal.request.allowed_planning_time = float(seconds)
        goal.request.start_state = start or RobotState(is_diff=True)
        goal.planning_options.plan_only = True
        result = action_result(move_group, goal, 30.0, 'OMPL')
        if result.error_code.val != 1:
            return None, f'OMPL error {result.error_code.val}'
        return result.planned_trajectory, None

    def checked_state(values, finger=None):
        """state_of plus the gripper joint (finger, else finger_state) for URDF fingers; without
        it move_group would check the fingers where the gripper is now."""
        s = state_of(values)
        value = finger_state.get('value') if finger is None else finger
        if value is not None:
            s.joint_state.name = list(arm_joints) + [arm_cfg.gripper_joint]
            s.joint_state.position = [float(values[n]) for n in arm_joints] + [float(value)]
        return s

    def first_bad(states, coarse=4, finger=None):
        """(index, 'pct%: link - object', contact pairs) of the first state move_group finds in
        collision, or (None, '', []). Every coarse-th state first (a collision usually shows
        there), then the rest. finger: gripper joint value checked (default finger_state).
        CHECK_BATCH requests are sent at once and read in order (same verdict as one by one)."""
        order = list(range(0, len(states), coarse)) + [i for i in range(len(states)) if i % coarse]

        def request(i):
            return GetStateValidity.Request(robot_state=checked_state(states[i], finger),
                                            group_name=arm_cfg.group)
        for at in range(0, len(order), CHECK_BATCH):
            batch = order[at:at + CHECK_BATCH]
            started = time.time()
            futures = [valid_client.call_async(request(i)) for i in batch]
            try:
                spin(CHECK_WAIT, lambda: all(f.done() for f in futures))
            finally:
                for f in futures:
                    if not f.done():
                        valid_client.remove_pending_request(f)
            spent['checks'] += len(batch)
            try:
                for i, f in zip(batch, futures):
                    if f.done():
                        result = f.result()
                    else:  # dropped: asked again on its own
                        spent['resent'] += 1
                        result = call(valid_client, request(i))
                    if result is None:
                        return i, 'no answer from /check_state_validity', []
                    if not result.valid:
                        pairs = sorted({(c.contact_body_1, c.contact_body_2)
                                        for c in result.contacts})
                        names = ', '.join(f'{a} - {b}' for a, b in pairs) or 'invalid'
                        return i, f'{i * 100 // max(len(states) - 1, 1)}%: {names}', pairs
            finally:
                spent['check_s'] += time.time() - started
        return None, '', []

    def bad_states(states, coarse=4):
        return first_bad(states, coarse)[1]

    def pose_only(pairs):
        """True when a contact is between the wrist part (link 7 and below, finger boxes) and
        the world: it is there for every IK solution of that fingertip pose."""
        return any(
            (a in wrist_part or a not in robot_links) and (b in wrist_part or b not in robot_links)
            and (a in wrist_part or b in wrist_part) for a, b in pairs)

    def joints_of(values):
        return np.array([values[n] for n in arm_joints])

    def with_arm(base, q):
        return {**base, **dict(zip(arm_joints, map(float, q)))}

    def traj_states(traj, base):
        return [v for _, v in trajectory_values(traj, base)]

    def own_trajectory(states):
        return sampled_trajectory(time_path(chain, arm_joints, states, tip_below, args.speed,
                                            args.accel, limits))

    def sampled_trajectory(samples):
        out = RobotTrajectory()
        out.joint_trajectory.joint_names = list(arm_joints)
        for t, values, vel in samples:
            p = JointTrajectoryPoint(positions=[float(values[n]) for n in arm_joints],
                                     velocities=vel)
            p.time_from_start.sec = int(t)
            p.time_from_start.nanosec = int((t % 1) * 1e9)
            out.joint_trajectory.points.append(p)
        return out

    def own_path(parts, start):
        """One rest-to-rest trajectory through [states...] parts, corners between parts rounded;
        the rounded states are collision checked here (the parts were checked by the caller)."""
        states, corners = [start], []
        for part in parts:
            states += part
            corners.append(len(states) - len(part) - 1)
        states, changed = round_corners(arm_joints, states, corners[1:])
        bad = bad_states([states[i] for i in sorted(set(changed))], coarse=1)
        if bad:
            return None, f'rounded corner collides {bad}'
        return own_trajectory(states), None

    def free_path(line, base, fixed, deadline, bound=math.inf):
        """Least-motion path of line (analytic_ik.Line) from base, colliding solutions left out
        until one passes: (states, '') or (None, why). Given up (not checked) once the line's
        searched cost cannot beat bound."""
        start = joints_of(base)
        for _ in range(BAN_TRIES):
            path, why = line.path(start, fixed, LINE_JUMP, bound + BOUND_SLACK)
            if why == 'over bound':
                return None, f'skipped: IK motion cost {line.cost:.2f}'
            if path is None:
                return None, why
            states = [with_arm(base, q) for q in path]
            i, text, pairs = first_bad(states)
            if i is None:
                return states, ''
            if pose_only(pairs):  # another arm solution puts the fingers in the same place
                return None, f'collides {text} (the gripper itself: every arm solution)'
            if time.time() > deadline:
                return None, f'collides {text} (search budget used up)'
            line.ban(i, lambda q: bool(bad_states([with_arm(base, q)], coarse=1)))
        return None, f'collides {text} ({BAN_TRIES} colliding solutions left out)'

    def plan_line(start_values, end_position, rotation, label, *, lift_solver=None):
        """Straight fingertip line from start_values, least joint motion (analytic IK). Checked."""
        points = line_points(chain.fk(start_values)[:3, 3], end_position, LINE_STEP)[1:]
        line = (Line(arm, start_values, points, rotation) if lift_solver is None else
                Line(lift_solver, start_values, points, rotation, mean_weight=1.))
        states, why = free_path(line, start_values, True, time.time() + args.budget)
        if states is None:
            raise RuntimeError(f'{label}: {why}')
        return own_trajectory([start_values] + states), 'analytic IK line'

    def plan_home(here, outbound=None):
        """Segments from here to HOME: Pilz PTP, own joint path, back the way the approach came
        (outbound = its joint states HOME -> above, ending at above), else OMPL; all checked.
        RuntimeError names why each one failed."""
        home = {**here, **dict(zip(arm_joints, home_pose))}
        reasons = []
        traj, why = plan_sequence([(request('PTP', joint_goal(home)), 0.0)])
        bad = bad_states(traj_states(traj, here)) if traj is not None else ''
        if traj is not None and not bad:
            return [traj]
        reasons.append(f'PTP: {why or "collides " + bad}')
        joints = joint_path(arm_joints, here, home)
        bad = bad_states(joints)
        if not bad:
            return [own_trajectory([here] + joints)]
        reasons.append(f'joint path: collides {bad}')
        if outbound:
            # to the approach's line start, then its joint path backwards: passed once already
            back = [{**here, **{n: v[n] for n in arm_joints}}
                    for v in list(reversed(outbound[:-1]))] + [home]
            to_above = joint_path(arm_joints, here, {**here, **{n: outbound[-1][n]
                                                               for n in arm_joints}})
            bad = bad_states(to_above + back)
            traj, why = (None, f'collides {bad}') if bad else own_path([to_above, back], here)
            if traj is not None:
                return [traj]
            reasons.append(f'back the way it came: {why}')
        for _ in range(2):
            traj, why = plan_ompl(home, state_of(here), seconds=10.0)
            bad = bad_states(traj_states(traj, here)) if traj is not None else ''
            if traj is not None and not bad:
                return [traj]
            reasons.append(f'OMPL: {why or "collides " + bad}')
        raise RuntimeError('no path back to HOME (' + '; '.join(reasons) + ')')

    def ask(text, always=False):
        if hooks:
            hooks.check_cancel()
            return
        if (args.step or always) and input(
                f'{text} [Enter = go, q = stop] ').strip().lower() == 'q':
            raise KeyboardInterrupt

    def go_home():
        """--home: straight up, then HOME (both checked in the current planning scene)."""
        spin(2.0, lambda: 'joints' in got)
        here = current()
        off = max(abs(here[n] - h) for n, h in zip(arm_joints, home_pose))
        if off <= arm_cfg.home_tolerance:
            print(f'already at HOME ({off:.3f} rad)')
            return 0
        if not valid_client.wait_for_service(timeout_sec=5.0):
            print('no /check_state_validity: is move_group running?')
            return 1
        commands.clear()
        spin(1.0)
        if commands:
            print(f'{len(commands)} commands/s arrive on {arm_cfg.controller_topic}: stop it first')
            return 1
        print(f'the arm is {off:.2f} rad from HOME; the scene is whatever move_group holds now')
        if args.home_lift > 0:
            pose = chain.fk(here)
            up, how = plan_line(here, pose[:3, 3] + np.array([0.0, 0.0, args.home_lift]),
                                pose[:3, :3], 'up')
            display.publish(DisplayTrajectory(trajectory=[up], trajectory_start=state_of(here)))
            ask(f'straight up {args.home_lift * 100:.0f} cm ({how})?', always=True)
            run_trajectory(up, 'up')
        segments = plan_home(current())
        display.publish(DisplayTrajectory(trajectory=segments,
                                          trajectory_start=state_of(current())))
        for i, seg in enumerate(segments, 1):
            ask(f'to HOME {i}/{len(segments)}?', always=True)
            run_trajectory(seg, f'to HOME {i}/{len(segments)}')
        print('at HOME')
        return 0

    def run_trajectory(traj, label):
        end = traj.joint_trajectory.points[-1].time_from_start
        seconds = end.sec + end.nanosec * 1e-9
        if hooks:
            # The planned end lets TaskManager prepare the next stage during this motion.
            last = traj.joint_trajectory.points[-1].positions
            hooks.phase(label.upper().replace(' ', '_'), f'{seconds:.1f} s',
                        traj.joint_trajectory.joint_names, last)
        print(f'{label} ({seconds:.1f} s)')
        result = action_result(execute, ExecuteTrajectory.Goal(trajectory=traj), seconds + 10.0,
                               label)
        if result.error_code.val != 1:
            raise RuntimeError(f'{label}: MoveIt execution error code {result.error_code.val}')

    def gripper_in_approach(approach, how, open_joint, now):
        """approach with the gripper opening during its first gripper_time s (one controller
        drives both: a separate gripper goal would preempt the arm), or None: open first.
        The rest was checked at open_joint; the opening part is checked at the wider end."""
        start = gripper_now()
        seconds = args.gripper_time
        seg = approach[0]
        end = seg.joint_trajectory.points[-1].time_from_start
        if (not args.no_finger_boxes or how.startswith('OMPL') or not math.isfinite(start)
                or end.sec + end.nanosec * 1e-9 < 2 * seconds):
            return None
        wide = min(start, open_joint)  # smaller joint = wider fingers
        if wide < open_joint - 1e-3:
            early = [v for t, v in trajectory_values(seg, now) if t <= seconds + 0.1]
            bad = first_bad(early, finger=wide)[1]
            if bad:
                note(f'gripper opening during the approach collides ({bad}): opening first')
                return None
        merged = copy.deepcopy(seg)
        add_joint_ramp(merged.joint_trajectory, arm_cfg.gripper_joint, start, open_joint, seconds)
        note(f'gripper {start:.3f} -> {open_joint:.3f} rad during the first {seconds:.1f} s'
             ' of the approach')
        return [merged] + approach[1:]

    def run_gripper(value, label):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [arm_cfg.gripper_joint]
        point = JointTrajectoryPoint(positions=[float(value)])
        point.time_from_start.sec = int(args.gripper_time)
        point.time_from_start.nanosec = int((args.gripper_time % 1) * 1e9)
        goal.trajectory.points = [point]
        print(f'{label}: gripper -> {value:.3f} rad ({args.gripper_time:.1f} s)')
        result = action_result(follow, goal, args.gripper_time + 5.0, label)
        if result.error_code != 0:  # a held object can stop the fingers early: report only
            print(f'  note: gripper result {result.error_code} {result.error_string}')
        spin(0.3)

    def read_options():
        """Grasp options from grasp_candidates (+ info rows), else the single grasp_pose."""
        cands, info = got.get('candidates'), got.get('info', [])
        out = []
        if cands is not None and cands.header.stamp == poses['grasp'].header.stamp \
                and len(info) in (n * len(cands.poses) for n in (4, 5, 6)):
            width = len(info) // max(len(cands.poses), 1)  # 4 = before rolls, 5 = before backups
            if width < 6:
                print('note: grasp_candidate_info is an older format: restart pick_demo')
            for i, p in enumerate(cands.poses):
                position, rotation = pose_parts(PoseStamped(pose=p))
                row = list(info[width * i:width * i + width]) + [0.0] * (6 - width)
                opening, tilt, name, turn, roll, backup = row
                backup = bool(backup) or bool(roll)  # older rows: rolls were the backups
                out.append({'index': i, 'position': position, 'rotation': rotation,
                            'opening': opening,
                            'label': f'{"AB"[int(name)]} tilt {math.degrees(tilt):.0f}'
                            + (f' roll {math.degrees(roll):+.0f}' if roll else '')
                            + (f' open {opening * 1000:.0f}' if backup and not roll else ''),
                            'turn': turn, 'roll': roll, 'backup': backup})
        if not out:
            position, rotation = pose_parts(poses['grasp'])
            tilt = math.degrees(math.acos(np.clip(rotation[2, 2], -1, 1)))
            out.append({'index': 0, 'position': position, 'rotation': rotation,
                        'opening': got['opening'],
                        'label': f'grasp_pose tilt {tilt:.0f}', 'turn': 0.0})
        for o in out:
            o['hover'] = o['position'] + task['hover_height'] * o['rotation'][:, 2]
        return out

    def gripper_blocked(line, base, first=0):
        """(point index, contacts) of a searched point where the gripper itself hits the scene
        (one IK solution tells: every other one puts it in the same place), or None. Points
        from first on are checked first (first_gripper_hit); see line.why after."""
        def contacts(q):
            i, text, pairs = first_bad([with_arm(base, q)], coarse=1)
            return text.split(': ', 1)[-1] if i is not None and pose_only(pairs) else ''
        return first_gripper_hit(line, contacts, first=first)

    def try_approach(option, rotation, now, lift, deadline, bound=math.inf):
        """(found, why, ompl) for one grasp option at one gripper yaw. found = (segments, how,
        grasp values, lift trajectory or None, joint motion): joint path to the line start,
        then straight to the grasp (and lift m straight up), least joint motion first; line
        starts whose joint path collides are left out (START_TRIES of them). ompl = (target,
        states, grasp index) of the first such line (OMPL may go around). Skipped when it
        cannot beat the motion score bound. why and how end with where the time went."""
        started, before, lines = time.time(), dict(spent), []

        def timing():
            ik = sum(ln.times['ik'] for ln in lines)
            paths = sum(ln.times['search'] + ln.times['fill'] + ln.times['smooth']
                        for ln in lines)
            return (f' [{time.time() - started:.1f} s: IK {ik:.1f}, paths {paths:.1f},'
                    f' {spent["checks"] - before["checks"]} checks'
                    f' {spent["check_s"] - before["check_s"]:.1f}'
                    + (f' ({spent["resent"] - before["resent"]} resent)'
                       if spent['resent'] > before['resent'] else '')
                    + f', rim {spent["rim_s"] - before["rim_s"]:.1f}'
                    + f' ({spent["rim_calls"] - before["rim_calls"]} paths,'
                    + f' {spent["rim_states"] - before["rim_states"]} states,'
                    + f' FK {spent["fk_s"] - before["fk_s"]:.2f} s)'
                    + f', scene {spent["scene_s"] - before["scene_s"]:.1f}]')
        found, why, ompl = attempt(option, rotation, now, lift, deadline, bound, lines)
        if found:
            return (found[0], found[1] + timing()) + found[2:], '', ompl
        return None, why + timing(), ompl

    def fingers_at(opening):
        """URDF collisions and any legacy scene attachment at this opening, in TCP."""
        if opening not in finger_cache:
            found = link_boxes(urdf, arm_cfg.wrist_link, arm_cfg.end_effector_link,
                               arm_cfg.finger_links,
                               {arm_cfg.gripper_joint: joint_for(gripper.table, opening)})
            if not args.no_finger_boxes:
                boxes = finger_boxes(task, opening)
                found.append((np.eye(3), np.array([c for _, c in boxes]),
                              np.array([d for d, _ in boxes]) / 2))
            if not found:
                raise ValueError('No URDF finger collision geometry')
            finger_cache[opening] = found
        return finger_cache[opening]

    def rim_gap(states, opening):
        """path_gap of joint states at this opening; its time counts in spent."""
        started = time.monotonic()
        poses = [chain.fk(s) for s in states]
        spent['fk_s'] += time.monotonic() - started
        gap = path_gap(poses, fingers_at(opening), scene_opening['basket'], task)
        spent['rim_s'] += time.monotonic() - started
        spent['rim_calls'] += 1
        spent['rim_states'] += len(poses)
        return gap

    def path_to(goal, now, opening):
        """(states, 'raised .., rim gap ..', '') of the first of rim_raises whose joint path to
        goal keeps the limits, rim_margin and no contact, or (None, '', why of each)."""
        direct, reasons = joint_path(arm_joints, now, goal), []
        for height in pick_cfg.rim_raises:
            name = f'raised {height * 100:.0f} cm'
            states = raised_path(chain, arm_joints, now, goal, height, arm_cfg.joint_margin)
            if states is None:
                reasons.append(f'{name}: no solution')
                continue
            limit = past_limits(chain, arm_joints, states, direct, arm_cfg.joint_margin)
            if limit:
                reasons.append(f'{name}: {limit} too near its limit')
                continue
            gap = rim_gap(states, opening)
            if gap < pick_cfg.rim_margin:
                reasons.append(f'{name}: rim gap {gap * 1000:.0f} mm')
                continue
            text = first_bad(states)[1]
            if text:
                reasons.append(f'{name}: collides {text}')
                continue
            return states, f'{name}, rim gap {gap * 1000:.0f} mm', ''
        return None, '', ', '.join(reasons)

    def attempt(option, rotation, now, lift, deadline, bound, lines):
        """try_approach without the timing."""
        fingers_for(option['opening'])
        grasp, z = option['position'], rotation[:, 2]
        why, ompl = '', None
        start = joints_of(now)

        def start_collides(q):
            # Line.ban may probe many adjacent IK solutions within one attempt.
            # Stop expanding the ban at the deadline. No unchecked path is accepted.
            if hooks:
                hooks.check_cancel()
            if time.time() >= deadline:
                return False
            return path_to(with_arm(now, q), now, option['opening'])[0] is None
        for target, begin in (('above', option['hover'] + args.above * z),
                              ('hover', option['hover'])):
            approach = line_points(begin, grasp, LINE_STEP)
            up = line_points(grasp, grasp + np.array([0.0, 0.0, lift]), LINE_STEP)[1:] \
                if lift else []
            g = len(approach) - 1
            hover_at = len(line_points(begin, option['hover'], LINE_STEP)) - 1
            line = Line(bounded_arm(arm, start, pick_cfg), now, approach + up, rotation,
                        mean_weight=1.)
            lines.append(line)
            blocked = None
            if not line.why:  # the first point has solutions
                least = line.start_bound(start)
                if least - BOUND_SLACK >= bound:
                    return None, f'skipped: move to the {target} at least {least:.2f} rad', ompl
                # a hit from the hover down rejects this option without the line from the hover
                blocked = gripper_blocked(line, now, first=hover_at)
            if line.why:
                why = line.why
                continue  # the hover is only for a line with no IK solution from the above
            if blocked is not None:
                point, contacts = blocked
                why = (f'the gripper hits {contacts} at'
                       f' {point * 100 // max(len(line.points) - 1, 1)}% of the line from the'
                       f' {target} (every arm solution)')
                if point < hover_at:
                    continue  # only above the hover: from the hover may pass
                return None, why, ompl
            for _ in range(START_TRIES):
                if time.time() >= deadline:
                    return None, 'search budget used up', ompl
                states, why = free_path(line, now, False, deadline, bound)
                if states is None:
                    return None, why, ompl
                joints, rim, text = path_to(states[0], now, option['opening'])
                traj = None
                if joints is not None:
                    traj, text = own_path([joints, states[1:g + 1]], now)
                if traj is not None:
                    move = max(abs(states[0][n] - now[n]) for n in arm_joints)
                    path = [start] + [joints_of(v) for v in joints + states[1:]]
                    motion = sum(float(np.abs(b - a).max()) for a, b in zip(path, path[1:]))
                    how = (f'joint path to {target} (move {move:.2f} rad, limit margin'
                           f' {limit_margin(chain, arm_joints, states[0]):.3f}, {rim})'
                           f' + analytic IK line,'
                           f' joint motion {motion:.2f} rad')
                    lifted = own_trajectory(states[g:]) if len(states) > g + 1 else None
                    return ([traj], how, states[g], lifted, motion, joints), '', ompl
                ompl = ompl or (target, states, g)
                why = f'joint path to {target} rejected: {text}'
                if time.time() > deadline:
                    return None, f'{why} (search budget used up)', ompl
                line.ban(0, start_collides)
            return None, f'{why} ({START_TRIES} line starts tried)', ompl
        return None, why, ompl

    def approach_ompl(option, rotation, now, ompl):
        """try_approach's found for OMPL to the line start of ompl, or (None, why)."""
        target, states, g = ompl
        fingers_for(option['opening'])
        traj, why = plan_ompl(states[0])
        if traj is None:
            return None, why
        bad = bad_states(traj_states(traj, now))
        if bad:
            return None, f'OMPL path collides {bad}'
        gap = rim_gap(traj_states(traj, now), option['opening'])
        if gap < pick_cfg.rim_margin:
            return None, f'OMPL path: rim gap {gap * 1000:.0f} mm'
        line, why = own_path([states[1:g + 1]], states[0])
        if line is None:
            return None, why
        lifted = own_trajectory(states[g:]) if len(states) > g + 1 else None
        return ([traj, line], f'OMPL to {target} (stops there, rim gap {gap * 1000:.0f} mm)'
                f' + analytic IK line', states[g],
                lifted, math.inf, traj_states(traj, now)), ''

    def search_approach(options, now, lift=0.0):
        """Prefer small TCP turns within each tier. Try OMPL last."""
        def checked(found):
            segments, how, grasp_values, lifted, _, outbound = found
            score, detail = pick_motion(arm, arm_joints, now,
                                        segments + ([lifted] if lifted is not None else []), pick_cfg)
            if not math.isfinite(score):
                return None, detail
            return (segments, how + ' ' + detail, grasp_values, lifted, score, outbound), ''

        deadline = time.time() + args.budget
        normal, backups = search_tiers(options, home_rot)
        started, gaps = time.time(), {}
        for oi, o in enumerate(options):
            try:
                gaps[oi] = wall_gap(o, o['rotation'], lift, scene_opening['basket'], task,
                                    fingers_at(o['opening']))
            except Exception as e:  # ordering only: a failed estimate keeps the option in place
                print(f'note: wall gap of {o["label"]}: {e}')
        late = sum(1 for g in gaps.values() if g < 0)
        log.append(f'wall order: {late} of {len(options)} options overlap a wall in the box'
                   f' model: tried last ({time.time() - started:.2f} s)')
        retry, best = [], None
        for tier, entries in (('normal', normal), ('backup', backups)):
            if best is not None or time.time() > deadline:
                break
            entries, clear = wall_order(entries, gaps)
            if tier == 'backup' and entries:
                log.append(f'backups: {len(entries) // 2} options')
            solved = set()
            for turn, oi, flip in yaw_attempts(entries, clear, tier == 'backup',
                                              args.turn_window, solved):
                if hooks:
                    hooks.check_cancel()
                if time.time() > deadline:
                    log.append(f'search budget {args.budget:.0f} s used up')
                    break
                o = options[oi]
                rotation = o['rotation'] @ FLIP if flip else o['rotation']
                gap = f', wall gap {gaps[oi] * 1000:+.0f} mm' if oi in gaps else ''
                name = (f'{o["label"]}{" flip" if flip else ""}'
                        f' (TCP turn {math.degrees(turn):.0f} deg{gap})')
                if hooks:
                    node.get_logger().info(f'checking: {name}')
                found, why, ompl = try_approach(o, rotation, now, lift, deadline,
                                                best[2][4] if best else math.inf)
                if found:
                    found, why = checked(found)
                log.append(f'{name}: ' + (f'OK - {found[1]}' if found else why))
                if found:
                    solved.add(oi)
                    if best is None or found[4] < best[2][4]:
                        best = (o, rotation, found)
                if ompl is not None:
                    retry.append((name, o, rotation, ompl))
        if best is not None:
            return (best[0], best[1]) + best[2][:4] + best[2][5:6]
        if time.time() > deadline:
            return None
        for name, o, rotation, ompl in retry:
            if time.time() > deadline:
                log.append(f'search budget {args.budget:.0f} s used up')
                return None
            found, why = approach_ompl(o, rotation, now, ompl)
            if found:
                found, why = checked(found)
            log.append(f'{name} OMPL: ' + (f'OK - {found[1]}' if found else why))
            if found:
                return (o, rotation) + found[:4] + found[5:6]
        return None

    def clearance_line(now, outbound, grasp_values, opening, table_z):
        """'clearance: ...' of the chosen path to ffw_grasp's object boxes; never raises."""
        started = time.time()
        try:
            stamp = poses['grasp'].header.stamp
            scene = got.get('scene')
            marks = [m for m in (scene.markers if scene is not None else [])
                     if m.action == Marker.ADD and m.header.stamp == stamp]
            if not marks:
                return 'clearance: unavailable (no scene_objects for this plan)'
            boxes, ceiling, unboxed = [], {}, 'unboxed ?'
            for m in marks:
                position, rotation = pose_parts(m)
                if m.ns in ('target', 'object'):
                    boxes.append({'id': m.id, 'target': m.ns == 'target', 'center': position,
                                  'rotation': rotation,
                                  'size': np.array([m.scale.x, m.scale.y, m.scale.z])})
                elif m.ns == 'ceiling':
                    ceiling[m.id] = position[2]
                elif m.ns == 'unboxed':
                    unboxed = m.text
            parts = sampled_parts(gripper_parts(task, opening))
            bias = np.array([0.0, 0.0, task.get('arm_z_bias', 0.0)])  # reached = FK + arm_z_bias
            grasp_pose = chain.fk(grasp_values)
            begin = grasp_pose.copy()  # the line keeps the grasp rotation
            begin[:3, 3] = chain.fk(outbound[-1] if outbound else now)[:3, 3]
            joint = [chain.fk(v) for v in [now] + list(outbound)]  # all: fingertip heights
            line = line_poses(begin, grasp_pose[:3, 3])
            lift = (line_poses(grasp_pose, grasp_pose[:3, 3] + np.array([0.0, 0.0, args.lift]))
                    if args.lift > 0 else [])
            top = (ceiling[0], ceiling[1]) if 0 in ceiling and 1 in ceiling else ()
            texts, count = [], 0
            for name, every, checked in (('joint', joint, thin(joint)), ('line', line, line),
                                         ('lift', lift, lift)):
                if checked:  # boxes on the thinned poses, fingertip heights on every one
                    tips = [tip_z(p, tip_below) + bias[2] for p in every]
                    texts.append(part_text(name, path_clearance(shifted(checked, bias), parts,
                                                                boxes), tips, table_z, top))
                    count += len(checked)
            return ('clearance: ' + ' | '.join(texts) + f' | boxes {len(boxes)}, {unboxed}'
                    f' ({time.time() - started:.2f} s, {count} poses checked)')
        except Exception as error:  # a record only: the pick goes on without it
            return f'clearance: unavailable ({type(error).__name__}: {error})'

    log = []
    tally = {}  # counts for the summary line

    def note(text):
        print(text)
        if hooks is not None:
            node.get_logger().info(text)  # Server stdout is not kept in a log file.

    def count(name):
        tally[name] = tally.get(name, 0) + 1

    def plan_until_usable():
        """Plan calls until one has a grasp and its basket: '' or why it stopped (basket
        empty, stuck = no object graspable, stop = no usable view)."""
        empty = 0
        for attempt in range(1, pick_cfg.plan_tries + 1):
            if attempt > 1:
                count('replan')
                print(f'  plan again in {pick_cfg.retry_wait:.0f} s'
                      f' ({attempt - 1}/{pick_cfg.plan_tries - 1})')
                with timing.measure('wait'):
                    spin(pick_cfg.retry_wait)
            poses.clear()
            for key in ('opening', 'candidates', 'info'):
                got.pop(key, None)
            timing.mark_init()
            asked = time.time()
            with timing.measure('plan'):
                result = call(plan_client, Trigger.Request(), 20.0)
            message = result.message if result else 'view: no answer'
            note(f'plan: {message} ({time.time() - asked:.1f} s)')
            if hooks:
                hooks.message = message
                hooks.error_code = 'OBJECT_NOT_FOUND'
            if result is None or not result.success:
                kind = plan_kind(message)
                empty = empty + 1 if kind == 'empty' else 0
                if empty >= 2:  # twice in a row: a dropped object has settled by then
                    return 'basket empty'
                if kind == 'skipped':  # every object left out after NO SOLUTION: same again
                    return 'stuck'
                if kind == 'cluster':  # DemoRunner handles the single re-observation before recovery
                    return 'cluster'
                if attempt == pick_cfg.plan_tries:
                    return 'stuck' if kind in ('objects', 'unsure') else 'stop'
                continue
            spin(3.0, lambda: all(k in poses for k in ('grasp', 'hover', 'basket'))
                 and 'opening' in got and 'joints' in got and 'candidates' in got
                 and 'info' in got)
            if 'grasp' not in poses or 'hover' not in poses or 'opening' not in got:
                print('  no grasp poses arrived after the plan')
            elif ('basket' not in poses
                  or poses['basket'].header.stamp != poses['grasp'].header.stamp):
                print('  the basket was not measured in this plan (see the plan message): not'
                      ' planning without the walls')
            else:
                if hooks:
                    hooks.message = ''
                    hooks.error_code = ''
                return ''
            if attempt == pick_cfg.plan_tries:
                return 'stop'
        return 'stop'

    hold_state = {'done': False}  # hold_before_motion: held once in this request

    def hold_and_recheck(option, now):
        """Hold until released, then check the right arm: '' (move on), 'again' or 'stop'."""
        hooks.begin_hold()  # before PICK_HOLD: a release sent on that feedback must find it holding
        try:
            hooks.phase('PICK_HOLD', f'Path ready ({option["label"]}); waiting for release')
            with timing.measure('hold'):
                verdict, waited = wait_for_release(hooks.released.is_set, hooks.check_cancel,
                                                   time.monotonic, lambda: spin(0.05))
        finally:
            hooks.end_hold()
        note(f'hold: {verdict} after {waited:.1f} s')
        if verdict == 'timeout':
            hooks.error_code = 'HOLD_TIMEOUT'
            hooks.message = f'No release within {HOLD_TIMEOUT:.0f} s; the arm was not moved'
            return 'stop'
        if verdict == 'replan':
            note(f'hold: released after more than {HOLD_MAX_AGE:.0f} s: observing again')
            return 'again'
        moved = joints_moved(now, current(), chain.moving(), pick_cfg.state_tolerance)
        if moved:
            note('hold: the arm moved while held (' + ', '.join(moved) + '): observing again')
            return 'again'
        note('hold: right arm unchanged; moving (left arm not rechecked)')
        return ''

    def pick_held():
        """pick_once, observed again once when the held path no longer holds."""
        status = pick_once()
        if status == 'again':
            count('reobserve')
            status = pick_once()
        return 'stop' if status == 'again' else status

    def pick_once():
        """One plan -> search -> (with --run) pick. 'ok' = planned (and with --run held),
        'empty hand', 'no path' (NO SOLUTION), 'basket empty', 'stuck' or 'stop'."""
        log.clear()
        if hooks:
            hooks.phase('PICK_OBSERVE', 'Collecting fresh DYNAMIXEL observations')
        if args.release_home:
            spin(2.0, lambda: 'joints' in got)
            off = max(abs(got.get('joints', {}).get(n, math.inf) - h)
                      for n, h in zip(arm_joints, home_pose))
            if off > arm_cfg.home_tolerance:
                print(f'the arm is {off:.2f} rad from HOME (initial pose 3): move it there first')
                return 'stop'
        if not args.no_plan:
            if not plan_client.wait_for_service(timeout_sec=5.0):
                print(f'no {args.ns}/plan: is pick_demo running?')
                return 'stop'
            stopped = plan_until_usable()
            if stopped:
                return stopped
        else:
            timing.mark_init()
            spin(3.0, lambda: all(k in poses for k in ('grasp', 'hover', 'basket'))
                 and 'opening' in got and 'joints' in got and 'candidates' in got
                 and 'info' in got)
            if 'grasp' not in poses or 'hover' not in poses or 'opening' not in got:
                print('no grasp poses: call the plan service')
                return 'stop'
            if ('basket' not in poses
                    or poses['basket'].header.stamp != poses['grasp'].header.stamp):
                print('the basket was not measured in this plan (see the plan message): not'
                      ' planning without the walls')
                return 'stop'
        missing = [n for n in chain.moving() if n not in got.get('joints', {})]
        if missing:
            print(f'joints missing in /joint_states: {missing}')
            return 'stop'
        now = current()
        basket_position, basket_rotation = pose_parts(poses['basket'])
        floor_z = basket_position[2] + task['floor_height']
        if hooks:
            hooks.phase('PICK_PLAN', 'Selecting a collision-free analytic IK path')
        # the controller topic is watched from here: the search time counts toward the check
        commands.clear()
        watched_from = time.monotonic()
        options = read_options()

        for client, name in ((scene_client, '/apply_planning_scene'),
                             (valid_client, '/check_state_validity'),
                             (get_scene_client, '/get_planning_scene')):
            if not client.wait_for_service(timeout_sec=5.0):
                print(f'no {name}: is move_group running?')
                return 'stop'
        scene_opening['basket'] = (basket_position, basket_rotation)
        fingers_for(options[0]['opening'])
        yaw = math.degrees(math.atan2(basket_rotation[1, 0], basket_rotation[0, 0]))
        print(f'scene: basket at ({basket_position[0]:.3f}, {basket_position[1]:.3f},'
              f' {basket_position[2]:.3f}) yaw {yaw:.0f} deg, '
              + ('URDF fingers' if args.no_finger_boxes else 'finger extension boxes')
              + f'; {len(options)} grasp options: ' + ', '.join(o['label'] for o in options))
        start_bad = bad_states([now], coarse=1)
        if start_bad:
            if hooks:
                hooks.error_code = 'START_STATE_COLLISION'
                hooks.message = start_bad
            print(f'the start pose is in collision with the scene: {start_bad}')
            return 'stop'

        started = time.time()
        with timing.measure('search'):
            found = search_approach(options, now, args.lift)
        attempts = sum('(TCP turn ' in item for item in log)
        note(f'search: {attempts} tried in {time.time() - started:.1f} s')
        tried = [f'  {line}' for line in log]
        if args.verbose or found is None:
            print('\n'.join(tried))
        if hooks is not None:
            for line in tried:
                node.get_logger().info(line)
        if found is None:
            if hooks:
                hooks.error_code = 'PICK_PLAN_FAILED'
                hooks.message = log[-1] if log else 'No collision-free grasp path'
            print('NO SOLUTION: every option above failed; the arm is not moved')
            return 'no path'
        option, rotation, approach, how, grasp_values, lift, outbound = found
        # Sync 8766 debug_image to the exact grasp option selected by MoveIt/IK search.
        selected_pub.publish(Int32(data=int(option.get('index', 0))))
        # The last option examined may have a different opening from the winner.
        fingers_for(option['opening'])
        note(f'chosen: {option["label"]} - {how}')
        lift_end = option['position'] + np.array([0.0, 0.0, args.lift])
        lift_how = 'analytic IK line'

        start = state_of(now)
        display.publish(DisplayTrajectory(trajectory=approach + [lift], trajectory_start=start))
        if hooks is None:
            spin(0.5)  # command line: the node may close next; the server keeps its publisher
        samples, t0 = [], 0.0
        for seg in approach:
            part = trajectory_values(seg, now)
            samples += [(t0 + t, v) for t, v in part]
            t0 += part[-1][0]
        print('\n'.join(summary_lines('approach', samples, chain, arm_joints, tip_below, floor_z)))
        print('\n'.join(summary_lines(f'lift ({lift_how})', trajectory_values(lift, grasp_values),
                                      chain, arm_joints, tip_below, floor_z)))
        print(clearance_line(now, outbound, grasp_values, option['opening'], basket_position[2]))
        if not args.run:
            print('plan ok: shown in RViz (Planned Path); the arm was not moved (--run to move)')
            return 'ok'

        if hooks is not None and getattr(hooks, 'hold', False) and not hold_state['done']:
            hold_state['done'] = True  # one hold per request: later passes move on
            # commands during the hold are recorded (spin): the watch keeps its search start
            verdict = hold_and_recheck(option, now)
            if verdict:
                return verdict
        # bringup's cyclo_teleoperation publishes there only while teleoperating: count messages
        spin(max(command_wait(watched_from, time.monotonic()), COMMAND_DRAIN))
        arrived = recent_commands(commands, time.monotonic())
        if arrived:
            names = ', '.join(i.node_name for i in
                              node.get_publishers_info_by_topic(arm_cfg.controller_topic))
            print(f'{arrived} commands/s arrive on {arm_cfg.controller_topic} (from {names};'
                  ' movej or teleoperation?): stop it first')
            return 'stop'
        table = gripper.table
        opening = option['opening']
        open_joint = joint_for(table, opening)
        close_joint = args.close_joint  # the object stops the fingers; empty closes past it
        verification = (f'holding = stopped below {gripper.hold_below:.2f}' if hooks is None
                        else 'physical grasp not verified')
        print(f'gripper open {opening * 1000:.0f} mm ({open_joint:.3f} rad), close command'
              f' {close_joint:.3f} rad ({verification}), speed scaling {args.speed:.2f}')

        ask('open the gripper?')
        measured = current()
        moved = joints_moved(now, measured, chain.moving(), pick_cfg.state_tolerance)
        if moved:
            raise RuntimeError('arm moved during planning: ' + ', '.join(moved))
        score, detail = pick_motion(arm, arm_joints, measured,
                                    approach + ([lift] if lift is not None else []), pick_cfg)
        if not math.isfinite(score):
            raise RuntimeError(f'pick exceeds motion limits at execution: {detail}')
        merged = gripper_in_approach(approach, how, open_joint, now)
        if merged is None:
            with timing.measure('open'):
                run_gripper(open_joint, 'open')
        else:
            approach = merged
        for i, seg in enumerate(approach, 1):
            ask(f'approach {i}/{len(approach)}?')
            with timing.measure('approach'):
                run_trajectory(seg, f'approach {i}/{len(approach)}')

        def checked_lift(label):
            here = current()
            solver = lift_arm(arm, arm_joints, measured, approach, here, pick_cfg)
            traj, how = plan_line(here, lift_end, rotation, label, lift_solver=solver)
            score, detail = pick_motion(arm, arm_joints, measured, approach + [traj], pick_cfg)
            if not math.isfinite(score):
                raise RuntimeError(f'{label} exceeds pick motion limits: {detail}')
            note(f'{label}: {detail}')
            return traj, how

        # Test a fixed-start lift at the measured approach endpoint before gripping.
        # Do not allow wall contact during this check. After closing, measure again.
        with timing.measure('lift'):
            checked_lift('before close lift check')
        ask('close the gripper?')
        with timing.measure('close'):
            run_gripper(close_joint, 'close')

        def holding(label):
            # a box between the fingers stops them short of the command; empty = closed fully
            held = got['joints'].get(arm_cfg.gripper_joint, float('nan'))
            fresh = time.monotonic() - got.get('joint_times', {}).get(arm_cfg.gripper_joint, 0) < 1.0
            yes = (fresh and math.isfinite(held) and open_joint + 0.02 < held
                   < min(gripper.hold_below, close_joint - 0.02))
            print(f'  {label}: gripper at {held:.3f} rad'
                  f' (holding below {gripper.hold_below:.2f}) -> '
                  + ('holding' if yes else 'EMPTY'))
            return yes
        held = holding('closed') if hooks is None else False
        # from where the arm really stopped: MoveIt refuses a start 0.01 rad off the plan
        with timing.measure('lift'):
            finger_walls(True)  # fingers already hold the wall: contact is expected while lifting
            try:
                lift, lift_how = checked_lift('replanned lift')
            finally:
                finger_walls(args.allow_finger_walls)  # move_group keeps the matrix: restore it
        ask(f'lift {args.lift * 100:.0f} cm ({lift_how})?')
        with timing.measure('lift'):
            run_trajectory(lift, 'lift')
        if hooks is not None:
            # Demo completion is controller completion, not a joint-position grasp estimate.
            # Physical grasp verification will be provided by perception separately.
            return 'ok'
        if held:
            spin(0.3)
            held = holding('lifted')  # slipped out while lifting = closes the rest of the way
        if not held and not args.release_home:
            print(f'stopped: nothing in the gripper. Open it (--gripper {table[0][0]:.1f})'
                  ' and go back (--home)')
            return 'stop'
        if args.release_home:
            print(f'holding {args.hold:.0f} s')
            spin(args.hold)
            # fully open as at HOME: the wrist camera sees the fingers the same way every cycle
            ask('release up here?')
            run_gripper(table[0][0], 'release')
            fingers_for(table[0][1])
            # up first, as --home: straight to HOME from here can sweep the open fingers
            # through a wall
            if args.home_lift > 0:
                here = current()
                pose = chain.fk(here)
                try:
                    up, up_how = plan_line(here, pose[:3, 3] + np.array([0.0, 0.0, args.home_lift]),
                                           pose[:3, :3], 'up before HOME')
                except RuntimeError as error:
                    up = None
                    print(f'  note: {error}; to HOME from here')
                if up is not None:
                    ask(f'up {args.home_lift * 100:.0f} cm ({up_how})?')
                    run_trajectory(up, 'up before HOME')
            for extra in range(HOME_EXTRA_LIFTS + 1):
                try:
                    home_segments = plan_home(current(), outbound)
                    break
                except RuntimeError as error:
                    if extra == HOME_EXTRA_LIFTS or args.home_lift <= 0:
                        raise
                    print(f'  note: {error}')
                    here = current()
                    pose = chain.fk(here)
                    higher = pose[:3, 3] + np.array([0.0, 0.0, args.home_lift])
                    up, up_how = plan_line(here, higher, pose[:3, :3], 'more up before HOME')
                    ask(f'up {args.home_lift * 100:.0f} cm more ({up_how})?')
                    run_trajectory(up, 'more up before HOME')
            for i, seg in enumerate(home_segments, 1):
                ask(f'home {i}/{len(home_segments)}?')
                run_trajectory(seg, f'back to HOME {i}/{len(home_segments)}')
            print('done' if held else 'back at HOME with nothing picked')
            return 'ok' if held else 'empty hand'
        if not args.put_back:
            print(f'holding. Put it down by hand: pick_run.py --gripper {open_joint:.3f},'
                  ' then pick_run.py --home (movej needed) or RViz init')
            return 'ok'
        print(f'holding {args.hold:.0f} s')
        spin(args.hold)
        down, down_how = plan_line(current(), option['position'], rotation, 'down')
        ask(f'put it back down ({down_how})?')
        run_trajectory(down, 'down')
        ask('release?')
        run_gripper(open_joint, 'release')
        # back up the finger axis, then to the start pose: own joint path, else OMPL
        here = current()
        up_end = option['hover'] + args.above * rotation[:, 2]
        up, up_how = plan_line(here, up_end, rotation, 'up')
        up_end_values = {**here, **dict(zip(up.joint_trajectory.joint_names,
                                            up.joint_trajectory.points[-1].positions))}
        joints = joint_path(arm_joints, up_end_values, now)
        if not bad_states(joints):
            home = own_trajectory([up_end_values] + joints)
        else:
            home, why = plan_ompl(now, state_of(up_end_values))
            if home is None or bad_states(traj_states(home, up_end_values)):
                raise RuntimeError(f'no path back to the start pose ({why})')
        back_segments = [up, home]
        for i, seg in enumerate(back_segments, 1):
            ask(f'back {i}/{len(back_segments)}?')
            run_trajectory(seg, f'back to the start pose {i}/{len(back_segments)}')
        print('done')
        return 'ok'

    outcome = {'result': 'stop'}  # pick_once status once the run loop ends
    try:
        if args.gripper is not None:  # no movej needed: the arm controller's action
            spin(1.0, lambda: 'joints' in got)
            print(f'gripper now {gripper_now():.3f} rad')
            run_gripper(args.gripper, 'gripper')
            print(f'gripper now {gripper_now():.3f} rad')
            return 0
        mismatch = state_mismatch()
        if args.check_state:
            print(mismatch or 'move_group robot state matches /joint_states (lift and arm)')
            return 1 if mismatch else 0
        if mismatch:
            if hooks:
                hooks.error_code = 'ROBOT_STATE_INVALID'
                hooks.message = mismatch
            print(f'stopped: move_group sees the robot elsewhere ({mismatch}); its collision'
                  ' checks would be wrong. Fix its joint states first (--check-state)')
            return 1
        if args.home:
            return go_home()
        recover = bool(getattr(hooks, 'recover', False))
        if recover:  # nothing (or a badly held object) in the hand: let go above the basket
            spin(2.0, lambda: 'joints' in got)
            run_gripper(gripper.table[0][0], 'recover open')
            if not gripper_now() < OPENED_BELOW:
                hooks.error_code = 'RECOVER_OPEN_FAILED'
                hooks.message = f'Gripper did not open ({gripper_now():.3f} rad); arm not moved'
                print(f'stopped: {hooks.message}')
                return 1
        if hooks and (hooks.move_to_observe or recover):
            hooks.phase('PICK_OBSERVATION_POSE', 'Moving right wrist to basket observation pose')
            if go_home():
                return 1
            # Observation-pose motion is complete; retrying perception here is safe.
            hooks.motion_started = False
            spin(0.5)
        # old latched messages arrive first; only the new plan counts. Each topic holds one,
        # so once all arrived none can follow (1 s cap: first request, never published)
        latched_keys = (('grasp', poses), ('hover', poses), ('basket', poses),
                        ('opening', got), ('candidates', got), ('info', got))
        waited = time.monotonic()
        spin(1.0, lambda: all(k in d for k, d in latched_keys))
        print(f'old plan messages: {sum(k in d for k, d in latched_keys)}/{len(latched_keys)}'
              f' in {time.monotonic() - waited:.2f} s')

        def clear_skips():
            if not args.no_plan and clear_client.wait_for_service(timeout_sec=2.0):
                call(clear_client, Trigger.Request())

        # ffw_grasp keeps its skips between runs; an older ffw_grasp has no skip services
        if not args.no_plan and not clear_client.wait_for_service(timeout_sec=5.0):
            print(f'no {args.ns}/clear_skips: restart pick_demo (older ffw_grasp)')
            return 1
        if getattr(hooks, 'skip_last', False):
            skipped = call(skip_client, Trigger.Request())
            if skipped is None or not skipped.success:
                note('skip_last: nothing to skip')  # the pick goes on with every object
            else:
                note(f'skip_last: {skipped.message}')
        if not getattr(hooks, 'keep_skips', False):
            clear_skips()
        cycles = args.cycles if args.release_home else 1
        empty, status = 0, ''
        while cycles == 0 or tally.get('cycle', 0) < cycles:
            count('cycle')
            if cycles != 1:
                print(f'=== cycle {tally["cycle"]}' + (f'/{cycles}' if cycles else '') + ' ===')
            status = pick_held()
            switches = 0
            while status == 'no path' and not args.no_plan:
                if hooks:
                    hooks.check_cancel()
                    if switches >= pick_cfg.plan_tries:
                        hooks.message = 'No collision-free pick after bounded object switches'
                        hooks.error_code = 'PICK_PLAN_FAILED'
                        break
                    hooks.phase('PICK_RESELECT', 'Trying another DYNAMIXEL after no collision-free path')
                switches += 1
                skipped = call(skip_client, Trigger.Request())
                if skipped is None or not skipped.success:
                    print('stopping: could not skip the object (skip_last failed)')
                    status = 'stop'
                    break
                count('switch')
                print(f'other object ({skipped.message})')
                status = pick_held()
            if status == 'ok':
                if args.run:
                    count('picked')
                empty = 0
                if hooks is None:  # demo: the grasp is not verified yet, the next request decides
                    clear_skips()  # a neighbor is gone: a skipped object may be free now
            elif status == 'empty hand':
                count('empty_hand')
                empty += 1
                clear_skips()
                if empty >= pick_cfg.empty_tries:
                    status = f'{empty} picks in a row came up empty'
                    break
                print('empty fingers: start over (skips cleared)')
            else:
                break
        ended = {'ok': 'done', 'basket empty': 'basket empty',
                 'stuck': 'no object graspable (needs a person, or a push later)',
                 'no path': 'NO SOLUTION', 'stop': 'stopped (see above)'}.get(status, status)
        if status == 'basket empty':
            print('basket empty')
        print(summary_line(tally, ended))
        outcome['result'] = status
        return pick_result_code(status, hooks)
    except RuntimeError as error:
        outcome['result'] = 'error'
        if hooks:
            hooks.message = str(error)
            hooks.stop_confirmed = cancel_active()
        print(f'stopped: {error}')
        if tally:
            print(summary_line(tally, 'stopped (motion or HOME path)'))
        return 1
    except KeyboardInterrupt:
        outcome['result'] = 'cancelled'
        confirmed = cancel_active()
        if hooks:
            hooks.stop_confirmed = confirmed
            if hooks.error_code != 'SCENE_UNCONFIRMED':
                hooks.error_code = 'CANCELLED' if confirmed else 'STOP_UNCONFIRMED'
            hooks.message = 'Pick cancelled; no release was commanded'
        print(f'interrupted: stop confirmed={confirmed}')
        return 1
    finally:
        if hooks is not None or timing.init is not None:
            code = f', code {hooks.error_code}' if hooks and hooks.error_code else ''
            line = timing.line(outcome['result'] + code)
            if hooks is not None:
                node.get_logger().info(line)  # Server stdout is not kept in a log file.
            else:
                print(line)


if __name__ == '__main__':
    sys.exit(main())

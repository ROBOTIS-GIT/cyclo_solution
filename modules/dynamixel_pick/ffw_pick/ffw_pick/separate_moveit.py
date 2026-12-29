"""Closed-finger eccentric diagonal push executor for cell cluster recovery.

Reuses ffw_pick's analytic IK, basket wall geometry, timing, and MoveIt state
validity checks.  Never moves the arm unless --run is set (dry-run by default).
"""
from dataclasses import dataclass
import argparse
import json
import math
import time

import numpy as np

from ffw_grasp.cell_recovery import SeparationPlan
from ffw_grasp.grasp_planner import matrix_to_quat
from ffw_pick.analytic_ik import ArmIK, Line, line_points
from ffw_pick.config import ArmConfig, PickConfig, from_file, ros_parameters
from ffw_pick.gripper import load_gripper
from ffw_pick.kinematics import Chain
from ffw_pick.pick_moveit import (
    JOINT_STEP,
    LINE_JUMP,
    LINE_STEP,
    SAMPLE_DT,
    basket_boxes,
    bounded_arm,
    joint_path,
    limit_margin,
    path_gap,
    time_path,
)

CLOSED_GRIPPER_RAD = 0.98
OPEN_GRIPPER_RAD = 0.0
RELEASE_BACKOFF_M = 0.018  # Retract along reverse push direction before vertical rise.
# Try upright first, then mild lean toward robot (-X) to avoid elbow flips on SG2.
PUSH_TILTS_DEG = (0.0, 20.0, 30.0)
MIN_WALL_PATH_GAP = 0.008  # m minimum geometric wall gap along push/descend/rise


@dataclass(frozen=True)
class PushSolution:
    """Solved joint-space segments for one separation push and return."""

    candidate_index: int
    tilt_deg: float
    rotation: np.ndarray  # (3, 3) end effector rotation in base_link
    approach: list  # list[dict] start -> hover
    descend: list  # list[dict] hover -> start_tip
    push: list  # list[dict] start_tip -> end_tip
    release: list  # list[dict] end_tip -> backoff -> rise to hover
    ret: list  # list[dict] hover -> start (observe pose)
    max_excursion_deg: float
    wall_gap_m: float


def push_rotations(home_rotation, tilts_deg=PUSH_TILTS_DEG):
    """Candidate end-effector rotations: vertical or leaned toward robot (-X)."""
    home_y = home_rotation[:2, 1]
    base_y = np.array([home_y[0], home_y[1], 0.0], dtype=float)
    n = float(np.linalg.norm(base_y))
    base_y = base_y / n if n > 1e-6 else np.array([0.0, 1.0, 0.0])
    # Lean axis is perpendicular to robot-toward (-X) direction so z tilts toward -X.
    lean_dir = np.array([-1.0, 0.0, 0.0])
    out = []
    for tilt_deg in tilts_deg:
        rad = math.radians(tilt_deg)
        z_axis = math.cos(rad) * np.array([0.0, 0.0, 1.0]) + math.sin(rad) * lean_dir
        z_axis /= float(np.linalg.norm(z_axis))
        for sign in (1.0, -1.0):
            y_axis = sign * base_y
            y_axis = y_axis - float(np.dot(y_axis, z_axis)) * z_axis
            yn = float(np.linalg.norm(y_axis))
            if yn < 1e-6:
                continue
            y_axis /= yn
            x_axis = np.cross(y_axis, z_axis)
            out.append((tilt_deg, np.column_stack((x_axis, y_axis, z_axis))))
    return out


def _as_dicts(arm_joints, template, rows):
    return [{**template, **dict(zip(arm_joints, row))} for row in rows]


def solve_separation_push(plan, now, arm, chain, arm_cfg, pick_cfg, tip_below,
                          state_validator=None, task=None):
    """Solve collision-free joint segments for the highest-ranked feasible push.

    Parameters
    ----------
    plan : SeparationPlan
        Ranked push candidates in basket/base frame.
    now : dict[str, float]
        Current joint state (observe pose).
    arm : ArmIK
    chain : Chain
    arm_cfg : ArmConfig
    pick_cfg : PickConfig
    tip_below : float
        TCP-to-fingertip distance along -z_axis (m).
    state_validator : callable(states) -> str, optional
        Returns empty string if all states are MoveIt-collision-free, else error text.
    task : dict, optional
        ffw_grasp task params for geometric basket wall gap checking.
    """
    if not plan.ok:
        return None, plan.reason or 'no separation candidates'

    arm_joints = list(arm_cfg.arm_joints)
    start_q = np.array([now[n] for n in arm_joints], dtype=float)
    home_rot = chain.fk(now)[:3, :3]
    local_arm = bounded_arm(arm, start_q, pick_cfg)
    rotations = push_rotations(home_rot)

    errors = []
    for idx, cand in enumerate(plan.candidates):
        hover_tip, start_tip, end_tip = plan.candidate_base_points(cand)
        push_vec = end_tip - start_tip
        push_len = float(np.linalg.norm(push_vec))
        backoff = min(RELEASE_BACKOFF_M, push_len)
        release_tip = end_tip - (push_vec / max(push_len, 1e-9)) * backoff
        rise_tip = np.array([release_tip[0], release_tip[1], hover_tip[2]], dtype=float)

        for tilt_deg, rot in rotations:
            tcp_offset = tip_below * rot[:, 2]
            hover_tcp = hover_tip + tcp_offset
            start_tcp = start_tip + tcp_offset
            end_tcp = end_tip + tcp_offset
            release_tcp = release_tip + tcp_offset
            rise_tcp = rise_tip + tcp_offset

            # Geometric wall clearance along descend + push + release + rise if task provided.
            wall_gap_m = math.inf
            if task is not None and min(task.get('basket_inner_floor', (0, 0))) > 0:
                tcp_pts = (
                    line_points(hover_tcp, start_tcp, 0.01)
                    + line_points(start_tcp, end_tcp, 0.01)[1:]
                    + line_points(end_tcp, release_tcp, 0.01)[1:]
                    + line_points(release_tcp, rise_tcp, 0.01)[1:]
                )
                # Conservative closed fingertip box in TCP frame (z = -tip_below at tip).
                poses4 = np.zeros((len(tcp_pts), 4, 4), dtype=float)
                poses4[:, :3, :3] = rot
                poses4[:, :3, 3] = np.asarray(tcp_pts, dtype=float)
                poses4[:, 3, 3] = 1.0
                closed_fingers = [(
                    np.eye(3),
                    np.array([[0.0, 0.0, -tip_below + 0.025]]),
                    np.array([[0.008, 0.013, 0.025]]),
                )]
                wall_gap_m = path_gap(
                    poses4, closed_fingers,
                    (plan.basket_origin_base, plan.basket_rotation_base), task,
                )
                if wall_gap_m < MIN_WALL_PATH_GAP:
                    errors.append(f'cand#{idx} tilt {tilt_deg:.0f}: wall gap {wall_gap_m*1000:.1f}mm')
                    continue

            # Solve descend -> push -> release -> rise as one continuous analytic IK line.
            descend_pts = line_points(hover_tcp, start_tcp, LINE_STEP)
            push_pts = line_points(start_tcp, end_tcp, LINE_STEP)
            release_pts = line_points(end_tcp, release_tcp, LINE_STEP)
            rise_pts = line_points(release_tcp, rise_tcp, LINE_STEP)

            all_pts = descend_pts + push_pts[1:] + release_pts[1:] + rise_pts[1:]
            line = Line(local_arm, now, all_pts, rot)
            q_path, why = line.path(start_q, fixed=False, jump=LINE_JUMP)
            if q_path is None:
                errors.append(f'cand#{idx} tilt {tilt_deg:.0f}: {why}')
                continue

            # Build joint-space approach (now -> hover) and return (rise -> now).
            hover_dict = {**now, **dict(zip(arm_joints, q_path[0]))}
            rise_dict = {**now, **dict(zip(arm_joints, q_path[-1]))}
            approach = [now] + joint_path(arm_joints, now, hover_dict, step=JOINT_STEP)
            ret = [rise_dict] + joint_path(arm_joints, rise_dict, now, step=JOINT_STEP)

            # Slice continuous Cartesian path into semantic segments.
            n_desc = len(descend_pts)
            n_push = n_desc + len(push_pts) - 1
            descend = _as_dicts(arm_joints, now, q_path[:n_desc])
            push_seg = _as_dicts(arm_joints, now, q_path[n_desc - 1:n_push])
            release_seg = _as_dicts(arm_joints, now, q_path[n_push - 1:])

            all_states = approach + descend[1:] + push_seg[1:] + release_seg[1:] + ret[1:]
            excursion = max(
                float(np.max(np.abs(np.array([s[n] for n in arm_joints]) - start_q)))
                for s in all_states
            )
            excursion_deg = math.degrees(excursion)
            if excursion_deg > pick_cfg.max_excursion_deg:
                errors.append(f'cand#{idx} tilt {tilt_deg:.0f}: excursion {excursion_deg:.0f}deg')
                continue
            if min(limit_margin(chain, arm_joints, s) for s in all_states) < 0.0:
                errors.append(f'cand#{idx} tilt {tilt_deg:.0f}: joint limit')
                continue
            if state_validator is not None:
                bad = state_validator(all_states)
                if bad:
                    errors.append(f'cand#{idx} tilt {tilt_deg:.0f}: collision {bad}')
                    continue

            return PushSolution(
                candidate_index=idx,
                tilt_deg=tilt_deg,
                rotation=rot,
                approach=approach,
                descend=descend,
                push=push_seg,
                release=release_seg,
                ret=ret,
                max_excursion_deg=excursion_deg,
                wall_gap_m=wall_gap_m,
            ), ''

    return None, '; '.join(errors[:5]) or 'no feasible separation IK path'


def parse_args(argv=None):
    """Parse the same CLI flags that PickServer passes to pick_moveit."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm', default='')
    parser.add_argument('--config', default='')
    parser.add_argument('--task', default='')
    parser.add_argument('--calibration', default='')
    parser.add_argument('--table', default='')
    parser.add_argument('--urdf', default='')
    parser.add_argument('--ns', default=None)
    parser.add_argument('--speed', type=float, default=None)
    parser.add_argument('--accel', type=float, default=None)
    parser.add_argument('--run', action='store_true')
    parser.add_argument('--home-lift', type=float, default=0.0)
    parser.add_argument('--no-finger-boxes', action='store_true')
    args, _ = parser.parse_known_args(argv)
    return args


def main(argv=None, hooks=None):
    """CLI / PickServer entry point for executing one cell separation recovery."""
    import os
    from ament_index_python.packages import get_package_share_directory
    import rclpy
    from control_msgs.action import FollowJointTrajectory
    from geometry_msgs.msg import Pose, PoseStamped
    from moveit_msgs.action import ExecuteTrajectory
    from moveit_msgs.msg import CollisionObject, DisplayTrajectory, PlanningScene, RobotState
    from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from shape_msgs.msg import SolidPrimitive
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectoryPoint

    def installed(package, *parts):
        return os.path.join(get_package_share_directory(package), *parts)

    args = parse_args(argv)
    args.arm = args.arm or installed('ffw_pick', 'config', 'arm_r.yaml')
    args.config = args.config or installed('ffw_pick', 'config', 'pick.yaml')
    args.table = args.table or installed('ffw_pick', 'config', 'gripper_table.yaml')
    args.task = args.task or installed('ffw_grasp', 'config', 'dynamixel_top_grasp.yaml')
    args.calibration = args.calibration or installed('ffw_grasp', 'config', 'robot_calibration.yaml')
    args.urdf = args.urdf or installed('demo_1f', 'urdf', 'sg2_extended_grippers.urdf')
    arm_cfg = from_file(ArmConfig, args.arm)
    pick_cfg = from_file(PickConfig, args.config)
    ns = args.ns or pick_cfg.ns
    speed = pick_cfg.speed if args.speed is None else args.speed
    accel = pick_cfg.accel if args.accel is None else args.accel
    task = ros_parameters(args.task)
    calib = ros_parameters(args.calibration)
    tip_below = float(calib.get('tip_below', 0.0))
    gripper = load_gripper(args.table)

    def make_pose(frame_id, pos, rot):
        msg = PoseStamped()
        msg.header.frame_id = frame_id
        msg.pose = Pose()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, pos)
        qx, qy, qz, qw = matrix_to_quat(rot)
        msg.pose.orientation.x = float(qx)
        msg.pose.orientation.y = float(qy)
        msg.pose.orientation.z = float(qz)
        msg.pose.orientation.w = float(qw)
        return msg

    with open(args.urdf) as f:
        urdf = f.read()
    arm_joints = list(arm_cfg.arm_joints)
    chain = Chain(urdf, arm_cfg.base_frame, arm_cfg.end_effector_link)
    arm = ArmIK(chain, arm_joints, margin=arm_cfg.joint_margin)
    limits = chain.limits(arm_joints)

    own_rclpy = hooks is None and not rclpy.ok()
    if own_rclpy:
        rclpy.init()
    resources = hooks.resources if hooks is not None else None
    node = resources.node if resources is not None else rclpy.create_node('separate_moveit')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    got = {'joints': {}, 'plan_json': None, 'plan_seq': 0}

    def on_js(msg):
        for n, p in zip(msg.name, msg.position):
            got['joints'][n] = float(p)

    def on_sep(msg):
        if msg.data:
            got['plan_json'] = msg.data
            got['plan_seq'] += 1

    sub_js = node.create_subscription(JointState, '/joint_states', on_js, 10)
    sub_sep = node.create_subscription(String, f'{ns}/separation_plan', on_sep, latched)
    plan_client = node.create_client(Trigger, f'{ns}/plan_separation')
    valid_client = node.create_client(GetStateValidity, '/check_state_validity')
    scene_client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    execute_client = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
    gripper_client = ActionClient(node, FollowJointTrajectory, arm_cfg.gripper_action)
    display_pub = node.create_publisher(DisplayTrajectory, '/display_planned_path', 1)

    def spin_until(seconds, cond):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if hooks is not None:
                hooks.check_cancel()
            if cond():
                return True
            rclpy.spin_once(node, timeout_sec=0.02)
        return cond()

    def call_srv(client, req, timeout=15.0):
        if not client.wait_for_service(timeout_sec=5.0):
            return None
        fut = client.call_async(req)
        spin_until(timeout, fut.done)
        return fut.result() if fut.done() else None

    def fail(code, msg, stop_confirmed=True):
        if hooks is not None:
            hooks.error_code = code
            hooks.message = msg
            hooks.stop_confirmed = stop_confirmed
        node.get_logger().warn(f'separate_moveit: {code}: {msg}')
        return 1

    try:
        if hooks is not None:
            hooks.phase('SEPARATE_PLAN', 'Requesting fresh separation plan')
        if not spin_until(5.0, lambda: all(j in got['joints'] for j in arm_joints)):
            return fail('NO_JOINT_STATES', 'Joint states unavailable')
        now = dict(got['joints'])

        # Require a fresh observation before planning separation.
        prev_seq = got['plan_seq']
        resp = call_srv(plan_client, Trigger.Request(), timeout=20.0)
        if resp is None or not resp.success:
            return fail('SEPARATE_NO_CANDIDATE',
                        resp.message if resp else 'plan_separation service unavailable')
        if not spin_until(3.0, lambda: got['plan_seq'] > prev_seq and got['plan_json']):
            return fail('SEPARATE_NO_CANDIDATE', 'separation_plan topic did not update')

        plan = SeparationPlan.from_dict(json.loads(got['plan_json']))
        if not plan.ok:
            return fail('SEPARATE_NO_CANDIDATE', plan.reason or 'empty separation plan')

        # Apply basket wall boxes to planning scene for state validity checks.
        if scene_client.wait_for_service(timeout_sec=5.0):
            objs = []
            for box_id, dims, center, rot in basket_boxes(task):
                co = CollisionObject()
                co.header.frame_id = arm_cfg.base_frame
                co.id = f'basket_{box_id}'
                co.operation = CollisionObject.ADD
                prim = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(d) for d in dims])
                co.primitives.append(prim)
                world_c = plan.basket_origin_base + plan.basket_rotation_base @ center
                world_r = plan.basket_rotation_base @ rot
                co.primitive_poses.append(make_pose(arm_cfg.base_frame, world_c, world_r).pose)
                objs.append(co)
            ps = PlanningScene(is_diff=True)
            ps.world.collision_objects = objs
            call_srv(scene_client, ApplyPlanningScene.Request(scene=ps), timeout=5.0)

        def validate_states(states):
            if not valid_client.wait_for_service(timeout_sec=5.0):
                return 'check_state_validity unavailable'
            for i in range(0, len(states), 3):
                st = states[i]
                rs = RobotState()
                rs.joint_state.name = arm_joints + [arm_cfg.gripper_joint]
                rs.joint_state.position = ([float(st[j]) for j in arm_joints]
                                           + [CLOSED_GRIPPER_RAD])
                res = call_srv(valid_client, GetStateValidity.Request(
                    robot_state=rs, group_name=arm_cfg.group), timeout=3.0)
                if res is None:
                    return 'validity check timeout'
                if not res.valid:
                    names = ', '.join(f'{c.contact_body_1}-{c.contact_body_2}'
                                      for c in res.contacts[:3])
                    return names or 'invalid state'
            return ''

        sol, why = solve_separation_push(
            plan, now, arm, chain, arm_cfg, pick_cfg, tip_below,
            state_validator=validate_states, task=task,
        )
        if sol is None:
            return fail('SEPARATE_PLAN_FAILED', why)

        # Build timed RobotTrajectory segments (slow descend/push for controlled contact).
        def build_traj(states, speed_scale):
            return time_path(
                chain, arm_joints, states, tip_below,
                speed * speed_scale, accel * speed_scale,
                limits, dt=SAMPLE_DT,
            )

        segs = [
            ('SEPARATE_APPROACH', build_traj(sol.approach, 0.8)),
            ('SEPARATE_DESCEND', build_traj(sol.descend, 0.45)),
            ('SEPARATE_PUSH', build_traj(sol.push, 0.35)),
            ('SEPARATE_RELEASE', build_traj(sol.release, 0.6)),
            ('SEPARATE_RETURN', build_traj(sol.ret, 0.8)),
        ]

        start_rs = RobotState()
        start_rs.joint_state.name = arm_joints
        start_rs.joint_state.position = [float(now[j]) for j in arm_joints]
        display_pub.publish(DisplayTrajectory(
            trajectory=[t for _, t in segs], trajectory_start=start_rs))

        if not args.run:
            node.get_logger().info('separate_moveit: dry-run plan ok (no motion sent)')
            return 0

        if not execute_client.wait_for_server(timeout_sec=5.0) or not gripper_client.wait_for_server(timeout_sec=5.0):
            return fail('CONTROLLER_UNAVAILABLE', 'Trajectory or gripper action server missing')

        def run_gripper(target_rad, phase_name):
            if hooks is not None:
                hooks.phase(phase_name, f'Gripper to {target_rad:.2f} rad')
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = [arm_cfg.gripper_joint]
            pt = JointTrajectoryPoint(positions=[float(target_rad)])
            pt.time_from_start.sec = 0
            pt.time_from_start.nanosec = int(0.6 * 1e9)
            goal.trajectory.points = [pt]
            send_fut = gripper_client.send_goal_async(goal)
            if not spin_until(5.0, send_fut.done) or not send_fut.result().accepted:
                raise RuntimeError(f'{phase_name}: gripper goal rejected')
            gh = send_fut.result()
            if hooks is not None:
                hooks.motion_started = True
                hooks.stop_confirmed = False
            res_fut = gh.get_result_async()
            if not spin_until(10.0, res_fut.done):
                gh.cancel_goal_async()
                raise RuntimeError(f'{phase_name}: gripper timed out')
            if hooks is not None:
                hooks.stop_confirmed = True

        def run_traj(phase_name, traj):
            if hooks is not None:
                hooks.phase(phase_name, f'Executing {phase_name}')
            goal = ExecuteTrajectory.Goal(trajectory=traj)
            send_fut = execute_client.send_goal_async(goal)
            if not spin_until(5.0, send_fut.done) or not send_fut.result().accepted:
                raise RuntimeError(f'{phase_name}: trajectory rejected')
            gh = send_fut.result()
            if hooks is not None:
                hooks.motion_started = True
                hooks.stop_confirmed = False
            res_fut = gh.get_result_async()
            if not spin_until(25.0, res_fut.done):
                cancel_fut = gh.cancel_goal_async()
                spin_until(5.0, cancel_fut.done)
                raise RuntimeError(f'{phase_name}: execution timed out')
            res = res_fut.result().result
            if hooks is not None:
                hooks.stop_confirmed = True
            if res.error_code.val != 1:
                raise RuntimeError(f'{phase_name}: MoveIt error {res.error_code.val}')

        run_gripper(CLOSED_GRIPPER_RAD, 'SEPARATE_CLOSE')
        for phase_name, traj in segs:
            run_traj(phase_name, traj)
        open_rad = gripper.table[0][0] if gripper.table else OPEN_GRIPPER_RAD
        run_gripper(open_rad, 'SEPARATE_OPEN')

        # Verify return to observe pose within home tolerance.
        spin_until(0.3, lambda: False)
        err = max(abs(got['joints'].get(j, now[j]) - now[j]) for j in arm_joints)
        if err > max(arm_cfg.home_tolerance, 0.02):
            return fail('SEPARATE_RETURN_ERROR', f'Return error {err:.3f} rad exceeds tolerance')
        return 0

    except KeyboardInterrupt:
        return fail('CANCELLED', 'Separation cancelled',
                    stop_confirmed=hooks.stop_confirmed if hooks is not None else True)
    except Exception as exc:
        return fail('SEPARATE_EXECUTION_FAILED', str(exc),
                    stop_confirmed=hooks.stop_confirmed if hooks is not None else False)
    finally:
        node.destroy_subscription(sub_js)
        node.destroy_subscription(sub_sep)
        node.destroy_client(plan_client)
        node.destroy_client(valid_client)
        node.destroy_client(scene_client)
        node.destroy_publisher(display_pub)
        if resources is None:
            node.destroy_node()
        if own_rclpy:
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

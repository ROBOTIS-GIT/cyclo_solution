from collections import Counter, deque
from dataclasses import replace
import json
import math
import re
import threading
import time
import warnings

from ffw_grasp.cell_recovery import (
    basket_base_frame, cells_from_observations, is_cluster_blocked, plan_separation)
from ffw_grasp.grasp_check import grasp_shares, GraspCheckParams
from ffw_grasp.grasp_planner import (
    add_time, basket_core, boxes_outside, ceiling_stats, depth_only_neighbors, fit_basket, force_dip, GraspParams,
    in_boxes, is_standing, matrix_to_quat, merge_planes, merge_targets, near_any, neighbor_targets,
    object_box, on_plane, pick_target, plan_grasp, plane_angles, preference, quat_to_matrix,
    rank_objects, scene_points, STATES, Target)
from ffw_grasp.frame_select import select_buffered
from ffw_grasp.overlay import draw_basket, draw_grasp, grasp_overlay_3d
from ffw_vision.camera_config import declare_camera_parameters, load_camera_config
from ffw_vision.depth_stats import color_from_msg, depth_from_msg
from ffw_vision.input_check import stamp_to_ns
from ffw_vision.seg_detector import pixel_rays
from ffw_vision_msgs.msg import ObjectObservation, ObjectObservationArray
from ffw_vision_msgs.srv import CheckGrasp
from geometry_msgs.msg import PoseArray, PoseStamped
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64, Float64MultiArray, Int32, String
from std_srvs.srv import Trigger
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

BUFFER_SIZE = 30
TF_TIMEOUT = Duration(seconds=0.5)
BUFFERED_MAX_MOVE = 0.002  # m: a kept observation's camera this near the request's
BUFFERED_MAX_TURN_DEG = 0.5
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SPIN_TIMEOUT_SEC = 0.1
# scene_objects (a record for ffw_pick and RViz; nothing plans with it)
CEILING_PERCENTILE = 99.0  # ceiling = this percentile of basket point heights (spikes left out)
SCENE_FLOOR_MARGIN = 0.008  # m above floor_height: higher basket points belong to an object
SCENE_BOX_TOL = 0.005  # m: a point this close outside a box still counts as in it (depth noise)
SCENE_WALL_MARGIN = 0.015  # m inside basket_inner_floor a side: counted area clear of the walls
UP_BASE = np.array([0.0, 0.0, 1.0])
SCENE_COLORS = {'target': (0.1, 0.9, 0.2, 0.6), 'object': (1.0, 0.6, 0.1, 0.6),
                'ceiling': (0.2, 0.5, 1.0, 0.25), 'unboxed': (1.0, 1.0, 1.0, 1.0)}


class PlanFailure(ValueError):
    """A plan that found no grasp; kind (first word of the plan message) says what to do:
    empty = no object seen, unsure = objects seen but none usable as a target ('?' or no
    height), objects = every object failed (some may be skipped), skipped = every object was
    skipped (planning again cannot help), view = camera, TF or input."""

    def __init__(self, kind, text):
        super().__init__(text)
        self.kind = kind


def image_msg(header, bgr):
    msg = Image()
    msg.header = header
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding = 'bgr8'
    msg.step = msg.width * 3
    msg.data = bgr.tobytes()
    return msg


def declare_dataclass(node, defaults):
    """Declare one parameter per field and build the dataclass from their values."""
    for name, value in vars(defaults).items():
        node.declare_parameter(name, value)
    return type(defaults)(**{name: node.get_parameter(name).value for name in vars(defaults)})


def target_from_msg(o):
    return Target(o.u, o.v, o.length, o.width, o.angle, o.angle_period, o.pose_label,
                  o.top_height, float(o.score) if o.has_score else 0.0)


def transform_parts(tf):
    q, t = tf.transform.rotation, tf.transform.translation
    return quat_to_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])


def pose_msg(frame_id, stamp, position, rotation):
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, position)
    o = msg.pose.orientation
    o.x, o.y, o.z, o.w = matrix_to_quat(rotation)
    return msg


def plane_rotation(z, x):
    """Columns x, y, z with z up the plane normal and x along x (both base frame)."""
    x = x - (x @ z) * z
    x /= np.linalg.norm(x)
    return np.column_stack((x, np.cross(z, x), z))


def basket_summary(basket, reason, params):
    if basket is None:
        return reason
    cut = f' cut {basket.cut}' if basket.cut else ''
    return (f'basket rim {basket.length_m * 1000:.0f}x{basket.width_m * 1000:.0f}mm'
            f' (known {params.basket_length * 1000:.0f}x{params.basket_width * 1000:.0f}){cut}')


def neighbor_summary(g):
    """Neighbor state and tops under each candidate's closing fingers per side, then the usable
    candidates in plan_grasp's order (preference); '' when the check is off."""
    parts = [f'{c.name} {STATES[c.neighbor_state]} {c.neighbor * 1000:.0f}mm [{c.neighbor_note}]'
             for c in g.candidates if c.neighbor_note]
    if not parts:
        return ''
    order = ' > '.join(f'{c.name}({STATES[c.neighbor_state]}'
                       + (f' dip {c.intrusion * 1000:.1f}mm' if c.forced else '')
                       + f' turn {math.degrees(abs(c.wrist_turn)):.0f}deg)'
                       for c in sorted((c for c in g.candidates if not c.reason), key=preference))
    return ' neighbors ' + '; '.join(parts) + (f'; priority {order}' if order else '')


def grasp_summary(g):
    top = (f'{g.target.pose_label} top {g.length_m * 1000:.0f}x{g.width_m * 1000:.0f}mm'
           f' h {g.target.top_height * 1000:.0f}mm')
    if g.chosen is None:
        return f'{top}: {g.reason}{neighbor_summary(g)}'
    x, y, z = g.position
    return (f'{top} {g.chosen.name} open {g.chosen.opening * 1000:.0f}mm'
            f' tilt {math.degrees(g.chosen.tilt):.0f}deg'
            + (f' roll {math.degrees(g.chosen.roll):+.0f}deg' if g.chosen.roll else '')
            + f' grasp ({x:.3f}, {y:.3f}, {z:.3f}) tip z {g.tip[2]:.3f} hover z {g.hover[2]:.3f}'
            f' wrist turn {math.degrees(g.wrist_turn):+.0f}deg table z {g.table_z:.3f}'
            + (f' FORCED over a neighbor, dip {g.chosen.intrusion * 1000:.1f}mm'
               if g.chosen.forced else '')
            + (f' centered-{g.chosen.name}' if g.chosen.vertical_retry else '')
            + (' shallow' if g.chosen.shallow else '')
            + neighbor_summary(g))


def plan_info(ok, message, grasp):
    """The last plan for the viewer (JSON). grasp: the published one, None = nothing to show."""
    info = {'time': time.strftime('%H:%M:%S'), 'ok': ok, 'message': message}
    if grasp is not None and grasp.chosen is not None:
        c, frames = grasp.chosen, re.search(r'frames (\d+/\d+)', message)
        info['grasp'] = {
            'pose': grasp.target.pose_label, 'height_mm': round(grasp.target.top_height * 1000),
            'size_mm': [round(grasp.length_m * 1000), round(grasp.width_m * 1000)],
            'side': c.name, 'open_mm': round(c.opening * 1000),
            'tilt_deg': round(math.degrees(c.tilt)), 'roll_deg': round(math.degrees(c.roll)),
            'turn_deg': round(math.degrees(grasp.wrist_turn)), 'forced': c.forced,
            'xyz': [round(float(v), 3) for v in grasp.position],
            'frames': frames[1] if frames else ''}
    return json.dumps(info)


def bias_summary(p):
    return (f'tip below ee {p.tip_below_end_effector * 1000:.0f}mm, camera bias x/y/z'
            f' {p.camera_x_bias * 1000:+.0f}/{p.camera_y_bias * 1000:+.0f}/'
            f'{p.camera_z_bias * 1000:+.0f}mm, arm z bias {p.arm_z_bias * 1000:+.0f}mm')


PLAN_STEPS = ('neighbors', 'object', 'depth', 'basket', 'grasp', 'publish')  # plan_object, publish_object
GRASP_STEPS = ('points', 'upright', 'narrow', 'roll', 'backup', 'options')  # inside plan_grasp


def checks_summary(c):
    """Point counts and collision checks of plan_grasp (count x seconds, parts in seconds)."""
    def part(name):
        return f'{c.get(name + ":n", 0)}x {c.get(name, 0.0):.2f} s'

    def parts(prefix, names):
        return ', '.join(f'{name} {c.get(f"{prefix}:{name}", 0.0):.2f}' for name in names)
    return (f'checks [points {c.get("points:n", 0)}/{c.get("finger_points:n", 0)},'
            f' upright depth {c.get("reachable:n", 0)}/{c.get("slab:n", 0)},'
            f' finger {part("finger")} ({parts("finger", ("rel", "proj", "shape", "mask"))}),'
            f' body {part("body")} ({parts("body", ("proj", "mask"))}),'
            f' body reused {c.get("body_reuse:n", 0)}, lying blocked {c.get("lying_blocked:n", 0)},'
            f' cell overlaps {c.get("cell_overlap:n", 0)},'
            f' narrow retries {c.get("narrow_retry:n", 0)},'
            f' rolled {part("rolled")}, roll_grid {part("roll_grid")},'
            f' backup_rolls {part("backup_rolls")}]')


def timing_summary(collect, frames, compute, timings, grasp_timings, checks=None, buffered=0):
    """One log line: collect and compute seconds, compute split by step (summed over objects)."""
    steps = [(name, timings.get(name, 0.0)) for name in PLAN_STEPS]
    steps.append(('other', compute - sum(t for _, t in steps)))
    grasp = [(name, grasp_timings.get(name, 0.0)) for name in GRASP_STEPS]
    return (f'plan timing: collect {collect:.2f} s ({frames} frames, {buffered} buffered),'
            f' compute {compute:.2f} s ['
            + ', '.join(f'{name} {t:.4f}' if name == 'neighbors' else f'{name} {t:.2f}'
                        for name, t in steps) + '], grasp ['
            + ', '.join(f'{name} {t:.2f}' for name, t in grasp) + ']'
            + ('' if checks is None else ' ' + checks_summary(checks)))


class GraspPlannerNode(Node):
    """On plan: object_observations + aligned depth + TF -> grasp and hover poses (no motion)."""

    def __init__(self):
        super().__init__('grasp_planner')
        declare_camera_parameters(self)
        self.declare_parameter('observation_topic', '')  # empty = ffw_vision's for camera_id
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('end_effector_frame', 'end_effector_r_link')
        self.declare_parameter('depth_scale', 0.001)  # meters per 16UC1 unit
        self.declare_parameter('frames', 10)  # observations merged per plan
        self.declare_parameter('min_frames', 7)
        self.declare_parameter('timeout_sec', 5.0)
        self.declare_parameter('max_center_jitter_px', 3.0)
        self.declare_parameter('angle_agree_deg', 20.0)  # frame angles this close are one group
        self.declare_parameter('object_radius_px', 10.0)  # same object in the next frame
        self.declare_parameter('standing_min_height', 0.0)  # m; pose from median height, 0 = vote
        # standing objects first (a standing one left in the basket hits the cup while pouring)
        self.declare_parameter('standing_first', True)
        # after standing_first: score = highest median score, right_first = smallest base y
        self.declare_parameter('order', 'score')
        self.declare_parameter('max_camera_motion', 0.002)  # m between first and last frame
        self.declare_parameter('max_camera_turn_deg', 0.5)
        self.declare_parameter('skip_radius', 0.025)  # m: skip_last leaves out objects this near
        self.declare_parameter('buffered_max_age', 5.0)  # s: reuse frames from before plan, 0 = off
        self.config = load_camera_config(self)
        self.params = declare_dataclass(self, GraspParams())
        self.check_params = declare_dataclass(self, GraspCheckParams())
        observation_topic = (self.get_parameter('observation_topic').value
                             or f'/ffw_vision/{self.config.camera_id}/object_observations')
        if not self.config.depth_topic or not self.config.camera_info_topic:
            raise ValueError('grasp_planner needs depth_topic and camera_info_topic')
        names = ('base_frame', 'end_effector_frame', 'depth_scale', 'frames', 'min_frames',
                 'timeout_sec', 'max_center_jitter_px', 'angle_agree_deg', 'object_radius_px',
                 'standing_min_height', 'standing_first', 'order', 'max_camera_motion',
                 'max_camera_turn_deg', 'skip_radius', 'buffered_max_age')
        for name in names:
            setattr(self, name, self.get_parameter(name).value)
        if self.order not in ('score', 'right_first'):
            raise ValueError(f"order must be 'score' or 'right_first', not '{self.order}'")

        self.lock = threading.Lock()
        self.done = threading.Event()
        self.collecting = False
        self.frames_seen = []  # (observations, depth, color or None)
        self.recent = deque(maxlen=max(int(self.frames), 1))  # latest frames, also outside plans
        self.last_end_ns = 0  # node clock at the end of the last plan
        self.depths = {}
        self.latest_depth = None  # newest depth message, for check_grasp
        self.colors = {}
        self.camera_info = None
        self.rays = None  # (key, rays) cached per CameraInfo
        self.skips = []  # base x, y of objects skip_last left out, until clear_skips
        self.last_xy = None  # base x, y of the object the last plan chose
        self.timings = {}  # seconds per PLAN_STEPS name in the current plan
        self.grasp_timings = {}  # seconds per GRASP_STEPS name in the current plan
        self.check_timings = {}  # plan_grasp collision check counts and seconds (checks_summary)
        self.depth_of = {}  # id(grasp) -> merged depth of that planned object (scene_objects)
        self.last_debug = None  # (grasp, basket, plane, header, image) for selected_option redraw
        self.last_drawn_option = None
        self.recent_separation_pushes = deque(maxlen=3)  # recent (start_xy, direction) to avoid ping-pong
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.grasp_pub = self.create_publisher(PoseStamped, 'grasp_pose', LATCHED)
        self.hover_pub = self.create_publisher(PoseStamped, 'hover_pose', LATCHED)
        self.opening_pub = self.create_publisher(Float64, 'gripper_opening', LATCHED)
        self.debug_pub = self.create_publisher(Image, 'debug_image', LATCHED)
        self.text_pub = self.create_publisher(String, 'debug_info', LATCHED)  # last plan's answer
        # 3D grasp claw geometry in base_frame for real-time TF2 AR projection on live RGB
        self.overlay_3d_pub = self.create_publisher(String, 'grasp_overlay_3d', LATCHED)
        self.basket_pub = self.create_publisher(PoseStamped, 'basket_pose', LATCHED)
        self.table_pub = self.create_publisher(PoseStamped, 'table_pose', LATCHED)
        self.object_pub = self.create_publisher(PoseStamped, 'object_pose', LATCHED)
        # every usable candidate x free tilt, chosen first; info rows: opening, tilt, 0=A 1=B, turn
        self.options_pub = self.create_publisher(PoseArray, 'grasp_candidates', LATCHED)
        self.info_pub = self.create_publisher(Float64MultiArray, 'grasp_candidate_info', LATCHED)
        # every ranked object as a box (ns target/object, id = rank), the basket ceiling, unboxed
        self.scene_pub = self.create_publisher(MarkerArray, 'scene_objects', LATCHED)
        # latest rule-based separation plan JSON (empty string when no cluster separation applies)
        self.separation_pub = self.create_publisher(String, 'separation_plan', LATCHED)
        inputs = ReentrantCallbackGroup()
        self.create_subscription(
            ObjectObservationArray, observation_topic, self.on_observations, 10,
            callback_group=inputs)
        self.create_subscription(
            Image, self.config.depth_topic, self.on_depth, qos_profile_sensor_data,
            callback_group=inputs)
        self.create_subscription(
            Image, self.config.image_topic, self.on_color, qos_profile_sensor_data,
            callback_group=inputs)
        self.create_subscription(
            CameraInfo, self.config.camera_info_topic, self.on_camera_info,
            qos_profile_sensor_data, callback_group=inputs)
        services = MutuallyExclusiveCallbackGroup()  # one at a time: they share the skips
        self.create_subscription(
            Int32, 'selected_option', self.on_selected_option, 10, callback_group=services)
        self.create_service(Trigger, 'plan', self.on_plan, callback_group=services)
        self.create_service(
            Trigger, 'plan_separation', self.on_plan_separation, callback_group=services)
        self.create_service(Trigger, 'skip_last', self.on_skip_last, callback_group=services)
        self.create_service(Trigger, 'clear_skips', self.on_clear_skips, callback_group=services)
        # beside a plan: it only reads the latest depth
        self.create_service(CheckGrasp, 'check_grasp', self.on_check_grasp, callback_group=inputs)
        self.get_logger().info(
            f'planning from {observation_topic} into {self.base_frame} for '
            f'{self.end_effector_frame} with {self.params} on {self.config}')

    def on_camera_info(self, msg):
        self.camera_info = msg

    def on_depth(self, msg):
        self.latest_depth = msg
        self.store(self.depths, msg)

    def on_color(self, msg):
        self.store(self.colors, msg)

    def store(self, buffer, msg):
        with self.lock:
            buffer[stamp_to_ns(msg.header.stamp)] = msg
            if len(buffer) > BUFFER_SIZE:
                del buffer[min(buffer)]

    def on_observations(self, msg):
        stamp = stamp_to_ns(msg.header.stamp)
        with self.lock:
            depth = self.depths.pop(stamp, None)
            color = self.colors.pop(stamp, None)
            if depth is None:
                return
            self.recent.append((msg, depth, color))
            if not self.collecting:
                return
            self.frames_seen.append((msg, depth, color))
            if len(self.frames_seen) >= self.frames:
                self.collecting = False
                self.done.set()

    def rays_for(self, info):
        key = (info.width, info.height, tuple(info.k), tuple(info.d))
        if self.rays is None or self.rays[0] != key:
            self.rays = (key, pixel_rays(info.width, info.height, info.k, info.d))
        return self.rays[1]

    def lookup(self, target, source, stamp):
        return transform_parts(self.tf_buffer.lookup_transform(target, source, stamp, TF_TIMEOUT))

    def on_plan(self, request, response):
        self.timings, self.grasp_timings, self.check_timings = {}, {}, {}
        self.depth_of = {}
        self.shown = None
        start = time.perf_counter()
        buffered = self.buffered_frames()
        with self.lock:
            self.frames_seen = list(buffered)  # a copy: buffered stays the logged count
            self.done.clear()
            self.collecting = len(buffered) < self.frames
            if not self.collecting:
                self.done.set()
        self.done.wait(self.timeout_sec)
        collect = time.perf_counter() - start
        with self.lock:
            self.collecting = False
            frames = self.frames_seen
        self.last_xy = None
        start = time.perf_counter()
        try:
            response.message = self.plan(frames)
            compute = time.perf_counter() - start
            response.success = True
            self.get_logger().info(response.message)
        except (ValueError, tf2_ros.TransformException) as error:
            compute = time.perf_counter() - start
            kind = error.kind if isinstance(error, PlanFailure) else 'view'
            response.success = False
            response.message = f'{kind}: {len(frames)} frames: {error}'
            self.get_logger().warn(response.message)
        self.text_pub.publish(String(data=plan_info(response.success, response.message,
                                                    self.shown)))
        self.get_logger().info(timing_summary(collect, len(frames), compute, self.timings,
                                              self.grasp_timings, self.check_timings,
                                              len(buffered)))
        self.last_end_ns = self.get_clock().now().nanoseconds
        return response

    def buffered_frames(self):
        """Kept frames taken after the last plan, recently and from the request's camera pose."""
        if self.buffered_max_age <= 0:
            return []
        request_ns = self.get_clock().now().nanoseconds
        with self.lock:
            kept = list(self.recent)
        if not kept:
            return []

        def pose_at(header, stamp):
            try:  # no wait: a missing transform only drops this frame
                return transform_parts(self.tf_buffer.lookup_transform(
                    self.base_frame, header.frame_id, stamp))
            except tf2_ros.TransformException:
                return None
        now = pose_at(kept[-1][0].header, Time())
        which, _ = select_buffered(
            [stamp_to_ns(f[0].header.stamp) for f in kept], request_ns, self.last_end_ns,
            self.buffered_max_age, lambda i: pose_at(kept[i][0].header,
                                                     Time.from_msg(kept[i][0].header.stamp)),
            now, self.frames, BUFFERED_MAX_MOVE, BUFFERED_MAX_TURN_DEG)
        return [kept[i] for i in which]

    def on_plan_separation(self, request, response):
        """Fresh observation -> rule-based eccentric diagonal push candidates (no motion)."""
        self.separation_pub.publish(String(data=''))
        start = time.perf_counter()
        with self.lock:
            self.frames_seen = []  # Always require fresh frames after returning to observe.
            self.done.clear()
            self.collecting = True
        self.done.wait(self.timeout_sec)
        with self.lock:
            self.collecting = False
            frames = self.frames_seen
        try:
            plan = self.plan_separation_from_frames(frames)
            if not plan.ok:
                response.success = False
                response.message = f'no_candidate: {len(frames)} frames: {plan.reason}'
                self.get_logger().warn(f'separation: {response.message}')
                return response
            self.separation_pub.publish(String(data=json.dumps(plan.to_dict())))
            best = plan.candidates[0]
            best_dir = (best.end_xy - best.start_xy) / max(best.length, 1e-9)
            self.recent_separation_pushes.append((best.start_xy.copy(), best_dir))
            elapsed = time.perf_counter() - start
            response.success = True
            response.message = (
                f'separation: {len(plan.candidates)} candidates for {len(plan.cells)} cells; '
                f'best cell #{best.cell_id} {"broad" if best.is_broad else "narrow"} '
                f'off {best.offset * 1000:+.0f}mm ang {best.angle_deg:+d}deg '
                f'len {best.length * 1000:.0f}mm tip {best.tip_above_floor * 1000:.0f}mm '
                f'wall {best.wall_clearance * 1000:.0f}mm ({elapsed:.2f}s)'
            )
            self.get_logger().info(response.message)
        except (ValueError, tf2_ros.TransformException) as error:
            response.success = False
            response.message = f'view: {len(frames)} frames: {error}'
            self.get_logger().warn(f'separation: {response.message}')
        return response

    def plan_separation_from_frames(self, frames):
        """Build a fresh SeparationPlan from collected frames (no grasp execution)."""
        info = self.camera_info
        if info is None:
            raise ValueError('no camera_info yet')
        if not frames:
            raise ValueError(f'no observation with depth in {self.timeout_sec:g} s')
        found, used = [], []
        for frame in frames:
            obs = frame[0]
            valid = [target_from_msg(o) for o in obs.objects
                     if o.status == ObjectObservation.STATUS_VALID]
            if pick_target(valid) is not None and obs.has_support_plane:
                found.append(valid)
                used.append(frame)
        if not found:
            raise ValueError('no usable objects in separation view')
        plane = merge_planes([frame[0].support_plane for frame in used])
        ranked = rank_objects(found, self.object_radius_px, self.min_frames,
                              self.standing_first, self.standing_min_height)
        stable = neighbor_targets(ranked, self.max_center_jitter_px, self.min_frames,
                                  self.standing_min_height, self.angle_agree_deg,
                                  (info.k, info.d, *plane))
        depth_neighbors = depth_only_neighbors(ranked, stable)
        last_obs = used[-1][0]
        rotation, translation = self.lookup(self.base_frame, last_obs.header.frame_id,
                                            Time.from_msg(last_obs.header.stamp))
        depths = np.stack([depth_from_msg(f[1], self.depth_scale) for f in used])
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            depth = np.nanmedian(depths, axis=0)
        color = used[-1][2]
        image = color_from_msg(color) if color is not None else None
        if image is None:
            raise ValueError('no color image for basket fit')
        basket, basket_reason = fit_basket(image, depth, info.k, info.d,
                                           self.rays_for(info), plane, self.params)
        if basket is None:
            raise ValueError(f'basket not found: {basket_reason}')
        cells = cells_from_observations(stable, depth_neighbors, basket, plane,
                                        info.k, info.d, self.params)
        origin_base, rot_base = basket_base_frame(basket, plane[0], rotation, translation,
                                                  self.params)
        return plan_separation(
            cells, origin_base, rot_base, self.params,
            stamp_ns=self.get_clock().now().nanoseconds,
            hover_height=self.params.hover_height,
            previous_pushes=self.recent_separation_pushes,
        )

    def on_skip_last(self, request, response):
        """Leave the object of the last plan out of the next plans (the arm found no path)."""
        response.success = self.last_xy is not None
        if response.success:
            self.skips.append(self.last_xy)
            self.last_xy = None
        response.message = f'{len(self.skips)} skipped: ' + ', '.join(
            f'({x:.3f}, {y:.3f})' for x, y in self.skips)
        return response

    def on_clear_skips(self, request, response):
        self.skips = []
        self.recent_separation_pushes.clear()
        response.success = True
        response.message = '0 skipped'
        return response

    def on_check_grasp(self, request, response):
        """Near share of the hand's depth roi in the latest frame; the caller decides."""
        depth = self.latest_depth
        if depth is None:
            response.message = 'no depth yet'
            return response
        response.stamp = depth.header.stamp
        if stamp_to_ns(depth.header.stamp) < stamp_to_ns(request.not_before):
            response.message = 'no depth frame since the request time'
            return response
        try:
            response.near, response.valid = grasp_shares(
                depth_from_msg(depth, self.depth_scale), self.check_params)
            response.measured = True
        except ValueError as error:
            response.message = str(error)
        return response

    def plan(self, frames):
        info = self.camera_info
        if info is None:
            raise PlanFailure('view', 'no camera_info yet')
        if not frames:
            raise PlanFailure('view', f'no observation with depth in {self.timeout_sec:g} s')
        found, used = [], []
        seen = usable = False
        for frame in frames:
            obs = frame[0]
            valid = [target_from_msg(o) for o in obs.objects
                     if o.status == ObjectObservation.STATUS_VALID]
            seen = seen or bool(obs.objects)
            usable = usable or pick_target(valid) is not None
            if pick_target(valid) is not None and obs.has_support_plane:
                found.append(valid)
                used.append(frame)
        if not found:
            if not seen:
                raise PlanFailure('empty', 'no object in any frame')
            if usable:
                raise PlanFailure('view', 'no support plane in the frames with a target')
            raise PlanFailure('unsure', "objects seen but none usable ('?' or no height)")
        # objects best first (standing ones first, then the highest median score or the
        # rightmost); the first one with a grasp wins
        def rightmost(targets, which):  # larger first: the robot's right is base -y
            return -self.base_y(targets, [used[i] for i in which], info)
        key = rightmost if self.order == 'right_first' else None
        ranked = rank_objects(found, self.object_radius_px, self.min_frames,
                              self.standing_first, self.standing_min_height, key)
        seen = sum(len(targets) >= self.min_frames for targets, _ in ranked)
        standing = sum(len(targets) >= self.min_frames
                       and is_standing(targets, self.standing_min_height)
                       for targets, _ in ranked)
        then = 'rightmost' if self.order == 'right_first' else 'highest score'
        order = f'standing first, then {then}' if self.standing_first else then
        # Use only this plan's observations. A skipped cell is still an obstacle.
        start = time.perf_counter()
        plane = merge_planes([frame[0].support_plane for frame in used])
        stable = neighbor_targets(ranked, self.max_center_jitter_px, self.min_frames,
                                  self.standing_min_height, self.angle_agree_deg,
                                  (info.k, info.d, *plane))
        depth_neighbors = depth_only_neighbors(ranked, stable)
        add_time(self.timings, 'neighbors', start)

        def try_cell(n, targets, which, force=False):
            others = [(rank, t) for rank, t in stable.items() if rank != n]
            return self.plan_object(targets, [used[i] for i in which], info, len(frames),
                                    force=force, neighbors=others, depth_neighbors=depth_neighbors)

        reasons, failed, failed_grasps, skipped, pushable = [], None, [], 0, []
        for n, (targets, which) in enumerate(ranked, 1):
            try:
                result = try_cell(n, targets, which)
            except PlanFailure:
                raise
            except ValueError as error:
                skipped += str(error).startswith('skipped')
                reasons.append(f'#{n} {error}')
                continue
            grasp = result[0]
            if grasp.chosen is None:
                reasons.append(f'#{n} {grasp_summary(grasp)}')
                failed = failed or result
                failed_grasps.append(grasp)
                dip = force_dip(grasp, self.params)
                if dip is not None:
                    pushable.append((dip, n, targets, which))
                continue
            self.recent_separation_pushes.clear()
            self.separation_pub.publish(String(data=''))
            self.publish_chosen(ranked, frames, result, n)
            others = (f' (object {n} of {len(ranked)}, {order}, {standing} of {seen} standing; '
                      + '; '.join(reasons) + ')' if n > 1
                      else f' ({order} of {seen} objects, {standing} standing)' if seen > 1
                      else '')
            return f'{result[1]}{others}; {len(grasp.options)} options'
        # no object has a safe grasp (then the one that dips least over its
        # neighbor, min_grip_depth deep, instead of stopping); stable sort keeps the rank order
        for dip, n, targets, which in sorted(pushable, key=lambda e: e[0]):
            try:
                result = try_cell(n, targets, which, force=True)
            except PlanFailure:
                raise
            except ValueError as error:
                reasons.append(f'#{n} forced: {error}')
                continue
            grasp = result[0]
            if grasp.chosen is None:
                reasons.append(f'#{n} forced: {grasp.reason}')
                continue
            self.recent_separation_pushes.clear()
            self.separation_pub.publish(String(data=''))
            self.publish_chosen(ranked, frames, result, n)
            return (f'{result[1]} (object {n} of {len(ranked)} forced, none safe, least dip'
                    f' first of {len(pushable)}; ' + '; '.join(reasons)
                    + f'); {len(grasp.options)} options')
        if failed is not None:
            start = time.perf_counter()
            self.publish_object(*failed)  # the scene and the image of the best object tried
            add_time(self.timings, 'publish', start)
            self.publish_scene_objects(ranked, frames, failed, None)
        cluster_blocked = is_cluster_blocked(failed_grasps, len(ranked), skipped)
        if cluster_blocked and failed is not None and failed[2][0] is not None:
            try:
                basket = failed[2][0]
                fail_plane, fail_rot, fail_trans = failed[3], failed[4], failed[5]
                cells = cells_from_observations(stable, depth_neighbors, basket, fail_plane,
                                                info.k, info.d, self.params)
                origin_base, rot_base = basket_base_frame(
                    basket, fail_plane[0], fail_rot, fail_trans, self.params)
                sep = plan_separation(
                    cells, origin_base, rot_base, self.params,
                    stamp_ns=self.get_clock().now().nanoseconds,
                    hover_height=self.params.hover_height,
                )
                self.separation_pub.publish(String(data=json.dumps(sep.to_dict())))
            except Exception as err:
                self.get_logger().warn(f'separation preview failed: {err}')
        else:
            self.separation_pub.publish(String(data=''))
        kind = ('skipped' if skipped == len(ranked)
                else 'cluster' if cluster_blocked
                else 'objects')
        raise PlanFailure(kind,
                          f'{len(ranked)} objects, none graspable: '
                          + '; '.join(reasons))

    def publish_chosen(self, ranked, frames, result, n):
        start = time.perf_counter()
        self.publish_object(*result)
        add_time(self.timings, 'publish', start)
        self.publish_scene_objects(ranked, frames, result, n)
        self.last_xy = result[-1]

    def base_y(self, targets, used, info):
        """Base y of an object's top center for ordering only: median pixel and top height on
        the merged plane of its frames, at the camera pose of its last frame."""
        plane = merge_planes([frame[0].support_plane for frame in used])
        header = used[-1][0].header
        rotation, translation = self.lookup(self.base_frame, header.frame_id,
                                            Time.from_msg(header.stamp))
        top = on_plane(float(np.median([t.u for t in targets])),
                       float(np.median([t.v for t in targets])), info.k, info.d, plane[0],
                       plane[1], float(np.median([t.top_height for t in targets])))
        return float((rotation @ top + translation)[1])

    def plan_object(self, targets, used, info, total, force=False, neighbors=(),
                    depth_neighbors=()):
        """Grasp of one object over its frames: (grasp, summary, basket, plane, rotation,
        translation, stamp, color, base x, y). ValueError = this object only; PlanFailure =
        the view (no other object would do better). force: plan_grasp's."""
        start = time.perf_counter()
        planes = [frame[0].support_plane for frame in used]
        target, kept = merge_targets(targets, self.max_center_jitter_px, self.min_frames,
                                     self.standing_min_height, self.angle_agree_deg,
                                     angles=plane_angles(targets, info.k, info.d,
                                                         *merge_planes(planes)))
        plane = merge_planes([planes[i] for i in kept])
        kept_frames = [used[i] for i in kept]
        first, last = kept_frames[0][0].header, kept_frames[-1][0].header
        size = (kept_frames[-1][0].image_width, kept_frames[-1][0].image_height)
        if (info.width, info.height) != size:
            raise PlanFailure('view', f'camera_info {info.width}x{info.height} does not match'
                              ' image')

        # camera must not move while the frames are merged
        r0, t0 = self.lookup(self.base_frame, first.frame_id, Time.from_msg(first.stamp))
        rotation, translation = self.lookup(self.base_frame, last.frame_id,
                                            Time.from_msg(last.stamp))
        moved = np.linalg.norm(translation - t0)
        turned = math.degrees(math.acos(np.clip((np.trace(r0.T @ rotation) - 1) / 2, -1, 1)))
        if moved > self.max_camera_motion or turned > self.max_camera_turn_deg:
            raise PlanFailure('view', f'camera moved {moved * 1000:.1f}mm {turned:.1f}deg'
                              ' while observing')
        p = self.params
        bias = np.array([p.camera_x_bias, p.camera_y_bias, p.camera_z_bias])
        top = on_plane(target.u, target.v, info.k, info.d, plane[0], plane[1],
                       target.top_height)
        xy = tuple(float(c) for c in (rotation @ top + translation - bias)[:2])
        if near_any(xy, self.skips, self.skip_radius):
            raise ValueError(f'skipped at ({xy[0]:.3f}, {xy[1]:.3f}): no arm path before')
        ee_rotation, _ = self.lookup(self.base_frame, self.end_effector_frame, Time())
        start = add_time(self.timings, 'object', start)

        depths = np.stack([depth_from_msg(f[1], self.depth_scale) for f in kept_frames])
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)  # all-NaN pixels stay NaN
            depth = np.nanmedian(depths, axis=0)
        color = kept_frames[-1][2]
        image = color_from_msg(color) if color is not None else None
        start = add_time(self.timings, 'depth', start)
        # the basket first: its walls are checked by the arm side's model (wall_band)
        basket, basket_reason = (fit_basket(image, depth, info.k, info.d, self.rays_for(info),
                                            plane, self.params)
                                 if image is not None else (None, 'no color image'))
        start = add_time(self.timings, 'basket', start)
        grasp = plan_grasp(target, plane, depth, info.k, info.d, self.rays_for(info),
                           rotation, translation, ee_rotation[:, 1], self.params,
                           [targets[i] for i in kept], basket, self.grasp_timings,
                           self.check_timings, force, neighbors=neighbors, color_bgr=image,
                           depth_neighbors=depth_neighbors)
        add_time(self.timings, 'grasp', start)
        self.depth_of[id(grasp)] = depth
        summary = (f'{grasp_summary(grasp)} frames {len(kept)}/{total};'
                   f' {basket_summary(basket, basket_reason, self.params)}'
                   f' ({bias_summary(self.params)})')
        return (grasp, summary, (basket, basket_reason), plane, rotation, translation,
                last.stamp, (color, image), xy)

    def publish_object(self, grasp, summary, basket, plane, rotation, translation, stamp,
                       color, xy):
        """Scene and debug image of one planned object; with a grasp also its poses."""
        self.shown = grasp
        self.last_debug = None
        self.last_drawn_option = None
        info = self.camera_info
        basket = basket[0]
        self.publish_scene(grasp, basket, plane, rotation, translation, stamp)
        color, image = color
        if image is not None:
            out = draw_grasp(image, grasp, info.k, info.d, self.params)
            if basket is not None:
                out = draw_basket(out, basket, plane[0], info.k, info.d, self.params)
            self.debug_pub.publish(image_msg(color.header, out))
            if grasp.chosen is not None and grasp.options:
                self.last_debug = (grasp, basket, plane, color.header, image, rotation, translation)
                self.last_drawn_option = 0
        self.overlay_3d_pub.publish(String(data=json.dumps(
            grasp_overlay_3d(grasp, self.params, rotation, translation, self.base_frame),
            separators=(',', ':'))))
        if grasp.chosen is None:
            return
        self.grasp_pub.publish(pose_msg(self.base_frame, stamp, grasp.position,
                                        grasp.rotation))
        self.hover_pub.publish(pose_msg(self.base_frame, stamp, grasp.hover,
                                        grasp.rotation))
        self.opening_pub.publish(Float64(data=float(grasp.chosen.opening)))
        options = PoseArray()
        options.header.frame_id = self.base_frame
        options.header.stamp = stamp
        rows = []
        for o in grasp.options:
            options.poses.append(pose_msg(self.base_frame, stamp, o.position,
                                          o.rotation).pose)
            rows += [float(o.opening), float(o.tilt), 0.0 if o.name == 'A' else 1.0,
                     float(o.wrist_turn), float(o.roll), float(o.backup)]
        self.info_pub.publish(Float64MultiArray(data=rows))
        self.options_pub.publish(options)

    def on_selected_option(self, msg):
        """Redraw debug_image with the exact grasp option selected by ffw_pick."""
        idx = int(msg.data)
        cached = self.last_debug
        info = self.camera_info
        if cached is None or info is None:
            return
        grasp, basket, plane, header, image, rotation, translation = cached
        if not grasp.options or idx < 0 or idx >= len(grasp.options):
            return
        if idx == self.last_drawn_option:
            return
        opt = grasp.options[idx]
        if opt.candidate is None:
            return
        selected = replace(grasp, chosen=opt.candidate, tip_height=opt.candidate.tip_height)
        out = draw_grasp(image, selected, info.k, info.d, self.params)
        if basket is not None:
            out = draw_basket(out, basket, plane[0], info.k, info.d, self.params)
        self.debug_pub.publish(image_msg(header, out))
        self.overlay_3d_pub.publish(String(data=json.dumps(
            grasp_overlay_3d(selected, self.params, rotation, translation, self.base_frame),
            separators=(',', ':'))))
        self.last_drawn_option = idx
        self.get_logger().info(
            f'debug_image updated to selected option #{idx} '
            f'({opt.name} tilt {math.degrees(opt.tilt):.0f} deg '
            f'roll {math.degrees(opt.roll):+.0f} deg '
            f'open {opt.opening * 1000:.0f} mm)')

    def publish_scene(self, grasp, basket, plane, rotation, translation, stamp):
        """Table under the object, object top and basket bottom, true base frame (camera bias
        removed); published even when no grasp is usable."""
        p = self.params
        bias = np.array([p.camera_x_bias, p.camera_y_bias, p.camera_z_bias])
        up = rotation @ plane[0]
        table = rotation @ (grasp.center - plane[0] * grasp.target.top_height) + translation
        self.table_pub.publish(pose_msg(self.base_frame, stamp, table - bias,
                                        plane_rotation(up, np.array([1.0, 0.0, 0.0]))))
        self.object_pub.publish(pose_msg(self.base_frame, stamp,
                                         rotation @ grasp.center + translation - bias,
                                         plane_rotation(up, rotation @ grasp.axis)))
        if basket is not None:
            self.basket_pub.publish(pose_msg(
                self.base_frame, stamp, rotation @ basket.center + translation - bias,
                plane_rotation(up, rotation @ basket.axis)))

    def publish_scene_objects(self, ranked, frames, result, target_n):
        """scene_objects and its log line for the published object (result); never raises."""
        try:
            self.scene_pub.publish(self.scene_markers(ranked, frames, result, target_n))
        except Exception as error:  # a record only: the plan stands without it
            self.get_logger().warn(f'scene objects: not published ({error})')

    def scene_markers(self, ranked, frames, result, target_n):
        """Object boxes (ns target/object, id = rank), ceiling plates (id 0 percentile, 1 max)."""
        grasp, _, (basket, _), plane, rotation, translation, stamp, _, _ = result
        info, p = self.camera_info, self.params
        normal, plane_d = plane
        bias = np.array([p.camera_x_bias, p.camera_y_bias, p.camera_z_bias])
        up = rotation @ normal

        def to_base(point):
            return rotation @ point + translation - bias

        boxes, centers, unboxed = [], [], Counter()
        for n, (targets, _) in enumerate(ranked, 1):
            centers.append(np.median([(t.u, t.v) for t in targets], axis=0))
            if len(targets) < self.min_frames:
                unboxed['few frames'] += 1
                continue
            try:
                # scene box: the largest angle group even when too few agree
                target, kept = merge_targets(targets, self.max_center_jitter_px,
                                             self.min_frames, self.standing_min_height,
                                             self.angle_agree_deg, strict_angle=False,
                                             angles=plane_angles(targets, info.k, info.d,
                                                                 normal, plane_d))
            except ValueError:
                unboxed['frames disagree'] += 1
                continue
            boxes.append((n, object_box(target, [targets[i] for i in kept], info.k, info.d,
                                        normal, plane_d)))
        # objects never usable (no ranked object there): counted in the last frame
        for o in frames[-1][0].objects:
            if o.status == ObjectObservation.STATUS_VALID and math.isfinite(o.top_height):
                continue
            if any(math.hypot(o.u - c[0], o.v - c[1]) <= self.object_radius_px for c in centers):
                continue
            unboxed['ambiguous' if o.status == ObjectObservation.STATUS_AMBIGUOUS
                    else 'no height' if not math.isfinite(o.top_height) else 'invalid'] += 1

        markers = MarkerArray()

        def add(ns, mid, kind, position, rot, scale, text=''):
            m = Marker(ns=ns, id=mid, type=kind, action=Marker.ADD, text=text)
            m.header.frame_id = self.base_frame
            m.header.stamp = stamp
            m.pose = pose_msg(self.base_frame, stamp, position, rot).pose
            m.scale.x, m.scale.y, m.scale.z = map(float, scale)
            m.color.r, m.color.g, m.color.b, m.color.a = SCENE_COLORS[ns]
            markers.markers.append(m)

        clear = Marker(action=Marker.DELETEALL)  # boxes of the plan before
        clear.header.frame_id = self.base_frame
        clear.header.stamp = stamp
        markers.markers.append(clear)
        for n, (center, axis, length, width, height) in boxes:
            add('target' if n == target_n else 'object', n, Marker.CUBE, to_base(center),
                plane_rotation(up, rotation @ axis), (length, width, height))
        ceiling, cover = 'ceiling -', ''
        depth = self.depth_of.get(id(grasp))
        if basket is not None and depth is not None and p.basket_inner_floor[0] > 0:
            # the floor's inner size less a margin: no wall at any height (they slope outward)
            size, margin = p.basket_inner_floor, SCENE_WALL_MARGIN
            points, heights = scene_points(depth, self.rays_for(info), normal, plane_d, p)
            core = basket_core(points, basket, normal, size, margin)
            inside = in_boxes(points[core], [b for _, b in boxes], normal, SCENE_BOX_TOL)
            low = p.floor_height + SCENE_FLOOR_MARGIN
            top, highest, high, held = ceiling_stats(heights[core], inside, low,
                                                     CEILING_PERCENTILE)
            area = (size[0] - 2 * margin, size[1] - 2 * margin)
            outside = boxes_outside([b for _, b in boxes], basket, normal, size, margin)
            where = (f'area {area[0] * 1000:.0f}x{area[1] * 1000:.0f} mm ({outside} boxes'
                     ' partly outside); ')
            if top is not None:
                for i, h in enumerate((top, highest)):
                    add('ceiling', i, Marker.CUBE, to_base(basket.center + normal * h),
                        plane_rotation(up, rotation @ basket.axis), (area[0], area[1], 0.001))
                ceiling = (f'ceiling p{CEILING_PERCENTILE:g} {top * 1000:.0f} mm'
                           f' max {highest * 1000:.0f} mm')
                cover = (f'; depth points above {low * 1000:.0f} mm in the area: {high},'
                         f' inside a box {held} ({100 * held // max(high, 1)}%),'
                         f' outside every box {high - held}')
            ceiling = where + ceiling
        reasons = ', '.join(f'{count} {why}' for why, count in sorted(unboxed.items()))
        total = sum(unboxed.values())
        add('unboxed', 0, Marker.TEXT_VIEW_FACING,
            to_base(basket.center if basket is not None else grasp.center) + 0.15 * UP_BASE,
            np.eye(3), (0.0, 0.0, 0.02), f'unboxed {total}' + (f': {reasons}' if reasons else ''))
        self.get_logger().info(
            f'scene objects: {len(boxes)} boxed ({sum(n == target_n for n, _ in boxes)} target),'
            f' {total} unboxed' + (f' ({reasons})' if reasons else '') + f'; {ceiling}{cover}')
        return markers


def main(args=None):
    # Ctrl+C raises KeyboardInterrupt only; shutdown happens once below
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = GraspPlannerNode()
    except (ValueError, TypeError) as error:
        get_logger('grasp_planner').error(str(error))
        rclpy.try_shutdown()
        return 1
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        # wait with a timeout: without signal handlers Ctrl+C is seen only between waits
        while rclpy.ok():
            executor.spin_once(timeout_sec=SPIN_TIMEOUT_SEC)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0

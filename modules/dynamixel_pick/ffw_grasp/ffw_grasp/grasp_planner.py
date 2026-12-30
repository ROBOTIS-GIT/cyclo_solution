from collections import Counter
from dataclasses import dataclass, replace
import math
import time

import cv2
from ffw_vision.blob_detector import normalize_angle
from ffw_vision.seg_detector import basket_masks, plane_axes, project
import numpy as np

UP = np.array([0.0, 0.0, 1.0])
FREE, UNKNOWN, OCCUPIED, WALL = 0, 1, 2, 3
STATES = ('FREE', 'UNKNOWN', 'OCCUPIED', 'WALL')
# A measured wall is distinct from a cell.
SPACE_ORDER = {FREE: 0, WALL: 1, UNKNOWN: 2, OCCUPIED: 3}
LYING_BLOCKED = 'lying: detected cell overlaps finger sweep'
LYING_SHALLOW = 'lying: insufficient grip over occluded band'


@dataclass(frozen=True)
class FingerSpace:
    height: float = 0.0
    note: str = ''
    sides: tuple = (FREE, FREE)
    wall_gap: float = math.inf

    @property
    def state(self):
        return max(self.sides, key=SPACE_ORDER.get)

    @property
    def priority(self):
        return tuple(sorted((SPACE_ORDER[v] for v in self.sides), reverse=True))


@dataclass(frozen=True)
class NarrowOpening:
    width: float
    tilts: tuple
    space: FingerSpace


@dataclass(frozen=True)
class GraspParams:
    max_open: float = 0.090  # gripper max opening, m
    clearance: float = 0.012  # opening beyond the object on each side
    min_clearance: float = 0.005  # less than this per side = too wide to grasp
    backup_clearances: tuple = (0.0,)  # m per side: also evaluate narrower openings than normal
    # Values under min_clearance are skipped (not empty: a ROS parameter needs a type).
    finger_tip: float = 0.005  # finger thickness along the closing axis at the tip
    finger_thick: float = 0.025  # ... at taper_height above the tip
    taper_height: float = 0.030
    finger_max: float = 0.030  # thickest part
    finger_width: float = 0.030  # across the closing axis at the tip
    finger_width_root: float = 0.0  # ... where the finger meets the gripper body; 0 = same
    finger_length: float = 0.0  # tip to the gripper body along the finger axis; 0 = no body check
    body_half_y: float = 0.0  # gripper body: half size along the closing axis
    body_x_min: float = 0.0  # ... extent along the end effector x axis
    body_x_max: float = 0.0
    link_start: float = 0.0  # next part up the axis (e.g. the wrist link with the camera)
    link_half_y: float = 0.0
    link_x_min: float = 0.0
    link_x_max: float = 0.0
    grasp_depth: float = 0.015  # fingertip below the top face
    floor_height: float = 0.0  # where objects rest, above the support plane (e.g. basket floor)
    floor_clearance: float = 0.012  # lowest finger point above the floor after closing
    rh_p12_sweep: bool = False  # lying cells: SG2 parallel linkage and shallow retry
    close_drop: float = 0.0  # fingertips move this far down their axis while closing
    grip_drop: float = -1.0  # ... for the closed grip depth (smaller = safer); < 0 = close_drop
    # Neighbor tops under the closing fingers (a standing target between lying cells;
    # the closing drop wedged the fingertips under the neighbors' tops and pushed them out)
    neighbor_margin: float = 0.0  # m: closed lowest finger corner above a neighbor top; 0 = off
    min_grip_depth: float = 0.0  # m: raised over a neighbor, the closed tip stays this deep
    neighbor_force_max: float = 0.0  # m: a force plan (no object had a safe grasp) closes over
    # a neighbor anyway, min_grip_depth deep, when the closed lowest finger corner dips at most
    # this far under neighbor_margin above its top (intrusion); 0 = off
    face_tol: float = 0.003  # m: the band starts this far off the gripped face (known size)
    neighbor_min_points: int = 5  # band points needed; the top has at least this many above it
    neighbor_percentile: float = 95.0  # neighbor top = this percentile of the band heights
    neighbor_floor_band: float = 0.008  # m above floor_height: a lower top is the floor
    neighbor_min_height: float = 0.0  # m: lowest neighbor top possible; the band is checked
    # seen at this height
    neighbor_occluded_height: float = 0.0  # m: an unseen band holds a neighbor this high; 0 = off
    neighbor_occluded_share: float = 0.5  # band samples unseen at least this share = unseen
    neighbor_occluded_tol: float = 0.005  # m: measured depth this much nearer = hidden
    square_ratio: float = 1.25  # measured long / short below this: which side is long is unsure
    long_side_poses: str = ''  # comma list: when unsure, open these poses for known_long
    hover_height: float = 0.10  # hover pose above the grasp pose
    obstacle_points: int = 10  # this many scene points in one finger's space = blocked
    veil_step: int = 2  # px; collision ignores pixels in the middle of a depth jump: mixed
    veil_jump: float = 0.008  # m   depth at object edges, it lands in empty space
    known_short: float = 0.0  # largest the top face can be across its short side; 0 = off
    lying_thin: float = 0.0  # other short dimension; enables the centered upright A and B retry
    known_long: float = 0.0  # ... along its long side (measured tops are eroded, so smaller)
    max_tilt_deg: float = 0.0  # tilt about the closing axis, top toward lean_x/y; 0 = vertical
    tilt_step_deg: float = 10.0  # a blocked tilt is retried this much smaller, down to vertical
    lean_x: float = -1.0  # base direction the gripper top leans to (e.g. toward the robot)
    lean_y: float = 0.0
    max_roll_deg: float = 0.0  # tilt about the across axis, only when every upright grasp is
    roll_step_deg: float = 5.0  # blocked: the top leans away from one finger; 0 = off
    roll_top_margin: float = 0.004  # m: the raised fingertip stays this far under the top face
    roll_backup: bool = False  # also list free rolls after the upright options (arm side walls)
    roll_backup_max: int = 8  # rolled backups per candidate, half per lean side
    tip_below_end_effector: float = 0.0  # fingertip below the end effector origin at grasp opening
    camera_z_bias: float = 0.0  # camera-measured base z minus true z (kept apart from arm_z_bias)
    camera_x_bias: float = 0.0  # camera-measured base x minus true x (each kept apart)
    camera_y_bias: float = 0.0
    arm_z_bias: float = 0.0  # reached base z minus commanded z of the arm
    min_depth: float = 0.07
    max_depth: float = 1.0
    basket_length: float = 0.0  # basket outer size, m; 0 = no basket measurement
    basket_width: float = 0.0
    basket_height: float = 0.0
    basket_slope_height: float = 0.0  # height above table where ramp ends; 0 = basket_height
    basket_wall_height: float = 0.0  # vertical wall top; 0 = basket_height
    basket_wall_margin: float = 0.0  # MoveIt inward offset per side
    basket_inner_top: tuple = (0.0, 0.0)  # inner length, width at the rim (walls slope)
    basket_inner_floor: tuple = (0.0, 0.0)  # ... at the floor
    ignore_unresolved_finger_depth: bool = False  # lying cells with a fitted wall model only
    wall_band: float = 0.0  # m: points this close inside a basket wall (or in it) do not block
    # the fingers (fingers may touch the walls; the body still checks them); 0 = off
    basket_rim_band: float = 0.008  # rim = blue points this close to the top level
    basket_min_points: int = 300
    basket_edge_px: int = 4  # rim points this close to the image border = side cut off
    basket_height_tol: float = 0.02  # m: a measured rim further from basket_height = not it
    basket_rim_percentile: float = 97.0  # rim top level = this percentile of blue heights
    basket_extent_percentile: float = 0.5  # rim extents leave out this percent at each end
    basket_cut_margin: float = 0.01  # m: an extent this much under the known size may be cut
    basket_cut_window: float = 0.02  # m: ... when rim points this near its end touch the border
    basket_cluster_cell: float = 0.01  # m: rim = blue points in the largest connected group on
    # the plane at this cell size (stray far points used to turn the rim box)
    basket_cluster_gap: float = 0.06  # m: groups this close are one (floor hidden behind a rim)
    basket_box_margin: float = 0.05  # m: a rim box this much over the known size = not the basket
    near_radius: float = 0.3  # m: rolled grasps check the scene points this close to the object
    basket_h_min: int = 95  # blue HSV, as ffw_vision SegParams (both get blue_basket.yaml)
    basket_h_max: int = 125
    basket_s_min: int = 120
    basket_v_min: int = 80


@dataclass(frozen=True)
class Target:
    """The ObjectObservation fields a grasp needs (pixels in the source image)."""

    u: float
    v: float
    length: float
    width: float
    angle: float
    angle_period: float
    pose_label: str
    top_height: float
    score: float


@dataclass(frozen=True)
class Candidate:
    name: str  # A: closes across the short side, B: across the long side
    close_axis: np.ndarray  # camera frame, in the support plane
    grip: float  # object size along close_axis, m
    opening: float
    blocked: int  # most scene points inside one finger's space
    reason: str  # empty = usable
    y_axis: np.ndarray  # end effector y in the base frame (horizontal, closer to the current one)
    wrist_turn: float  # rad about base z from the current end effector
    tilt: float  # rad from vertical about y_axis
    z_axis: np.ndarray  # end effector z (up the fingers) in the base frame
    lean: np.ndarray  # camera frame, in the plane: where the fingers run with height
    lean_base: np.ndarray  # the same direction in the base frame (horizontal)
    tip_height: float  # fingertip center above the support plane
    free_tilts: tuple = ()  # every unblocked tilt, largest first
    roll: float = 0.0  # rad about the across axis; + = the +close_axis fingertip is higher
    free_rolls: tuple = ()  # unblocked (tilt, roll) when no upright tilt is free
    narrow: tuple = ()  # NarrowOpening entries, widest first
    backup: bool = False  # narrowed from its normal opening
    block_points: np.ndarray = None  # camera frame points in the more blocked finger (drawing)
    forced: bool = False  # force plan: closes over the neighbor min_grip_depth deep
    intrusion: float = 0.0  # forced: least dip under neighbor_margin over its free tilts (m)
    space: FingerSpace = FingerSpace()
    shallow: bool = False  # closed tip at min_grip_depth, after normal openings fail
    vertical_retry: bool = False  # footprint clearance is valid only at zero tilt and roll
    check_closing: bool = False  # lying cell: include finger travel down to contact

    @property
    def neighbor(self):
        return self.space.height

    @property
    def neighbor_note(self):
        return self.space.note

    @property
    def neighbor_state(self):
        return self.space.state


@dataclass(frozen=True)
class Grasp:
    target: Target
    normal: np.ndarray  # support plane normal (up), camera frame
    center: np.ndarray  # top face center, camera frame
    axis: np.ndarray  # top face long side, camera frame
    length_m: float
    width_m: float
    tip_height: float  # fingertip above the support plane
    table_z: float  # support plane below the center, base z
    candidates: list
    chosen: Candidate  # None if no candidate is usable
    reason: str
    tip: np.ndarray = None  # fingertip target in true base z (camera bias removed)
    position: np.ndarray = None  # end effector command, base frame
    rotation: np.ndarray = None  # columns = end effector x, y, z in the base frame
    hover: np.ndarray = None
    wrist_turn: float = 0.0  # rad about base z from the current end effector
    options: list = None  # every usable GraspOption, chosen first


@dataclass(frozen=True)
class GraspOption:
    """One usable candidate at one unblocked tilt (and roll), as base frame poses."""

    name: str
    tilt: float
    opening: float
    wrist_turn: float
    tip: np.ndarray
    position: np.ndarray
    rotation: np.ndarray
    hover: np.ndarray
    roll: float = 0.0  # rad about the across axis; + = the fingertip on +y (end effector) higher
    backup: bool = False  # narrow, shallow or rolled: tried after every normal option
    candidate: object = None  # camera-frame Candidate matching this option (for overlay redraw)


@dataclass(frozen=True)
class Basket:
    center: np.ndarray  # outer bottom center on the support plane, camera frame
    axis: np.ndarray  # long side, camera frame, in the plane
    length_m: float  # measured rim extent (the pose uses the known size)
    width_m: float
    cut: str  # extents cut off by the image border: 'long', 'short', 'long,short' or ''


def quat_to_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(m):
    """[x, y, z, w] of a rotation matrix."""
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = 2 * math.sqrt(trace + 1)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2 * math.sqrt(1 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [s / 4, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
    elif m[1, 1] > m[2, 2]:
        s = 2 * math.sqrt(1 + m[1, 1] - m[0, 0] - m[2, 2])
        q = [(m[0, 1] + m[1, 0]) / s, s / 4, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
    else:
        s = 2 * math.sqrt(1 + m[2, 2] - m[0, 0] - m[1, 1])
        q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, s / 4, (m[1, 0] - m[0, 1]) / s]
    return [float(x) for x in q]


def pick_target(targets):
    """Target with a measured height and the highest score, or None."""
    measured = [t for t in targets if math.isfinite(t.top_height)]
    return max(measured, key=lambda t: t.score) if measured else None


def is_standing(targets, standing_min_height=0.0):
    """True if the object of these targets stands: median top height at least
    standing_min_height (> 0), else the majority pose label (as merge_targets decides)."""
    if standing_min_height > 0:
        return float(np.median([t.top_height for t in targets])) >= standing_min_height
    return Counter(t.pose_label for t in targets).most_common(1)[0][0] == 'standing'


def rank_objects(frames, radius, min_count, standing_first=False, standing_min_height=0.0,
                 key=None):
    """Objects over frames, best first: [(targets, frame indices)].

    frames: per frame, the targets Vision found. Targets with a measured height are matched
    to the objects of the frames before by center (nearest first, one per object and frame,
    within radius px), others start a new object. Order: seen in min_count frames or more
    first, then (standing_first) standing objects (is_standing; a standing one left in the
    basket hits the cup while pouring), then the higher key(targets, frame
    indices) (None = median score: the best of a single frame may change between two
    objects; the node passes -base y for the rightmost first), then more
    frames.
    """
    objects = []  # [last center, [(frame index, target)]]
    for f, targets in enumerate(frames):
        measured = [t for t in targets if math.isfinite(t.top_height)]
        pairs = sorted((math.hypot(t.u - o[0][0], t.v - o[0][1]), i, j)
                       for i, t in enumerate(measured) for j, o in enumerate(objects))
        used_t, used_o = set(), set()
        for distance, i, j in pairs:
            if distance > radius:
                break
            if i in used_t or j in used_o:
                continue
            used_t.add(i)
            used_o.add(j)
            objects[j][0] = (measured[i].u, measured[i].v)
            objects[j][1].append((f, measured[i]))
        objects += [[(t.u, t.v), [(f, t)]] for i, t in enumerate(measured) if i not in used_t]
    if not objects:
        raise ValueError('no target in any frame')

    def rank(o):
        targets = [t for _, t in o[1]]
        value = (float(np.median([t.score for t in targets])) if key is None
                 else float(key(targets, [f for f, _ in o[1]])))
        return (len(o[1]) >= min_count,
                standing_first and is_standing(targets, standing_min_height),
                value, len(o[1]))
    objects.sort(key=rank, reverse=True)  # stable: ties keep the first seen first
    return [([t for _, t in o[1]], [f for f, _ in o[1]]) for o in objects]


def pick_object(frames, radius, min_count, standing_first=False, standing_min_height=0.0):
    """The best object of rank_objects: (targets, frame indices, objects seen in min_count
    frames or more)."""
    ranked = rank_objects(frames, radius, min_count, standing_first, standing_min_height)
    seen = sum(len(targets) >= min_count for targets, _ in ranked)
    return ranked[0][0], ranked[0][1], seen


def add_time(timings, name, start):
    """Add the seconds since start to timings[name] (None = off); returns the current time."""
    now = time.perf_counter()
    if timings is not None:
        timings[name] = timings.get(name, 0.0) + now - start
    return now


def add_count(timings, name, count=1):
    """Add count to timings[name] (None = off)."""
    if timings is not None:
        timings[name] = timings.get(name, 0) + count


def near_any(xy, points, radius):
    """True if xy is within radius of one of points (base x, y)."""
    return any(math.hypot(xy[0] - p[0], xy[1] - p[1]) <= radius for p in points)


def circular_mean(angles, period):
    t = np.asarray(angles) * 2 * math.pi / period
    return math.atan2(np.sin(t).mean(), np.cos(t).mean()) * period / (2 * math.pi)


def angle_majority(angles, period, agree):
    """Indices of the largest group of angles within agree (rad, mod period) of one of them."""
    def gap(x, y):
        return abs((x - y + period / 2) % period - period / 2)
    groups = [[j for j, b in enumerate(angles) if gap(a, b) <= agree] for a in angles]
    return max(groups, key=len)


def merge_targets(targets, max_jitter, min_count, standing_min_height=0.0,
                  angle_agree_deg=20.0, strict_angle=True, angles=None):
    """Median target over frames. Returns (target, kept indices).

    Frames whose center is more than max_jitter px from the median are dropped. The pose is
    the majority label (frames with another one dropped), or with standing_min_height > 0 the
    median top height decides it once and every frame stays (a tilted object near the
    threshold flips between labels). Frames that disagree on near square (a measured ratio near
    the threshold) are kept: the shorter period says which side is long is unsure. With
    standing_min_height > 0 they are dropped from a lying object when min_count of the others
    agree on its long side (one noisy top height must not turn it 90 deg).
    The angle is the mean of the largest group within angle_agree_deg (a mean over sides
    swapped 90 deg lands diagonal); a group under min_count fails unless strict_angle is off.
    angles: plane_angles of the targets, voted on instead of the image angles: in the tilted
    view both sides of one box are not 90 deg apart. Angle and size are then those of the
    frame closest to the mean.
    """
    if not targets:
        raise ValueError('no target in any frame')
    votes = [t.angle for t in targets] if angles is None else angles
    uv = np.array([(t.u, t.v) for t in targets])
    offset = np.hypot(*(uv - np.median(uv, axis=0)).T)
    near = [i for i in range(len(targets)) if offset[i] <= max_jitter]
    if standing_min_height > 0 and near:
        height = float(np.median([targets[i].top_height for i in near]))
        pose = 'standing' if height >= standing_min_height else 'lying'
        kept = near
    else:
        poses = Counter(targets[i].pose_label for i in near)
        pose = poses.most_common(1)[0][0] if poses else None
        kept = [i for i in near if targets[i].pose_label == pose]
    if len(kept) < min_count:
        raise ValueError(f'only {len(kept)} of {len(targets)} frames agree on one target'
                         f' ({len(targets) - len(near)} moved over {max_jitter:g} px,'
                         f' {len(near) - len(kept)} with another pose)')
    period = min(targets[i].angle_period for i in kept)
    if period <= 0:
        raise ValueError('target has no orientation')
    if standing_min_height > 0 and pose == 'lying':
        sure = [i for i in kept if targets[i].angle_period >= math.pi - 1e-6]
        if len(sure) >= min_count and len(angle_majority(
                [votes[i] for i in sure], math.pi,
                math.radians(angle_agree_deg))) >= min_count:
            kept, period = sure, math.pi
    agree = angle_majority([votes[i] for i in kept], period, math.radians(angle_agree_deg))
    if strict_angle and len(agree) < min_count:
        raise ValueError(f'angles disagree: {len(agree)} of {len(kept)} frames within'
                         f' {angle_agree_deg:g} deg, {min_count} needed')
    kept = [kept[j] for j in agree]
    group = [targets[i] for i in kept]

    def median(name):
        return float(np.median([getattr(t, name) for t in group]))

    mean = circular_mean([votes[i] for i in kept], period)
    length, width, angle = median('length'), median('width'), normalize_angle(mean)
    if angles is not None:
        best = targets[min(kept, key=lambda i: abs(normalize_angle(votes[i] - mean, period)))]
        length, width, angle = best.length, best.width, best.angle
    return Target(median('u'), median('v'), length, width, angle, period,
                  pose, median('top_height'), median('score')), kept


def merge_planes(planes):
    """Median of (nx, ny, nz, d) rows, normal renormalized."""
    plane = np.median(np.asarray(planes, np.float64), axis=0)
    norm = np.linalg.norm(plane[:3])
    return plane[:3] / norm, float(plane[3])


def on_plane(u, v, k, d, normal, plane_d, height):
    """Camera-frame point seen at pixel (u, v) on the support plane raised by height."""
    camera = np.array(k, np.float64).reshape(3, 3)
    x, y = cv2.undistortPoints(np.array([[[u, v]]], np.float64), camera,
                               np.array(d, np.float64))[0, 0]
    ray = np.array([x, y, 1.0])
    return ray * (height - plane_d) / (ray @ normal)


def long_axis(t, k, d, normal, plane_d):
    """(top center, unit long axis) of a target on the plane, camera frame."""
    center = on_plane(t.u, t.v, k, d, normal, plane_d, t.top_height)
    # A nearby pixel on the same plane gives the direction of the long axis.
    toward = on_plane(t.u + 10 * math.cos(t.angle), t.v + 10 * math.sin(t.angle),
                      k, d, normal, plane_d, t.top_height)
    return center, (toward - center) / np.linalg.norm(toward - center)


def plane_angles(targets, k, d, normal, plane_d):
    """Long side direction of each target on the plane (rad, plane_axes frame)."""
    a, b = plane_axes(normal)
    axes = [long_axis(t, k, d, normal, plane_d)[1] for t in targets]
    return [math.atan2(axis @ b, axis @ a) for axis in axes]


def top_faces(targets, k, d, normal, plane_d):
    """Batch both axes and all observations in each projection/bisection step."""
    if not targets:
        return []
    centers, axes, spans = [], [], []
    for t in targets:
        center, axis = long_axis(t, k, d, normal, plane_d)
        centers.append(center)
        axes.append(axis)
        spans.extend((t.length, t.width))
    # Pairs of long/short axes share the same center. Preserve the scalar solver's
    # 40 steps and the sum of both projected half lengths under lens distortion.
    origins = np.repeat(centers, 2, axis=0)
    directions = np.empty_like(origins)
    directions[::2], directions[1::2] = axes, np.cross(normal, axes)
    pixels = project(origins, k, d)
    spans = np.asarray(spans)
    low, high = np.zeros(len(spans)), np.full(len(spans), 0.2)
    for _ in range(40):
        mid = (low + high) / 2
        delta = directions * mid[:, None]
        ends = project(np.concatenate((origins + delta, origins - delta)), k, d)
        distances = ends.reshape(2, -1, 2) - pixels
        shorter = np.hypot(distances[:, :, 0], distances[:, :, 1]).sum(axis=0) < spans
        low, high = np.where(shorter, mid, low), np.where(shorter, high, mid)
    sizes = low + high
    return list(zip(centers, axes, sizes[::2], sizes[1::2]))


def merge_faces(targets, k, d, normal, plane_d, period):
    """Top faces measured frame by frame, merged in the camera frame.

    Pixel sizes only match their own frame's angle (near square tops swap sides between frames).
    """
    faces = top_faces(targets, k, d, normal, plane_d)
    a, b = plane_axes(normal)
    angle = circular_mean([math.atan2(f[1] @ b, f[1] @ a) for f in faces], period)
    center = np.median([f[0] for f in faces], axis=0)
    return (center, math.cos(angle) * a + math.sin(angle) * b,
            float(np.median([f[2] for f in faces])), float(np.median([f[3] for f in faces])))


def veil_pixels(depth, step, jump):
    """Test only interiors where both neighbors exist, without shifted image copies."""
    veil = np.zeros(depth.shape, bool)
    h, w = depth.shape
    with np.errstate(invalid='ignore'):
        for du, dv in ((step, 0), (0, step), (step, step), (step, -step)):
            x, y = abs(du), abs(dv)
            if 2 * x >= w or 2 * y >= h:
                continue
            middle = depth[y:h-y, x:w-x]
            before = middle - depth[y-dv:h-y-dv, x-du:w-x-du]
            after = depth[y+dv:h-y+dv, x+du:w-x+du] - middle
            veil[y:h-y, x:w-x] |= (((before > jump) & (after > jump))
                                   | ((before < -jump) & (after < -jump)))
    return veil


# RH-P12-RN joint2 origin in the SG2 URDF; opposite mimic rotations keep the
# extension parallel. Only pin displacement matters, so the fixed 45 mm cancels.
_PIN_Y, _PIN_Z = 0.0493634, 0.0285
_FULL_GAP = 0.092  # config/sg2_finger.json, after opening correction
_RADIUS2 = _PIN_Y ** 2 + _PIN_Z ** 2
_OFFSET = _PIN_Y - _FULL_GAP / 2


def pin_height(gap):
    return math.sqrt(_RADIUS2 - (_OFFSET + gap / 2) ** 2)


def opening_params(params, opening, grip):
    """Per-opening axial travel. Standing cells retain their original force policy."""
    if not params.rh_p12_sweep or grip is None or not 0 < grip <= opening <= _FULL_GAP:
        return params
    drop = pin_height(grip) - pin_height(opening)
    return replace(params, close_drop=drop, grip_drop=drop)


def linkage_masks(run, along, across, opening, grip, params, inner):
    """Continuous sweep without sampling. At first reach in height and width the
    outer edge is farthest out: the pin moves inward faster than the taper grows.
    If the point is inside the gap then, the inner face passes it before contact.
    """
    start = pin_height(opening)
    end = pin_height(grip)
    final = run + (end - start)
    width = params.finger_width
    spread = params.finger_width_root - width
    possible = (final > 0) & (across <= max(width, params.finger_width_root) / 2)
    distance = np.abs(along)
    possible &= (distance >= inner) & (distance <= opening / 2 + params.finger_max)
    # Inside the final tip thickness even the latest possible reach suffices.
    tapered = spread > 0 and params.finger_length > 0
    if tapered:
        needed = np.maximum(0., (2 * across - width) * (params.finger_length / spread))
        possible &= needed <= final
    else:
        possible &= across <= width / 2
    outside = np.flatnonzero(possible & (distance > grip / 2 + params.finger_tip))
    if outside.size:
        initial = run[outside]
        drop = np.maximum(0., (needed[outside] if tapered else 0.) - initial)
        half_gap = np.sqrt(_RADIUS2 - (start + drop) ** 2) - _OFFSET
        slope = (params.finger_thick - params.finger_tip) / params.taper_height
        thick = np.minimum(params.finger_tip + slope * (initial + drop), params.finger_max)
        possible[outside] = distance[outside] <= half_gap + thick + 1e-12
    return [possible & (along > 0), possible & (along < 0)]


def closing_masks(run, along, across, opening, grip, params):
    """Use the RH-P12 linkage when enabled, else a conservative closing envelope.

    The inner face travels from opening/2 to grip/2. In the fallback, bound
    the drop independently of jaw travel. Limit target edge tolerance to
    half the free gap per side, never removing the original open finger.
    """
    gap = max(0., (opening - grip) / 2)
    inner = grip / 2 + min(params.face_tol, gap / 2)
    if params.rh_p12_sweep and 0 < grip <= opening <= _FULL_GAP:
        slope = (params.finger_thick - params.finger_tip) / params.taper_height
        if slope <= _PIN_Z / _PIN_Y:
            return linkage_masks(run, along, across, opening, grip, params, inner)
    run = run + max(0., params.close_drop, params.grip_drop)
    thick = np.minimum(params.finger_tip + (params.finger_thick - params.finger_tip)
                       * run / params.taper_height, params.finger_max)
    width = params.finger_width
    if params.finger_width_root and params.finger_length:
        width += max(0., params.finger_width_root - width) * np.clip(
            run / params.finger_length, 0.0, 1.0)
    inside = (run > 0) & (across <= width / 2)
    return [inside & (out >= inner) & (out <= opening / 2 + thick)
            for out in (along, -along)]


def finger_blocks(points, heights, center, close_axis, normal, opening, tip_height, params,
                  lean=None, tilt=0.0, timings=None, grip=None):
    """Most scene points inside either finger's space (finger_masks).

    timings: dict that gets the call count and seconds of 'finger' and its parts (None = off).
    """
    start = time.perf_counter()
    masks = finger_masks(points, heights, center, close_axis, normal, opening, tip_height,
                         params, lean, tilt, timings, grip)
    lap = time.perf_counter()
    count = max(int(m.sum()) for m in masks)
    add_time(timings, 'finger:mask', lap)
    add_time(timings, 'finger', start)
    add_count(timings, 'finger:n')
    return count


def blocking_points(points, heights, center, close_axis, normal, opening, tip_height, params,
                    lean=None, tilt=0.0, grip=None):
    """(points, heights above the plane) in the more blocked finger, for diagnostics."""
    masks = finger_masks(points, heights, center, close_axis, normal, opening, tip_height,
                         params, lean, tilt, grip=grip)
    worst = max(masks, key=lambda m: m.sum())
    return points[worst], heights[worst]


def upright_reach(heights, transverse, max_tilt, max_drop, params):
    """Conservative cross section for every upright opening, including shallow retries.

    In the direction of lean, t = sin(tilt)*(run - drop) + cos(tilt)*across.
    The tip can't dip below floor clearance after closing, and the finger is
    never wider than its root or tip. The supplied heights are table-relative.
    Rolls mix in the closing axis and must use the original cloud.
    """
    if not 0 <= max_tilt < math.pi / 2:
        return np.ones_like(heights, dtype=bool)
    span = max(params.finger_width_root, params.finger_width) / 2
    floor = params.floor_height + params.floor_clearance
    sn, cs = math.sin(max_tilt), math.cos(max_tilt)
    # The closed, tilted root can extend below its center by at most span*sin.
    low = floor - (span - params.finger_width / 2) * sn
    # across = cos(tilt)*t - sin(tilt)*(height - open_tip_height)
    high_t = (span + sn * np.maximum(0., heights - floor)) / cs
    return ((heights >= low - 1e-9) & (transverse >= -span - max_drop * sn - 1e-9)
            & (transverse <= high_t + 1e-9))


# One micrometre covers float32 depth roundoff at the model boundaries.
_CELL_EPS = 1e-6


def blocking_sources(points, heights, basket, boxes, normal, plane_d, params):
    """Attribute a blocked finger's returns without double-counting overlaps.

    A blue pixel in free space is still unexplained. Only actual 3D containment
    qualifies a point for the wall/cell attribution.
    """
    wall = np.zeros(len(points), dtype=bool)
    if (basket is not None and min(params.basket_inner_floor) > 0
            and min(params.basket_inner_top) > 0):
        wall = wall_points(points, heights, basket, normal, params)
    cell = np.zeros_like(wall)
    for _, origin, axis, length, width in boxes:
        rel = points - origin
        cell |= ((heights >= params.floor_height) & (heights <= origin @ normal + plane_d + _CELL_EPS)
                 & (np.abs(rel @ axis) <= length / 2 + _CELL_EPS)
                 & (np.abs(rel @ np.cross(normal, axis)) <= width / 2 + _CELL_EPS))
    return wall, cell & ~wall, ~(wall | cell)


def block_summary(points, basket, boxes, normal, plane_d, params, color, shape, k, d):
    wall, cell, unknown = blocking_sources(
        points, points @ normal + plane_d, basket, boxes, normal, plane_d, params)
    note = f'wall={wall.sum()} cell={cell.sum()} unresolved={unknown.sum()}'
    if color is None or color.shape != (*shape, 3) or not unknown.any():
        return note
    u, v = np.rint(project(points[unknown], k, d)).astype(int).T
    ok = (u >= 0) & (u < shape[1]) & (v >= 0) & (v < shape[0])
    if ok.any():
        _, blue = basket_masks(color[v[ok], u[ok]][None, :, :], params)
        note += f' (blue={blue.sum()})'
    return note


def finger_axis(normal, close_axis, lean, tilt):
    """Finger axis (end effector z): normal tilted by tilt toward lean, about close_axis."""
    if not tilt:
        return normal
    side = lean - (lean @ close_axis) * close_axis - (lean @ normal) * normal
    side /= np.linalg.norm(side)
    return math.cos(tilt) * normal + math.sin(tilt) * side


def from_tip(points, heights, center, normal, tip_height):
    """points - the fingertip center (tip_height above the plane, under center)."""
    rel = points - center
    rel += np.outer(heights - tip_height - rel @ normal, normal)
    return rel


def finger_masks(points, heights, center, close_axis, normal, opening, tip_height, params,
                 lean=None, tilt=0.0, timings=None, grip=None):
    """Scene points inside each finger's space, in the gripper's own frame: z = finger_axis
    (tilted toward lean), y = close_axis, x across both.

    A finger starts at its end face (square to z, through the fingertip center tip_height above
    the plane under center) and runs up z without end, so the straight approach along z passes
    only through checked space (the finger only grows upward).
    It thickens outward along y as it runs up z (finger_tip -> finger_thick over taper_height,
    at most finger_max) and widens along x (finger_width -> finger_width_root over
    finger_length).
    """
    start = time.perf_counter()
    z = finger_axis(normal, close_axis, lean, tilt)
    rel = from_tip(points, heights, center, normal, tip_height)
    start = add_time(timings, 'finger:rel', start)
    run = rel @ z  # length up the finger from its end face
    along = rel @ close_axis
    across = np.abs(rel @ np.cross(close_axis, z))
    start = add_time(timings, 'finger:proj', start)
    if grip is not None:
        masks = closing_masks(run, along, across, opening, grip, params)
        add_time(timings, 'finger:shape', start)
        return masks
    thick = np.minimum(params.finger_tip + (params.finger_thick - params.finger_tip)
                       * run / params.taper_height, params.finger_max)
    width = params.finger_width
    if params.finger_width_root and params.finger_length:
        width = width + (params.finger_width_root - width) * np.clip(
            run / params.finger_length, 0.0, 1.0)
    start = add_time(timings, 'finger:shape', start)
    near = (run > 0) & (across <= width / 2)
    masks = [near & (out >= 0) & (out <= thick)
             for out in (along - opening / 2, -along - opening / 2)]
    add_time(timings, 'finger:mask', start)
    return masks


def body_blocks(points, tip, x_axis, y_axis, z_axis, params, timings=None):
    """Scene points in the gripper body or the next link, each swept up the finger axis."""
    began = time.perf_counter()  # not start: the loop below uses that name
    a = points @ x_axis - tip @ x_axis
    b = np.abs(points @ y_axis - tip @ y_axis)
    c = points @ z_axis - tip @ z_axis
    lap = add_time(timings, 'body:proj', began)
    count = 0
    for start, half_y, x_min, x_max in (
            (params.finger_length, params.body_half_y, params.body_x_min, params.body_x_max),
            (params.link_start, params.link_half_y, params.link_x_min, params.link_x_max)):
        if half_y > 0:
            count += int(((c >= start) & (b <= half_y) & (a >= x_min) & (a <= x_max)).sum())
    add_time(timings, 'body:mask', lap)
    add_time(timings, 'body', began)
    add_count(timings, 'body:n')
    return count


def rolled_blocks(points, tip, x_axis, y_axis, z_axis, opening, params, timings=None, grip=None):
    """Most scene points inside either finger's space for any gripper frame (tip = between the
    fingertips): the finger thickens outward along y as it runs up z."""
    began = time.perf_counter()
    if grip is not None:
        run = points @ z_axis - tip @ z_axis
        along = points @ y_axis - tip @ y_axis
        across = np.abs(points @ x_axis - tip @ x_axis)
        masks = closing_masks(run, along, across, opening, grip, params)
        count = max(int(m.sum()) for m in masks)
        add_time(timings, 'rolled', began)
        add_count(timings, 'rolled:n')
        return count
    counts = []
    for side in (1, -1):
        rel = points - (tip + y_axis * side * opening / 2)
        run, out, across = rel @ z_axis, side * (rel @ y_axis), np.abs(rel @ x_axis)
        thick = np.minimum(params.finger_tip + (params.finger_thick - params.finger_tip)
                           * run / params.taper_height, params.finger_max)
        width = params.finger_width
        if params.finger_width_root and params.finger_length:
            width = width + (params.finger_width_root - width) * np.clip(
                run / params.finger_length, 0.0, 1.0)
        counts.append(int(((run > 0) & (across <= width / 2) & (out >= 0)
                           & (out <= thick)).sum()))
    add_time(timings, 'rolled', began)
    add_count(timings, 'rolled:n')
    return max(counts)


def rolled_frame(up, lean, close, tilt, roll):
    """(x, y, z) of the gripper: z tilted toward lean about close, then rolled about x by roll
    (+ raises the +close fingertip, the top leans toward -close)."""
    z1 = math.cos(tilt) * up + math.sin(tilt) * lean
    y = math.cos(roll) * close + math.sin(roll) * z1
    z = math.cos(roll) * z1 - math.sin(roll) * close
    return np.cross(y, z), y, z


def roll_tip_height(top_height, tilt, roll, opening, params):
    """Center height between the fingertips when rolled: the lower tip above the floor as in
    tip_height_for, the higher tip roll_top_margin under the top; None if both do not fit."""
    rise = opening / 2 * math.sin(abs(roll)) * math.cos(tilt)
    low = tip_height_for(0.0, tilt, params) + rise
    high = top_height - params.roll_top_margin - rise
    if low > high:
        return None
    return min(max(top_height - params.grasp_depth, low), high)


def tip_height_for(top_height, tilt, params, neighbor=0.0):
    """Fingertip center height (open): grasp_depth under the top, but the lowest finger corner
    (tilted end face, then the drop while closing) stays floor_clearance above the floor and,
    with a neighbor top under the closing fingers (neighbor_height, > 0), neighbor_margin
    above that."""
    corner = params.finger_width / 2 * math.sin(tilt) + params.close_drop * math.cos(tilt)
    lowest = params.floor_height + params.floor_clearance + corner
    if neighbor > 0:
        lowest = max(lowest, neighbor + params.neighbor_margin + corner)
    return max(top_height - params.grasp_depth, lowest)


def grip_depth(top_height, tip_height, tilt, params):
    """Closed fingertip center under the top face: the tips drop grip_drop while closing."""
    drop = params.close_drop if params.grip_drop < 0 else params.grip_drop
    return top_height - (tip_height - drop * math.cos(tilt))


def forced_tip_height(top_height, tilt, params):
    """Highest open tip for min_grip_depth, subject to the floor rule.
    A lying retry separately retains all neighbor and collision checks.
    """
    drop = params.close_drop if params.grip_drop < 0 else params.grip_drop
    return max(top_height - params.min_grip_depth + drop * math.cos(tilt),
               tip_height_for(top_height, tilt, params))


def intrusion(top_height, tilt, neighbor, params):
    """How far a forced grasp's closed lowest finger corner dips under neighbor_margin above the
    neighbor top (m, > 0 = toward or into it); least upright."""
    corner = params.finger_width / 2 * math.sin(tilt) + params.close_drop * math.cos(tilt)
    return neighbor + params.neighbor_margin + corner - forced_tip_height(top_height, tilt, params)


def force_dip(grasp, params):
    """Least intrusion a force plan of a failed grasp could take (upright, before its finger
    checks), or None: off, or no candidate refused only for its grip over a neighbor."""
    if grasp.target.pose_label != 'standing':
        return None
    if params.neighbor_force_max <= 0 or params.min_grip_depth <= 0:
        return None
    dips = [intrusion(grasp.target.top_height, 0.0, c.neighbor, params)
            for c in grasp.candidates if c.reason.startswith('neighbor')]
    dips = [d for d in dips if d <= params.neighbor_force_max + 1e-9]
    return min(dips) if dips else None


def basket_half_spans(height, params):
    """Inner half lengths at table-relative height(s), matching MoveIt basket_boxes.

    The sloped slab reaches the rim opening at basket_slope_height. From there
    the vertical box defines a constant opening up to basket_wall_height.
    """
    slope_top = params.basket_slope_height or params.basket_height
    rise = np.clip((height - params.floor_height)
                   / max(slope_top - params.floor_height, 1e-6), 0., 1.)
    floor_l, floor_w = params.basket_inner_floor
    top_l, top_w = params.basket_inner_top
    return ((floor_l + (top_l - floor_l) * rise) / 2 - params.basket_wall_margin,
            (floor_w + (top_w - floor_w) * rise) / 2 - params.basket_wall_margin)


def wall_gaps(basket, center, close_axis, normal, opening, height, params):
    # Minimum signed clearance of each open fingertip footprint in the tapered basket.
    # Used for ordering only. Full tilt, linkage and path checks still decide feasibility.
    wall_top = params.basket_wall_height or params.basket_height
    if (basket is None or min(params.basket_inner_floor) <= 0 or min(params.basket_inner_top) <= 0
            or wall_top <= params.floor_height or height > wall_top):
        return (math.inf, math.inf)
    half = np.asarray(basket_half_spans(height, params))
    axes = np.array([basket.axis, np.cross(normal, basket.axis)])
    offset = axes @ (center - basket.center)
    along = axes @ close_axis
    extent = (np.abs(along) * params.finger_tip +
              np.abs(axes @ np.cross(normal, close_axis)) * params.finger_width) / 2
    delta = along * (opening + params.finger_tip) / 2
    return tuple(float(np.min(half - np.abs(offset + sign * delta) - extent))
                 for sign in (1, -1))


def neighbor_targets(ranked, max_jitter, min_count, standing_min_height, angle_agree_deg,
                     view=None):
    """Stable merged detections for footprint vetoes. Keep failed tracks for depth only.
    view: (k, d, normal, plane_d) to vote on the plane (merge_targets angles)."""
    result = {}
    for n, (targets, _) in enumerate(ranked, 1):
        if len(targets) < min_count:
            continue
        try:
            result[n], _ = merge_targets(targets, max_jitter, min_count, standing_min_height,
                                         angle_agree_deg,
                                         angles=view and plane_angles(targets, *view))
        except ValueError:
            continue
    return result


def depth_only_neighbors(ranked, stable):
    """Last measured observation of each track that failed any stability check."""
    return [(rank, targets[-1]) for rank, (targets, _) in enumerate(ranked, 1)
            if targets and rank not in stable]


def lying_width(target, length, width, params):
    """A narrow top requires the complementary tall side above the basket floor."""
    thin, wide = params.lying_thin, params.known_short
    tol = 0.002
    if (target.pose_label == 'lying' and target.angle_period >= math.pi - 1e-6
            and 0 < thin < wide and length >= params.square_ratio * width
            and abs(length - params.known_long) <= tol and abs(width - thin) <= tol
            and abs(target.top_height - params.floor_height - wide) <= tol):
        return max(width, thin)
    return max(width, wide)


def cell_footprints(neighbors, k, d, normal, plane_d, params, *, fit_width=False):
    """Hybrid detection faces projected onto the same plane as the current grasp."""
    boxes = []
    neighbors = list(neighbors)
    faces = top_faces([t for _, t in neighbors], k, d, normal, plane_d)
    for (n, other), (origin, axis, length, width) in zip(neighbors, faces):
        if other.pose_label == 'standing':
            length = width = max(length, width, params.known_short)
        else:
            width = (lying_width(other, length, width, params) if fit_width
                     else max(width, params.known_short))
            length = max(length, params.known_long)
        boxes.append((n, origin, axis, length, width))
    return boxes


def band_obstacles(boxes, center, close_axis, normal, grip, opening, params, *,
                   vertical_tip=None):
    """First overlapping cell on either side using the four separating axes of the
    two rectangles. Include the closing sweep up to the gripped face itself."""
    hits = [None, None]
    if not boxes:
        return hits
    across = np.cross(normal, close_axis)
    inner, outer = grip / 2, opening / 2 + params.finger_tip
    span = max(params.finger_width, params.finger_width_root) / 2
    for n, origin, axis, length, width in boxes:
        if vertical_tip is not None:
            # The widest section reaches the neighbor at closure. For SG2 the
            # outside edge retreats faster than the taper grows (linkage_masks).
            run = (origin - vertical_tip) @ normal + params.neighbor_margin
            final = run + params.close_drop
            if final < 0:
                continue
            spread = max(0., params.finger_width_root - params.finger_width)
            span = (params.finger_width + spread * min(1., final / params.finger_length)) / 2
            slope = (params.finger_thick - params.finger_tip) / params.taper_height
            depth = run if slope <= _PIN_Z / _PIN_Y else final
            thick = min(params.finger_max, params.finger_tip + slope * max(0., depth))
            outer = opening / 2 + thick
        half = (outer - inner) / 2
        reach = (outer + inner) / 2
        rel = origin - center
        x, y = rel @ close_axis, rel @ across
        c, s = axis @ close_axis, axis @ across
        a, b = abs(c), abs(s)
        if abs(y) > span + (length * b + width * a) / 2:
            continue
        for i, side in enumerate((1, -1)):
            dx = x - side * reach
            if (abs(dx) <= half + (length * a + width * b) / 2
                    and abs(dx * c + y * s) <= length / 2 + half * a + span * b
                    and abs(y * c - dx * s) <= width / 2 + half * b + span * a):
                hits[i] = n
    return hits


def finger_space(points, heights, center, close_axis, normal, grip, opening, top_height,
                 params, depth=None, k=None, d=None, basket=None, walls=None,
                 check_closing=False):
    """Estimate both finger bands, preserving observations separately at each opening.

    Per finger, the band it sweeps while closing on the plane: along close_axis from face_tol
    off the gripped face (grip / 2, the known size: the target's own side points stay out) to
    the open fingertip's outer face, across as wide as the finger root. Its top is the
    neighbor_percentile height of the band points, at most the neighbor_min_points-th highest
    (a few stray points do not count); the floor is none. With neighbor_occluded_height and the
    depth image, a band mostly unseen at neighbor_min_height (unseen_share) holds a neighbor
    neighbor_occluded_height high. A side with a seen top is OCCUPIED, else mostly unseen is
    UNKNOWN, else WALL at a measured wall, otherwise FREE. With check_closing,
    FREE means no detected neighbor or occlusion, pending the 3D finger test.
    """
    if params.neighbor_margin <= 0:
        return FingerSpace()
    across_axis = np.cross(normal, close_axis)
    rel = points - center
    along, across = rel @ close_axis, np.abs(rel @ across_axis)
    inner = grip / 2 + params.face_tol
    outer = opening / 2 + params.finger_tip
    half = max(params.finger_width, params.finger_width_root) / 2
    floor = params.floor_height + params.neighbor_floor_band
    tops, notes, states = [], [], []
    gaps = wall_gaps(basket, center, close_axis, normal, opening,
                     tip_height_for(top_height, 0., params), params)
    for side, name, gap in zip((1, -1), ('+', '-'), gaps):
        out = side * along
        band = (out >= inner) & (out <= outer) & (across <= half)
        wall = gap <= 0
        if walls is not None:
            wall = wall or np.any(band & walls)
            band &= ~walls
        seen = 0.0
        # For lying cells actual returns are tested in the swept volume for
        # each tilt. Only occlusion still needs an assumed height here.
        h = () if check_closing else heights[band]
        if not check_closing and len(h) >= params.neighbor_min_points:
            seen = min(float(np.percentile(h, params.neighbor_percentile)),
                       float(np.sort(h)[-params.neighbor_min_points]))
            if seen <= floor:
                seen = 0.0
        top, state, unseen = seen, OCCUPIED if seen > 0 else FREE, ''
        if params.neighbor_occluded_height > 0 and depth is not None:
            share = unseen_share(center, close_axis, normal, side, inner, outer, half,
                                 max(params.neighbor_min_height, floor), top_height, params,
                                 depth, k, d)
            unseen = f' unseen {share:.2f}'
            if share >= params.neighbor_occluded_share:
                top = max(top, params.neighbor_occluded_height)
                state = max(state, UNKNOWN)
        if wall and state == FREE:
            state = WALL
        tops.append(top)
        states.append(state)
        measured = 'sweep' if check_closing else f'seen {seen * 1000:.0f}mm'
        notes.append(f'{name} {STATES[state]} {measured}{unseen}'
                     f' use {top * 1000:.0f}mm')
    return FingerSpace(max(tops), ', '.join(notes), tuple(states), min(gaps))


def unseen_share(center, close_axis, normal, side, inner, outer, half, height, top_height, params,
                 depth, k, d, step=0.002):
    """Share of a finger band (neighbor_height) the camera cannot see at height above the plane:
    sample points on a step grid, unseen when their pixel has no depth or is off the image, or
    when the measured surface is neighbor_occluded_tol nearer and outside the band (the target
    or another object hides it; a surface inside the band is a neighbor top, already counted)."""
    across_axis = np.cross(normal, close_axis)
    aa, cc = np.meshgrid(np.arange(inner, outer + 1e-9, step),
                         np.arange(-half, half + 1e-9, step))
    samples = (center + normal * (height - top_height)
               + np.outer(side * aa.ravel(), close_axis) + np.outer(cc.ravel(), across_axis))
    pixels = np.round(np.asarray(project(samples, k, d), np.float64).reshape(-1, 2)).astype(int)
    rows, cols = depth.shape
    inside = ((pixels[:, 0] >= 0) & (pixels[:, 0] < cols)
              & (pixels[:, 1] >= 0) & (pixels[:, 1] < rows))
    measured = np.full(len(samples), np.nan)
    measured[inside] = depth[pixels[inside, 1], pixels[inside, 0]]
    z = samples[:, 2]
    with np.errstate(invalid='ignore'):
        seen = measured >= z - params.neighbor_occluded_tol
        hit = samples * (measured / z)[:, None] - center  # the surface the pixel sees
        out = side * (hit @ close_axis)
        seen |= (out >= inner) & (out <= outer) & (np.abs(hit @ across_axis) <= half)
    return 1.0 - float(seen.mean())


def wall_points(points, heights, basket, normal, params):
    """Scene points on the measured basket's walls: from wall_band inside a wall's inner face
    (sloping between the floor and rim sizes) out to wall_band past the outer size."""
    across = np.cross(normal, basket.axis)
    x = points @ basket.axis - basket.center @ basket.axis
    y = points @ across - basket.center @ across
    half_l, half_w = basket_half_spans(heights, params)
    out_l = params.basket_length / 2 + params.wall_band
    out_w = params.basket_width / 2 + params.wall_band
    inside_out = (np.abs(x) <= out_l) & (np.abs(y) <= out_w)
    in_height = ((heights >= params.floor_height)
                 & (heights <= (params.basket_wall_height or params.basket_height)))
    return (inside_out & in_height & ((np.abs(x) >= half_l - params.wall_band)
                                      | (np.abs(y) >= half_w - params.wall_band)))


def basket_core(points, basket, normal, size, margin):
    """Points over the rectangle size (long, short) less margin a side, centered on the basket."""
    rel = points - basket.center
    x, y = rel @ basket.axis, rel @ np.cross(normal, basket.axis)
    return (np.abs(x) <= size[0] / 2 - margin) & (np.abs(y) <= size[1] / 2 - margin)


def boxes_outside(boxes, basket, normal, size, margin):
    """Object boxes whose footprint reaches past basket_core's rectangle."""
    count = 0
    for center, axis, length, width, _ in boxes:
        side = np.cross(normal, axis)
        corners = np.array([center + a * axis * length / 2 + b * side * width / 2
                            for a in (1, -1) for b in (1, -1)])
        count += bool(np.any(~basket_core(corners, basket, normal, size, margin)))
    return count


def depth_points(depth, rays, valid):
    """Back-project selected pixels in row-major order."""
    idx = np.flatnonzero(valid)
    z = depth.ravel()[idx]
    points = np.empty((idx.size, 3), dtype=np.result_type(rays, z))
    np.multiply(np.take(rays.reshape(-1, 2), idx, axis=0), z[:, None], out=points[:, :2])
    points[:, 2] = z
    return points


def scene_points(depth, rays, normal, plane_d, params):
    """(points, heights above the plane) of the usable depth pixels, as plan_grasp takes them."""
    with np.errstate(invalid='ignore'):
        valid = np.isfinite(depth) & (depth >= params.min_depth) & (depth <= params.max_depth)
    valid &= ~veil_pixels(depth, params.veil_step, params.veil_jump)
    points = depth_points(depth, rays, valid)
    return points, points @ normal + plane_d


def object_box(target, samples, k, d, normal, plane_d):
    """(center, long axis, length, width, height) camera frame: top face (merge_faces) to plane."""
    center, axis, length, width = merge_faces(samples, k, d, normal, plane_d,
                                              target.angle_period)
    return center - normal * (target.top_height / 2), axis, length, width, target.top_height


def in_boxes(points, boxes, normal, tol):
    """Points inside any object_box grown by tol on every side."""
    inside = np.zeros(len(points), bool)
    for center, axis, length, width, height in boxes:
        rel = points - center
        inside |= ((np.abs(rel @ axis) <= length / 2 + tol)
                   & (np.abs(rel @ np.cross(normal, axis)) <= width / 2 + tol)
                   & (np.abs(rel @ normal) <= height / 2 + tol))
    return inside


def ceiling_stats(heights, inside, min_height, percentile):
    """(height at percentile, max, points above min_height, of them inside); None if empty."""
    if not len(heights):
        return None, None, 0, 0
    high = heights > min_height
    return (float(np.percentile(heights, percentile)), float(heights.max()), int(high.sum()),
            int((high & inside).sum()))


def plan_grasp(target, plane, depth, k, d, rays, rotation, translation, ee_y, params,
               samples=None, basket=None, timings=None, checks=None, force=False, neighbors=(),
               color_bgr=None, depth_neighbors=()):
    """Grasp from above: end effector y along the closing axis (horizontal), z up the fingers,
    vertical or tilted about y up to max_tilt_deg.

    force: for standing cells, a tilt refused only for a shallow grip closes over a neighbor
    anyway at forced_tip_height when its intrusion stays within neighbor_force_max (for the
    case no object had a safe grasp); used only when a candidate has no
    other free tilt.

    neighbors: (rank, merged Target) for other stable cells from this observation.
    depth_neighbors: unconfirmed (rank, Target) pairs, never used for footprint vetoes.
    color_bgr: aligned image for diagnosing unresolved blocks, never a clearance signal.
    plane: (n, d) in the camera frame, n up. depth: m, NaN invalid. rays: pixel_rays of the image.
    rotation, translation: camera frame -> base frame. ee_y: current end effector y in the base.
    samples: the per-frame targets merged into target (default: target alone).
    basket: fit_basket result; with wall_band its walls are left to the arm side's model.
    timings: dict that gets the seconds of each step added (None = off).
    checks: dict that gets point counts and collision check counts and seconds (None = off).
    """
    start = time.perf_counter()
    normal, plane_d = plane
    center, axis, length, width = merge_faces(samples or [target], k, d, normal, plane_d,
                                              target.angle_period)
    tip_height = tip_height_for(target.top_height, 0.0, params)
    points, heights = scene_points(depth, rays, normal, plane_d, params)
    finger_points, finger_heights = points, heights  # what the fingers may not touch
    if basket is not None and params.wall_band > 0 and params.basket_inner_top[0] > 0:
        keep = ~wall_points(points, heights, basket, normal, params)
        finger_points, finger_heights = points[keep], heights[keep]
    # A positive wall_band explicitly selects the legacy wall-contact policy.
    inspect_walls = (basket is not None and min(params.basket_inner_floor) > 0
                     and min(params.basket_inner_top) > 0 and params.wall_band == 0
                     and (params.basket_wall_height or params.basket_height) > params.floor_height)
    standing = target.pose_label == 'standing'
    force = force and standing
    check_closing = not standing
    neighbors = tuple(neighbors)
    boxes = [] if standing else cell_footprints(neighbors, k, d, normal, plane_d, params)
    depth_boxes = boxes
    if (params.ignore_unresolved_finger_depth and target.pose_label == 'lying'
            and inspect_walls and min(params.basket_width, params.basket_length) > 0):
        # Include the target for depth attribution only, never as its own neighbor.
        own = (0, center, axis, max(length, params.known_long), max(width, params.known_short))
        depth_boxes = [*boxes, own]
        if depth_neighbors:
            depth_boxes.extend(cell_footprints(depth_neighbors, k, d, normal, plane_d, params))
        # Nothing outside the combined height interval can belong to a wall or cell.
        ceiling = max(params.basket_wall_height or params.basket_height,
                      max(origin @ normal + plane_d for _, origin, *_ in depth_boxes))
        idx = np.flatnonzero((heights >= params.floor_height) & (heights <= ceiling + _CELL_EPS))
        _, _, unknown = blocking_sources(points[idx], heights[idx], basket, depth_boxes,
                                         normal, plane_d, params)
        keep = idx[~unknown]
        finger_points, finger_heights = points[keep], heights[keep]
    if checks is not None:  # the last object planned
        checks.update({'points:n': len(points), 'finger_points:n': len(finger_points)})
    start = add_time(timings, 'points', start)

    # near square (period pi/2): which side is long is not known, open for the long one
    square = target.angle_period < math.pi - 1e-6
    long_poses = [p.strip() for p in params.long_side_poses.split(',') if p.strip()]
    if target.pose_label in long_poses and (square or length < params.square_ratio * width):
        # an eroded long top can look square: either side may be the long one
        square = True
        grips = (max(length, params.known_long),) * 2
    else:
        short = max(length if square else width, params.known_short)
        grips = (short, short) if square else (short, max(length, params.known_long))
    lean_to = np.array([params.lean_x, params.lean_y, 0.0])
    lean_to /= max(np.linalg.norm(lean_to), 1e-9)
    candidates = []
    pending = []
    opening_settings = {}

    def plan_axis(name, close_axis, grip, vertical_boxes=None):
        # Each deferred scan must retain its own axis, projections and body cache.
        nonlocal start
        opening = min(params.max_open, grip + 2 * params.clearance)
        y = rotation @ close_axis
        y = np.array([y[0], y[1], 0.0]) / math.hypot(y[0], y[1])
        if y @ ee_y < 0:  # gripper is symmetric: take the yaw closer to the current one
            y = -y
        turn = math.atan2(ee_y[0] * y[1] - ee_y[1] * y[0], ee_y[0] * y[0] + ee_y[1] * y[1])
        # tilt only about the closing axis (fingers stay parallel to the gripped faces),
        # as far as the across direction lines up with lean_to
        lean = np.array([-y[1], y[0], 0.0])
        if lean @ lean_to < 0:
            lean = -lean
        lean_cam = rotation.T @ lean
        lean_cam -= (lean_cam @ normal) * normal
        lean_cam /= np.linalg.norm(lean_cam)
        top = math.radians(params.max_tilt_deg) * abs(lean @ lean_to)
        step = math.radians(params.tilt_step_deg)
        y_cam = rotation.T @ y  # the chosen yaw sign: the body is not symmetric about it
        y_cam -= (y_cam @ normal) * normal
        y_cam /= np.linalg.norm(y_cam)
        tilts = sorted({max(top - i * step, 0.0) for i in range(int(top / step) + 1)} | {0.0},
                       reverse=True)

        # All sweeps end at the same gripped face, so a detected cell in the
        # narrowest sweep rules out every wider opening before touching the cloud.
        primary = opening
        widths = sorted({opening} | {grip + 2 * gap for gap in params.backup_clearances
                                     if params.min_clearance <= gap and grip + 2 * gap < opening})
        vertical = vertical_boxes is not None
        if vertical:
            tilts = [0.]
        for i, trial_open in enumerate(widths):
            if vertical:
                cfg = opening_params(params, trial_open, grip)
                height = tip_height_for(target.top_height, 0., cfg)
                tip = center - normal * (target.top_height - height)
                hits = band_obstacles(vertical_boxes, center, close_axis, normal, grip,
                                      trial_open, cfg, vertical_tip=tip)
            else:
                hits = band_obstacles(boxes, center, close_axis, normal, grip, trial_open, params)
            if any(hits):
                add_count(checks, 'cell_overlap:n', len(widths) - i)
                widths = widths[:i]
                break

        sweep_grip = grip if check_closing else None
        settings = {w: opening_params(params, w, sweep_grip) for w in widths}
        opening_settings[name] = settings

        def too_shallow(space, width):
            # Only a mostly unseen band has an assumed height on a lying cell.
            # If even a vertical grip is too shallow, tilting cannot help.
            if standing or space.height <= 0:
                return False
            cfg = settings[width]
            tip = tip_height_for(target.top_height, 0., cfg, space.height)
            return grip_depth(target.top_height, tip, 0., cfg) < params.min_grip_depth - 1e-9

        box_blocked = not widths
        if widths:
            # Bound all tilts along the closing axis. Reuse the much smaller
            # fingertip strip for all neighbor queries, keeping the full slab for
            # the tapered fingers and the original cloud for rolls and body checks.
            reach = widths[-1] / 2 + max(params.finger_max, params.finger_tip)
            distance = np.abs(finger_points @ close_axis - center @ close_axis)
            inside = (distance >= grip / 2 - 1e-9) & (distance <= reach + 1e-9)
            fp, fh = finger_points[inside], finger_heights[inside]
            span = max(params.finger_width, params.finger_width_root) / 2
            strip = np.abs((fp - center) @ np.cross(normal, close_axis)) <= span + 1e-9
            # YOLO already screened lying-cell footprints. Only modeled wall
            # points affect the planar status. Occlusion still uses all depth.
            band_points, band_heights = fp[strip], fh[strip]
            band_walls = (wall_points(band_points, band_heights, basket, normal, params)
                          if inspect_walls else None)
            if check_closing:
                if band_walls is None:
                    band_points, band_heights = fp[:0], fh[:0]
                else:
                    band_points = band_points[band_walls]
                    band_heights = band_heights[band_walls]
                    band_walls = np.ones(len(band_points), dtype=bool)

            def assess(width):
                return finger_space(band_points, band_heights, center, close_axis, normal,
                                    grip, width, target.top_height, settings[width], depth, k, d,
                                    basket, band_walls, check_closing)

            # A narrower band can clear an occlusion. Keep every remaining
            # opening for the geometry checks, even if its larger neighbor fails.
            opening = widths.pop()
            space = assess(opening)
            while widths and too_shallow(space, opening):
                opening = widths.pop()
                space = assess(opening)
        else:
            sides = tuple(OCCUPIED if hit else UNKNOWN for hit in hits)
            note = ' '.join(f'{sign} cell #{hit}' for sign, hit in zip('+-', hits) if hit)
            space = FingerSpace(note=note, sides=sides)

        if box_blocked or too_shallow(space, opening):
            add_count(checks, 'lying_blocked:n')
            reason = LYING_BLOCKED if box_blocked else LYING_SHALLOW
            candidates.append(Candidate(name, close_axis, grip, opening, 0, reason,
                                        y, turn, 0., UP, lean_cam, lean, tip_height,
                                        space=space))
            start = add_time(timings, 'upright', start)
            return
        if opening != primary:
            add_count(checks, 'narrow_retry:n')

        # Project the cloud once per axis. Tilt only mixes height and the
        # transverse coordinate; changing the opening only shifts the tip.
        if check_closing and params.rh_p12_sweep:
            lateral = np.cross(normal, close_axis)
            side = 1 if lateral @ lean_cam >= 0 else -1
            along = fp @ close_axis - center @ close_axis
            transverse = side * (fp @ lateral - center @ lateral)
            # Use the same signed lean coordinate for reach and every tilt.
            drop = max(max(cfg.close_drop, cfg.grip_drop) for cfg in settings.values())
            active = upright_reach(fh, transverse, top, drop, params)
            add_count(checks, 'slab:n', len(fh))
            add_count(checks, 'reachable:n', int(active.sum()))
            fp, fh = fp[active], fh[active]
            along, transverse = along[active], transverse[active]
        body_span = max(params.body_half_y, params.link_half_y)
        body_cache = {}
        bp = points[np.abs(points @ y_cam - center @ y_cam) <= body_span + 1e-9]

        def scan(width, space, force=False, raised=False):
            cfg = settings[width]
            # every tilt is checked: the motion side may need a smaller one
            # a neighbor top under the closing fingers raises the tip (shallower grip)
            nb = space.height
            free, first, last = [], None, None
            pushed, pushed_first = {}, None  # force: tilt -> intrusion, closing over nb anyway
            for tilt in tilts:
                cand_tip = tip_height_for(target.top_height, tilt, cfg, nb)
                if raised:
                    raised_tip = forced_tip_height(target.top_height, tilt, cfg)
                    if raised_tip <= cand_tip + 1e-9:
                        continue
                    cand_tip = raised_tip
                shallow = ((nb > 0 or (check_closing and cfg.rh_p12_sweep))
                           and grip_depth(target.top_height, cand_tip, tilt, cfg)
                           < cfg.min_grip_depth - 1e-9)
                dip = None
                if shallow and force:
                    dip = intrusion(target.top_height, tilt, nb, params)
                    tip = forced_tip_height(target.top_height, tilt, params)
                    if (dip <= params.neighbor_force_max + 1e-9
                            and grip_depth(target.top_height, tip, tilt, params)
                            >= params.min_grip_depth - 1e-9):
                        cand_tip, shallow = tip, False
                    else:
                        dip = None
                if shallow and width != opening:
                    continue  # no narrow diagnostic or force fallback uses this tilt
                if check_closing and cfg.rh_p12_sweep:
                    began = time.perf_counter()
                    ct, st = math.cos(tilt), math.sin(tilt)
                    dz = fh - cand_tip
                    run = ct * dz + st * transverse
                    across = np.abs(ct * transverse - st * dz)
                    masks = closing_masks(run, along, across, width, grip, cfg)
                    blocked = max(int(m.sum()) for m in masks)
                    add_count(checks, 'finger:n')
                    add_time(checks, 'finger', began)
                else:
                    blocked = finger_blocks(fp, fh, center, close_axis, normal, width,
                                            cand_tip, cfg, lean_cam, tilt, checks, grip=sweep_grip)
                key = (tilt, cand_tip)
                if blocked >= cfg.obstacle_points:
                    # A failed finger check already rules out this tilt.
                    body = 0
                elif key in body_cache:
                    body = body_cache[key]
                    add_count(checks, 'body_reuse:n')
                else:
                    z_cam = math.cos(tilt) * normal + math.sin(tilt) * lean_cam
                    tip_point = center - normal * (target.top_height - cand_tip)
                    body = body_blocks(bp, tip_point, np.cross(y_cam, z_cam),
                                       y_cam, z_cam, params, checks)
                    body_cache[key] = body
                last = (tilt, cand_tip, blocked, body, shallow)
                if max(blocked, body) < params.obstacle_points and not shallow:
                    if dip is None:
                        free.append(tilt)
                        first = first or last
                    else:
                        pushed[tilt] = dip
                        pushed_first = pushed_first or last
            if not free and pushed:  # forced only when nothing else is free
                return list(pushed), pushed_first, last, min(pushed.values())
            return free, first, last, None
        free, first, last, dip = scan(opening, space, force)
        neighbor = space.height
        # the candidate is shown at its largest free tilt
        tilt, cand_tip, blocked, body, shallow = first or last
        start = add_time(timings, 'upright', start)
        narrow = []
        assessed = [(opening, space)]
        for narrow_open in reversed(widths):
            narrow_space = assess(narrow_open)
            if too_shallow(narrow_space, narrow_open):
                continue
            assessed.append((narrow_open, narrow_space))
            free_n, _, _, _ = scan(narrow_open, narrow_space)
            if free_n:
                narrow.append(NarrowOpening(narrow_open, tuple(free_n), narrow_space))
        start = add_time(timings, 'narrow', start)
        where, shown = '', None
        if first is None and blocked >= params.obstacle_points:
            # where the blocking points are: above the object = wall or a taller neighbor
            shown, h = blocking_points(fp, fh, center, close_axis, normal, opening, cand_tip,
                                       settings[opening], lean_cam, tilt, sweep_grip)
            where = (f' ({np.percentile(h, 10) * 1000:.0f}-{np.percentile(h, 90) * 1000:.0f}mm'
                     f' high)')
        reason = ('too wide' if grip + 2 * params.min_clearance > params.max_open
                  else f'blocked {blocked}{where}' if blocked >= params.obstacle_points
                  else f'body blocked {body}' if body >= params.obstacle_points
                  else (f'neighbor {neighbor * 1000:.0f}mm: grip'
                        f' {1000 * grip_depth(target.top_height, cand_tip, tilt, settings[opening]):.1f}'
                        f' < {params.min_grip_depth * 1000:.0f}mm') if shallow
                  else '')
        z_axis = math.cos(tilt) * UP + math.sin(tilt) * lean
        candidates.append(Candidate(name, close_axis, grip, opening, max(blocked, body),
                                    reason,
                                    y, turn, tilt, z_axis, lean_cam, lean, cand_tip,
                                    tuple(free), narrow=tuple(narrow) if reason != 'too wide'
                                    else (), block_points=shown, forced=dip is not None,
                                    intrusion=dip or 0.0, space=space,
                                    backup=vertical or opening != primary, check_closing=check_closing,
                                    vertical_retry=vertical))
        if (check_closing and params.rh_p12_sweep and params.min_grip_depth > 0
                and not free and not narrow and reason != 'too wide'):
            pending.append((len(candidates) - 1, assessed, scan))
        start = add_time(timings, 'upright', start)

    # One bounded retry per axis for a clearly oriented lying cell whose sweep hit a detected
    # cell: upright, real SG2 finger shape over measured neighbor widths.
    # Keep the original depth attribution boxes and contact center for every check.
    recheck = (target.pose_label == 'lying'
               and not square and length >= params.square_ratio * width
               and params.rh_p12_sweep and 0 < params.lying_thin < params.known_short
               and params.finger_length > 0 and params.taper_height > 0
               and params.finger_max >= params.finger_thick >= params.finger_tip
               and params.max_open <= _FULL_GAP)
    vertical_boxes = None

    def recheck_blocked(name, close_axis, grip):
        nonlocal vertical_boxes
        if not recheck or candidates[-1].reason != LYING_BLOCKED:
            return
        if vertical_boxes is None:
            vertical_boxes = cell_footprints(neighbors, k, d, normal, plane_d, params,
                                             fit_width=True)
        candidates.pop()
        plan_axis(name, close_axis, grip, vertical_boxes)

    plan_axis('A', np.cross(normal, axis), grips[0])
    recheck_blocked('A', np.cross(normal, axis), lying_width(target, length, width, params))
    plan_axis('B', axis, grips[1])
    recheck_blocked('B', axis, grips[1])
    usable = [c for c in candidates if not c.reason]
    if not usable and any(c.narrow for c in candidates):
        # Promote the widest free opening before considering a shallow grip or roll.
        candidates = [narrowed(c, target.top_height, params) if c.narrow else c
                      for c in candidates]
        usable = [c for c in candidates if not c.reason]
    if not usable and pending:
        # Retry only widths that already passed neighbor and occlusion checks.
        for index, assessed, scan in pending:
            c = candidates[index]
            for width, band in assessed:
                add_count(checks, 'shallow_retry:n')
                raised, hit, _, _ = scan(width, band, raised=True)
                if raised:
                    angle, height, count, body_count, _ = hit
                    candidates[index] = replace(
                        c, opening=width, tilt=angle, tip_height=height,
                        z_axis=math.cos(angle) * UP + math.sin(angle) * c.lean_base,
                        free_tilts=tuple(raised), blocked=max(count, body_count), reason='',
                        block_points=None, space=band, backup=True, shallow=True)
                    usable.append(candidates[index])
                    break
        start = add_time(timings, 'upright', start)
    if not usable and params.max_roll_deg > 0:
        candidates = [roll_candidate(c, points, center, normal, target.top_height, params,
                                     finger_points, checks)
                      for c in candidates]
        usable = [c for c in candidates if not c.reason]
    start = add_time(timings, 'roll', start)
    backups = []  # (candidate, tilt, roll) tried after every upright option
    if usable and not usable[0].roll and params.roll_backup and params.max_roll_deg > 0:
        for c in sorted(candidates, key=preference):
            if c.vertical_retry or c.shallow or c.reason in ('too wide', LYING_BLOCKED, LYING_SHALLOW):
                continue
            rolls, tilts, blocked = roll_grid(c, points, center, normal, target.top_height,
                                              params, finger_points, checks)
            away = away_roll_sign(center, c.close_axis, normal, basket, params)

            def free(t, r, blocked=blocked):
                add_count(checks, 'backup_rolls:n')
                count = blocked(t, r)
                return count is not None and count < params.obstacle_points
            lap = time.perf_counter()
            found = backup_rolls(rolls, tilts, away, params.roll_backup_max, free)
            add_time(checks, 'backup_rolls', lap)
            backups += [(c, t, r) for t, r in found]
    start = add_time(timings, 'backup', start)


    def to_base(p):
        return rotation @ p + translation

    table_z = float(to_base(center - normal * target.top_height)[2])
    if not usable:
        # Only attribute blocked clouds after retries fail. Keep diagnostics off
        # the successful path and preserve the original counts for thresholds.
        if check_closing:
            for i, c in enumerate(candidates):
                if c.block_points is not None:
                    note = block_summary(c.block_points, basket, depth_boxes, normal, plane_d,
                                         params, color_bgr, depth.shape, k, d)
                    candidates[i] = replace(c, reason=f'{c.reason} [{note}]')
        reason = ', '.join(f'{c.name} {c.reason}' for c in candidates)
        return Grasp(target, normal, center, axis, length, width, tip_height, table_z,
                     candidates, None, reason)
    bias = np.array([params.camera_x_bias, params.camera_y_bias, params.camera_z_bias])

    def option(c, tilt, roll=0.0, backup=False):
        # roll is about close_axis (camera); the base y may point the other way
        base_roll = roll if c.y_axis @ (rotation @ c.close_axis) > 0 else -roll
        x_axis, y_axis, z_axis = rolled_frame(UP, c.lean_base, c.y_axis, tilt, base_roll)
        # the same tip height the checks used (raised over a neighbor at this opening)
        cfg = opening_settings[c.name][c.opening]
        height = (roll_tip_height(target.top_height, tilt, roll, c.opening, cfg) if roll
                  else forced_tip_height(target.top_height, tilt, cfg)
                  if c.forced or c.shallow else tip_height_for(target.top_height, tilt, cfg, c.neighbor))
        tip = to_base(center - normal * (target.top_height - height)) - bias
        # end effector up the finger axis; hover backs off along the same axis
        position = tip + z_axis * params.tip_below_end_effector - UP * params.arm_z_bias
        return GraspOption(c.name, tilt, c.opening, c.wrist_turn, tip, position,
                           np.column_stack((x_axis, y_axis, z_axis)),
                           position + z_axis * params.hover_height, base_roll,
                           backup or c.backup or bool(roll),
                           replace(c, tilt=tilt, roll=roll, tip_height=height))
    # Emit in risk order across openings. ffw_pick keeps backup order and reorders
    # only the normal FREE group by TCP turn. Keep the six-field ROS layout.
    variants = [c for c in usable if c.free_tilts]
    for c in candidates:
        for i in range(len(c.narrow)):
            variants.append(narrowed(replace(c, narrow=c.narrow[i:]), target.top_height, params))
    variants.sort(key=preference)
    options = [option(c, t, backup=c.neighbor_state != FREE or c.space.wall_gap < 0)
               for c in variants for t in c.free_tilts]
    rolled = sorted((c for c in usable if c.free_rolls), key=preference)
    options += [option(c, t, r) for c in rolled for t, r in c.free_rolls]
    options += [option(c, t, r) for c, t, r in backups]
    chosen = variants[0] if variants else rolled[0]
    # Match the overlay and the single-pose fallback to the actual first option.
    candidates = [chosen if c.name == chosen.name else c for c in candidates]
    add_time(timings, 'options', start)
    best = options[0]
    return Grasp(target, normal, center, axis, length, width, chosen.tip_height, table_z,
                 candidates, chosen, '', best.tip, best.position, best.rotation, best.hover,
                 chosen.wrist_turn, options)


def preference(c):
    """Least forced intrusion, then wall fit and both bands before opening and turn."""
    return (c.intrusion, c.space.wall_gap < 0, c.space.priority, c.backup, abs(c.wrist_turn))


def narrowed(c, top_height, params):
    """c at its widest free narrow opening (backup), the rest kept in narrow."""
    choice = c.narrow[0]
    width, free, neighbor = choice.width, choice.tilts, choice.space.height
    tilt = free[0]
    params = opening_params(params, width, c.grip if c.check_closing else None)
    return replace(c, opening=width, reason='', tilt=tilt, free_tilts=free, narrow=c.narrow[1:],
                   backup=True, z_axis=math.cos(tilt) * UP + math.sin(tilt) * c.lean_base,
                   tip_height=tip_height_for(top_height, tilt, params, neighbor),
                   block_points=None, space=choice.space, forced=False, intrusion=0.0)


def roll_grid(c, points, center, normal, top_height, params, finger_points=None, timings=None):
    """(rolls, tilts, blocked) for rolling c: rolls by roll_step_deg up to max_roll_deg, its
    tilts largest first, blocked(tilt, signed roll) = most scene points in a finger or the
    body, None when the fingertips do not fit the side face."""
    start = time.perf_counter()
    params = opening_params(params, c.opening, c.grip if c.check_closing else None)
    offsets = points - center
    near = points[np.einsum('ij,ij->i', offsets, offsets) < params.near_radius ** 2]
    if finger_points is None:
        finger_points = points
    near_f = (near if finger_points is points else
              finger_points[np.linalg.norm(finger_points - center, axis=1) < params.near_radius])
    step, top = math.radians(params.roll_step_deg), math.radians(params.max_roll_deg)
    rolls = [step * i for i in range(1, int(round(top / step)) + 1)]
    lean_to = np.array([params.lean_x, params.lean_y, 0.0])
    lean_to /= max(np.linalg.norm(lean_to), 1e-9)
    tilt_top = math.radians(params.max_tilt_deg) * abs(c.lean_base @ lean_to)
    tilt_step = math.radians(params.tilt_step_deg)
    tilts = sorted({max(tilt_top - i * tilt_step, 0.0)
                    for i in range(int(tilt_top / tilt_step) + 1)} | {0.0}, reverse=True)
    add_time(timings, 'roll_grid', start)  # setup only; checks run later through blocked
    add_count(timings, 'roll_grid:n')

    def blocked(tilt, signed):
        height = roll_tip_height(top_height, tilt, signed, c.opening, params)
        if height is None:
            return None
        if c.check_closing and params.rh_p12_sweep:
            # Check the higher closed fingertip, including its reduced axial drop.
            depth = top_height - height + math.cos(tilt) * (
                params.close_drop * math.cos(signed) - c.grip / 2 * abs(math.sin(signed)))
            if depth < params.min_grip_depth - 1e-9:
                return None
        if c.neighbor > 0:  # the lower fingertip closes over the neighbor as an upright one
            rise = c.opening / 2 * math.sin(abs(signed)) * math.cos(tilt)
            if height - rise < tip_height_for(0.0, tilt, params, c.neighbor) - 1e-9:
                return None
        x, y, z = rolled_frame(normal, c.lean, c.close_axis, tilt, signed)
        tip = center - normal * (top_height - height)
        count = rolled_blocks(near_f, tip, x, y, z, c.opening, params, timings,
                              grip=c.grip if c.check_closing else None)
        if count >= params.obstacle_points:
            return count
        return max(count, body_blocks(near, tip, x, y, z, params, timings))
    return rolls, tilts, blocked


def roll_candidate(c, points, center, normal, top_height, params, finger_points=None,
                   timings=None):
    """Candidate retried rolled (both ways, roll_step_deg up to max_roll_deg) at each of its
    tilts: a finger whose thick upper part meets a wall leans away from it."""
    if c.vertical_retry or c.reason in ('too wide', LYING_BLOCKED, LYING_SHALLOW):
        return c
    rolls, tilts, blocked = roll_grid(c, points, center, normal, top_height, params,
                                      finger_points, timings)
    free, least = [], None
    for roll in rolls:
        for tilt in tilts:
            for signed in (roll, -roll):
                count = blocked(tilt, signed)
                if count is None:
                    continue
                if least is None or count < least:
                    least = count
                if count < params.obstacle_points:
                    free.append((tilt, signed))
    if not free:
        return c
    tilt, roll = free[0]
    params = opening_params(params, c.opening, c.grip if c.check_closing else None)
    return replace(c, reason='', blocked=least, tilt=tilt, roll=roll,
                   tip_height=roll_tip_height(top_height, tilt, roll, c.opening, params),
                   free_rolls=tuple(free))


def away_roll_sign(center, close_axis, normal, basket, params):
    """Roll sign whose top leans away from the nearer basket wall along close_axis
    (+ leans toward -close); 0 without a basket."""
    if basket is None or not params.basket_length:
        return 0
    across = np.cross(normal, basket.axis)
    rel = center - basket.center
    p = np.array([rel @ basket.axis, rel @ across])
    u = np.array([close_axis @ basket.axis, close_axis @ across])
    half = np.array([params.basket_length, params.basket_width]) / 2

    def reach(s):  # distance from the object to the wall along s * close_axis
        return min((half[i] - s * u[i] * p[i] / abs(u[i])) / abs(u[i])
                   for i in range(2) if abs(u[i]) > 1e-9)
    return 1 if reach(1) < reach(-1) else -1


def backup_rolls(rolls, tilts, away, count, free):
    """Rolled backups (tilt, signed roll): per side the count // 2 largest rolls that are
    free (free(tilt, roll)) at some tilt, each at its largest free tilt; small rolls first,
    the away side (sign) first. Stops checking once a side has enough."""
    out = []
    for side in ((away, -away) if away else (1, -1)):
        found = []
        for roll in sorted(rolls, reverse=True):
            if len(found) >= count // 2:
                break
            tilt = next((t for t in tilts if free(t, side * roll)), None)
            if tilt is not None:
                found.append((tilt, side * roll))
        out += found[::-1]
    return out


def largest_cluster(xy, cell, gap=0.0):
    """Mask of the points in the largest group of occupied plane cells; gaps up to gap join."""
    ij = np.floor((xy - xy.min(axis=0)) / cell).astype(np.int64)
    grid = np.zeros((ij[:, 1].max() + 1, ij[:, 0].max() + 1), np.uint8)
    grid[ij[:, 1], ij[:, 0]] = 1
    reach = int(math.ceil(gap / cell / 2))
    if reach > 0:
        grid = cv2.dilate(grid, np.ones((2 * reach + 1,) * 2, np.uint8))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(grid, connectivity=8)
    best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return labels[ij[:, 1], ij[:, 0]] == best


def fit_basket(color_bgr, depth, k, d, rays, plane, params, debug=None):
    """Basket from its rim: blue points near the top level, projected on the plane, fitted
    with a rectangle of the known size. Returns (Basket or None, reason).

    A side cut off by the image border is placed from the opposite, visible side.
    debug: dict that gets the blue/rim points, top level and rect angle (None = off).
    """
    if not params.basket_length:
        return None, 'basket off'
    _, blue = basket_masks(color_bgr, params)
    normal, plane_d = plane
    with np.errstate(invalid='ignore'):
        valid = np.isfinite(depth) & (depth >= params.min_depth) & (depth <= params.max_depth)
    # mixed depth at the rim edges spreads the outline outward
    valid &= blue & ~veil_pixels(depth, params.veil_step, params.veil_jump)
    if valid.sum() < params.basket_min_points:
        return None, 'basket not seen'
    points = depth_points(depth, rays, valid)
    heights = points @ normal + plane_d
    top = float(np.percentile(heights, params.basket_rim_percentile))
    a, b = plane_axes(normal)
    blue_xy = np.column_stack((points @ a, points @ b))
    if debug is not None:
        debug.update(blue_xy=blue_xy, blue_heights=heights,
                     top=top, blue_points=int(valid.sum()),
                     blue_uv=np.column_stack(np.nonzero(valid)[::-1]))
    if abs(top - params.basket_height) > params.basket_height_tol:
        return None, (f'basket rim at {top * 1000:.0f}mm,'
                      f' expected {params.basket_height * 1000:.0f}mm')
    rim = np.abs(heights - top) < params.basket_rim_band
    if params.basket_cluster_cell > 0:  # the basket body is one group, strays lie apart
        main = largest_cluster(blue_xy, params.basket_cluster_cell, params.basket_cluster_gap)
        if debug is not None:
            debug.update(rim_dropped=int((rim & ~main).sum()))
        rim &= main
    if debug is not None:
        debug.update(rim=rim, rim_points=int(rim.sum()))
    if rim.sum() < params.basket_min_points:
        return None, f'basket rim {int(rim.sum())} points'
    vv, uu = np.nonzero(valid)
    vv, uu = vv[rim], uu[rim]
    h, w = depth.shape
    m = params.basket_edge_px
    edge = (uu < m) | (uu >= w - m) | (vv < m) | (vv >= h - m)
    xy = blue_xy[rim]
    _, box, angle = cv2.minAreaRect((xy * 1000).astype(np.float32))
    box = sorted(box, reverse=True)
    if debug is not None:
        debug.update(rect_deg=float(angle), rim_edge=edge, rect_mm=box)
    if (box[0] > (params.basket_length + params.basket_box_margin) * 1000
            or box[1] > (params.basket_width + params.basket_box_margin) * 1000):
        return None, (f'basket rim box {box[0]:.0f}x{box[1]:.0f}mm, expected'
                      f' {params.basket_length * 1000:.0f}x{params.basket_width * 1000:.0f}mm')
    t = math.radians(angle)
    axes = [np.array([math.cos(t), math.sin(t)]), np.array([-math.sin(t), math.cos(t)])]
    spans, trim = [], params.basket_extent_percentile
    for e in axes:
        s = xy @ e
        spans.append((s, float(np.percentile(s, trim)), float(np.percentile(s, 100 - trim))))
    ext = [hi - lo for _, lo, hi in spans]
    size = (params.basket_length, params.basket_width)

    def over(i):
        return max(0.0, ext[i] - size[0]) + max(0.0, ext[1 - i] - size[1])
    # long side: the pairing where the extents exceed the known sizes least
    if over(1) < over(0) or (over(1) == over(0) and ext[1] > ext[0]):
        axes, spans, ext = axes[::-1], spans[::-1], ext[::-1]
    center, cut = [], []
    for (s, lo, hi), full, name in zip(spans, size, ('long', 'short')):
        # a cut side shortens the extent; a corner touching the border alone does not
        short = hi - lo < full - params.basket_cut_margin
        window = params.basket_cut_window
        low_cut = short and bool(edge[s < lo + window].any())
        high_cut = short and bool(edge[s > hi - window].any())
        if low_cut and not high_cut:
            center.append(hi - full / 2)
        elif high_cut and not low_cut:
            center.append(lo + full / 2)
        else:
            center.append((lo + hi) / 2)
        if low_cut or high_cut:
            cut.append(name)
    c2 = center[0] * axes[0] + center[1] * axes[1]
    return Basket(c2[0] * a + c2[1] * b - plane_d * normal,
                  axes[0][0] * a + axes[0][1] * b, ext[0], ext[1], ','.join(cut)), ''

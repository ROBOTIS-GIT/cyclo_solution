"""Rule-based eccentric diagonal push planner for separating clustered cells.

ROS-independent pure geometry module shared by ffw_grasp (planning + overlay)
and ffw_pick (MoveIt execution).  Uses only open-side entries (never the narrow
wall-to-cell gap) and dynamically adapts entry face and push direction to the
observed cluster location (left-top, left-bottom, left-middle, center, etc.).
"""
from dataclasses import dataclass
import math

import numpy as np

from ffw_grasp.grasp_planner import (
    LYING_BLOCKED,
    GraspParams,
    basket_half_spans,
    top_faces,
)

# Validated in MuJoCo (cyclo_rl/heuristic_separate.py v2: 242/256 <=2 attempts,
# 0 basket contacts, 0 cell outs, 0 descent collisions across 296 pushes).
OFFSETS = (-0.011, 0.011)
ANGLES_DEG = (-35, 35)
LENGTHS = (0.044, 0.034)
TIP_HEIGHTS_ABOVE_FLOOR = (0.018, 0.021)
FACE_STANDOFF = 0.024  # m from cell face to closed-finger center at descent
MAX_CONTACT_GAP = 0.012  # m: stroke must pass within this distance of target OBB
DEFAULT_MIN_WALL_CLEARANCE = 0.015  # m conservative real-world wall margin
DEFAULT_MIN_DESCENT_GAP = 0.010  # m conservative margin from start_xy to any cell OBB
DEFAULT_HOVER_HEIGHT = 0.13  # m above inner floor: clear above basket rim when closing gripper


@dataclass(frozen=True)
class CellBox:
    """One cell projected onto the basket plane (basket 2D frame, meters)."""

    cell_id: int
    center: np.ndarray  # (2,) basket frame XY
    frame: np.ndarray  # (2, 2) columns = [long_axis, short_axis] unit vectors
    half_size: np.ndarray  # (2,) [half_length, half_width]
    top_height: float  # m above table plane
    pose_label: str = 'lying'
    stable: bool = True

    def to_dict(self):
        return {
            'cell_id': int(self.cell_id),
            'center': [float(self.center[0]), float(self.center[1])],
            'long_axis': [float(self.frame[0, 0]), float(self.frame[1, 0])],
            'half_size': [float(self.half_size[0]), float(self.half_size[1])],
            'top_height': float(self.top_height),
            'pose_label': str(self.pose_label),
            'stable': bool(self.stable),
        }

    @classmethod
    def from_dict(cls, data):
        long_axis = np.asarray(data['long_axis'], dtype=float)
        norm = float(np.linalg.norm(long_axis))
        long_axis = long_axis / norm if norm > 1e-9 else np.array([1.0, 0.0])
        short_axis = np.array([-long_axis[1], long_axis[0]])
        return cls(
            cell_id=int(data['cell_id']),
            center=np.asarray(data['center'], dtype=float),
            frame=np.column_stack((long_axis, short_axis)),
            half_size=np.asarray(data['half_size'], dtype=float),
            top_height=float(data['top_height']),
            pose_label=str(data.get('pose_label', 'lying')),
            stable=bool(data.get('stable', True)),
        )


@dataclass(frozen=True)
class PushCandidate:
    """One open-side eccentric diagonal push candidate in the basket 2D frame."""

    cell_id: int
    is_broad: bool
    normal: np.ndarray  # (2,) inward face normal in basket XY
    offset: float  # m tangential offset
    angle_deg: int  # deg relative to normal
    length: float  # m stroke length
    tip_above_floor: float  # m fingertip above basket inner floor
    start_xy: np.ndarray  # (2,) basket XY
    end_xy: np.ndarray  # (2,) basket XY
    wall_clearance: float  # m min clearance to tapered basket walls
    neighbor_clearance: float  # m min distance from start_xy to other cells
    score: float

    def to_dict(self):
        return {
            'cell_id': int(self.cell_id),
            'is_broad': bool(self.is_broad),
            'normal': [float(self.normal[0]), float(self.normal[1])],
            'offset': float(self.offset),
            'angle_deg': int(self.angle_deg),
            'length': float(self.length),
            'tip_above_floor': float(self.tip_above_floor),
            'start_xy': [float(self.start_xy[0]), float(self.start_xy[1])],
            'end_xy': [float(self.end_xy[0]), float(self.end_xy[1])],
            'wall_clearance': float(self.wall_clearance),
            'neighbor_clearance': float(self.neighbor_clearance),
            'score': float(self.score),
        }

    @classmethod
    def from_dict(cls, data):
        return cls(
            cell_id=int(data['cell_id']),
            is_broad=bool(data['is_broad']),
            normal=np.asarray(data['normal'], dtype=float),
            offset=float(data['offset']),
            angle_deg=int(data['angle_deg']),
            length=float(data['length']),
            tip_above_floor=float(data['tip_above_floor']),
            start_xy=np.asarray(data['start_xy'], dtype=float),
            end_xy=np.asarray(data['end_xy'], dtype=float),
            wall_clearance=float(data['wall_clearance']),
            neighbor_clearance=float(data['neighbor_clearance']),
            score=float(data['score']),
        )


@dataclass(frozen=True)
class SeparationPlan:
    """Ranked separation push candidates plus base-frame basket geometry."""

    candidates: list
    basket_origin_base: np.ndarray  # (3,) outer bottom center in base_link
    basket_rotation_base: np.ndarray  # (3, 3) cols = [long_axis, across_axis, up]
    floor_height: float  # m inner floor above basket_origin_base[2]
    hover_height: float  # m above inner floor for hover/retreat
    cells: list
    stamp_ns: int = 0
    reason: str = ''

    @property
    def ok(self):
        return bool(self.candidates)

    def to_base_point(self, xy, z_above_floor):
        local = np.array([float(xy[0]), float(xy[1]), self.floor_height + float(z_above_floor)])
        return self.basket_origin_base + self.basket_rotation_base @ local

    def candidate_base_points(self, candidate):
        """Return (hover_xyz, start_xyz, end_xyz) in base_link for the fingertip."""
        hover = self.to_base_point(candidate.start_xy, self.hover_height)
        start = self.to_base_point(candidate.start_xy, candidate.tip_above_floor)
        end = self.to_base_point(candidate.end_xy, candidate.tip_above_floor)
        return hover, start, end

    def to_dict(self):
        return {
            'stamp_ns': int(self.stamp_ns),
            'reason': str(self.reason),
            'floor_height': float(self.floor_height),
            'hover_height': float(self.hover_height),
            'basket_origin_base': [float(v) for v in self.basket_origin_base],
            'basket_rotation_base': [[float(v) for v in row] for row in self.basket_rotation_base],
            'cells': [c.to_dict() for c in self.cells],
            'candidates': [c.to_dict() for c in self.candidates],
        }

    @classmethod
    def from_dict(cls, data):
        return cls(
            candidates=[PushCandidate.from_dict(c) for c in data.get('candidates', ())],
            basket_origin_base=np.asarray(data['basket_origin_base'], dtype=float),
            basket_rotation_base=np.asarray(data['basket_rotation_base'], dtype=float),
            floor_height=float(data['floor_height']),
            hover_height=float(data['hover_height']),
            cells=[CellBox.from_dict(c) for c in data.get('cells', ())],
            stamp_ns=int(data.get('stamp_ns', 0)),
            reason=str(data.get('reason', '')),
        )


def obb_point_gap(pt, pos, frame, half_size):
    """Euclidean distance from 2D point `pt` to oriented box (negative if inside)."""
    local = np.abs(frame.T @ (pt - pos)) - half_size
    outside = np.maximum(local, 0.0)
    if np.any(local > 0.0):
        return float(np.hypot(outside[0], outside[1]))
    return float(np.max(local))


def closed_finger_radius(height_above_tip, params):
    """Conservative radial footprint (m) of the closed SG2 fingertips at height_above_tip."""
    taper = max(params.taper_height, 1e-6)
    frac = min(max(height_above_tip / taper, 0.0), 1.0)
    # Two closed fingers touch at inner faces; thickness grows upward from finger_tip to finger_max.
    single_thick = params.finger_tip + (params.finger_thick - params.finger_tip) * frac
    if height_above_tip > taper:
        single_thick = min(params.finger_max, single_thick + 0.005)
    # Closed outer span across both fingers is roughly 2*single_thick + 2.4 mm tip seam.
    across_half = single_thick + 0.0012
    width_half = 0.5 * (params.finger_width + (params.finger_width_root - params.finger_width)
                        * min(max(height_above_tip / 0.050, 0.0), 1.0))
    return max(across_half, width_half)


def stroke_wall_clearance(start_xy, end_xy, tip_above_floor, params):
    """Minimum clearance (m) from the closed fingertips to the tapered basket walls.

    Evaluated at heights from tip_above_floor up to basket_wall_height so both
    descent and horizontal push stay strictly inside the sloped walls.
    """
    wall_top = params.basket_wall_height or params.basket_height
    z_tip = params.floor_height + tip_above_floor
    if z_tip > wall_top:
        return math.inf
    # Sample every 5 mm from tip up to the rim top.
    samples = np.linspace(z_tip, wall_top, max(2, int(math.ceil((wall_top - z_tip) / 0.005)) + 1))
    min_clear = math.inf
    max_x = max(abs(float(start_xy[0])), abs(float(end_xy[0])))
    max_y = max(abs(float(start_xy[1])), abs(float(end_xy[1])))
    for z in samples:
        half_l, half_w = basket_half_spans(float(z), params)
        radius = closed_finger_radius(float(z - z_tip), params)
        clear = min(half_l - radius - max_x, half_w - radius - max_y)
        if clear < min_clear:
            min_clear = float(clear)
    return min_clear


def score_candidate(cell, is_broad, normal, offset, angle_deg, length, tip_above_floor,
                    start_xy, end_xy, wall_clearance, neighbor_clearance, cluster_center,
                    rim_half):
    """Refined Option A geometric score (MuJoCo v5_safe_inward: 246/256 = 96.1%).

    Keeps full center symmetry/performance and generous wall safety, while strongly preferring
    wall-to-center pushes and penalizing wall-directed pushes near edges/corners.
    """
    direction = (end_xy - start_xy) / max(length, 1e-9)
    eccentric_pair = (offset * angle_deg < 0)

    descent_safe = min(neighbor_clearance / 0.025, 1.0)
    wall_margin = min(wall_clearance / 0.050, 1.0)
    tight_wall_penalty = -3.0 if wall_clearance < 0.015 else 0.0

    norm_center = cluster_center / rim_half
    c_norm = float(np.linalg.norm(norm_center))
    corner_weight = min(c_norm, 1.0)
    edge_weight = max(0.0, min((c_norm - 0.12) / 0.45, 1.0))
    toward_center = float(np.dot(direction, -norm_center / c_norm)) if c_norm > 0.05 else 0.0

    peel_cell = float(np.dot(-norm_center, (cell.center - cluster_center) / 0.04))
    wall_push_penalty = -2.2 * edge_weight * max(0.0, -toward_center)
    end_wall_margin = min(
        (rim_half[0] - abs(float(end_xy[0]))) / rim_half[0],
        (rim_half[1] - abs(float(end_xy[1]))) / rim_half[1],
    )

    len_score = 1.0 if length >= 0.043 else (0.5 if length >= 0.033 else 0.0)
    tip_score = 1.0 if tip_above_floor <= 0.019 else 0.7

    rel = start_xy - cluster_center
    lever = abs(float(rel[0] * direction[1] - rel[1] * direction[0])) / 0.04

    return (
        5.0 * float(eccentric_pair)
        + 2.0 * len_score
        + 1.0 * tip_score
        + 1.8 * float(is_broad) * (1.0 - 0.4 * corner_weight)
        + 2.5 * descent_safe
        + 2.0 * wall_margin
        + tight_wall_penalty
        + 1.2 * peel_cell
        + 2.2 * edge_weight * toward_center
        + wall_push_penalty
        + 0.8 * end_wall_margin
        + 0.4 * lever
    )


def plan_separation(cells, basket_origin_base, basket_rotation_base, params=None, *,
                    min_wall_clearance=DEFAULT_MIN_WALL_CLEARANCE,
                    min_descent_gap=DEFAULT_MIN_DESCENT_GAP,
                    max_candidates=12, stamp_ns=0, hover_height=DEFAULT_HOVER_HEIGHT,
                    previous_push=None, previous_pushes=()):
    """Generate and rank safe open-side eccentric diagonal push candidates.

    Parameters
    ----------
    cells : sequence[CellBox]
        Detected cells in the basket 2D frame (at least 2 cells, or 1 if wall-jammed).
        Unstable tracks (stable=False) still act as descent obstacles.
    basket_origin_base : (3,) array
        Outer bottom center of the basket in base_link.
    basket_rotation_base : (3, 3) array
        Columns = [basket long axis, basket across axis, up] in base_link.
    previous_push : (start_xy, direction) tuple, optional
        Single previous push in basket 2D frame (merged with previous_pushes).
    previous_pushes : sequence[(start_xy, direction)], optional
        Recent pushes in basket 2D frame; near-duplicate strokes receive a score
        penalty so repeated attempts try different cells or approach faces.
    """
    params = params or GraspParams()
    cells = list(cells)
    origin = np.asarray(basket_origin_base, dtype=float)
    rot = np.asarray(basket_rotation_base, dtype=float)

    def empty(reason):
        return SeparationPlan([], origin, rot, params.floor_height, hover_height,
                              cells, stamp_ns=stamp_ns, reason=reason)

    if not cells:
        return empty('no detected cells')
    rim_top = np.asarray(params.basket_inner_top, dtype=float)
    if rim_top.shape != (2,) or np.any(rim_top <= 0):
        return empty('basket inner dimensions missing')
    rim_half = rim_top / 2.0

    history = list(previous_pushes)
    if previous_push is not None:
        history.append(previous_push)

    cluster_center = np.mean([c.center for c in cells], axis=0)
    target_cells = [c for c in cells if c.stable] or cells
    finger_r_tip = closed_finger_radius(0.0, params)

    all_candidates = []
    for cell in target_cells:
        p = cell.center
        frame = cell.frame
        half = cell.half_size
        others = [c for c in cells if c.cell_id != cell.cell_id]

        for axis_idx in (0, 1):
            is_broad = (axis_idx == 1)  # normal along short axis hits the broad (long) side
            for sign in (-1.0, 1.0):
                normal = sign * frame[:, axis_idx]
                tangent = np.array([-normal[1], normal[0]])
                base_start = p - normal * (half[axis_idx] + FACE_STANDOFF)

                for offset in OFFSETS:
                    start_xy = base_start + tangent * offset

                    # Descent clearance against ALL cells (including target & unstable tracks).
                    min_any_gap = min(
                        obb_point_gap(start_xy, c.center, c.frame, c.half_size)
                        for c in cells
                    )
                    if min_any_gap < finger_r_tip + min_descent_gap:
                        continue

                    neighbor_gap = (
                        min(obb_point_gap(start_xy, c.center, c.frame, c.half_size) for c in others)
                        if others else 0.10
                    )

                    # Only opposite-sign eccentric diagonal pairs: (-11, +35) and (+11, -35).
                    angle_deg = 35 if offset < 0 else -35
                    rad = math.radians(angle_deg)
                    direction = math.cos(rad) * normal + math.sin(rad) * tangent

                    for length in LENGTHS:
                        end_xy = start_xy + direction * length

                        # Verify the stroke actually passes close enough to contact target OBB.
                        along = float(np.clip(np.dot(p - start_xy, direction), 0.0, length))
                        closest_pt = start_xy + along * direction
                        local_gap = np.abs(frame.T @ (closest_pt - p)) - half
                        if float(np.max(local_gap)) > MAX_CONTACT_GAP:
                            continue

                        for tip_h in TIP_HEIGHTS_ABOVE_FLOOR:
                            # Ensure tip is below cell top so it hits the side face.
                            cell_height_above_floor = cell.top_height - params.floor_height
                            if cell_height_above_floor > 0 and tip_h >= cell_height_above_floor - 0.004:
                                continue

                            wall_clear = stroke_wall_clearance(start_xy, end_xy, tip_h, params)
                            if wall_clear < min_wall_clearance:
                                continue

                            sc = score_candidate(
                                cell, is_broad, normal, offset, angle_deg, length, tip_h,
                                start_xy, end_xy, wall_clear, neighbor_gap,
                                cluster_center, rim_half,
                            )
                            for prev_start, prev_dir in history:
                                if (float(np.linalg.norm(start_xy - prev_start)) < 0.020
                                        and float(np.dot(direction, prev_dir)) > 0.85):
                                    sc -= 3.0
                                    break
                            all_candidates.append(PushCandidate(
                                cell_id=cell.cell_id,
                                is_broad=is_broad,
                                normal=normal,
                                offset=offset,
                                angle_deg=angle_deg,
                                length=length,
                                tip_above_floor=tip_h,
                                start_xy=start_xy,
                                end_xy=end_xy,
                                wall_clearance=wall_clear,
                                neighbor_clearance=neighbor_gap,
                                score=sc,
                            ))

    if not all_candidates:
        return empty('no collision-free open-side push candidate inside basket')

    all_candidates.sort(key=lambda c: (c.score, c.wall_clearance), reverse=True)

    # Keep the best candidate overall, plus diverse (cell_id, face) backups in case IK fails.
    picked = []
    seen_faces = set()
    for cand in all_candidates:
        key = (cand.cell_id, round(float(cand.normal[0]), 1), round(float(cand.normal[1]), 1))
        if key in seen_faces:
            continue
        seen_faces.add(key)
        picked.append(cand)
        if len(picked) >= max_candidates:
            break

    return SeparationPlan(
        candidates=picked,
        basket_origin_base=origin,
        basket_rotation_base=rot,
        floor_height=params.floor_height,
        hover_height=hover_height,
        cells=cells,
        stamp_ns=stamp_ns,
    )


def cells_from_observations(stable_targets, depth_only_targets, basket, plane, k, d,
                            params=None):
    """Convert camera-frame merged targets + basket into basket-2D CellBox entries."""
    params = params or GraspParams()
    normal, plane_d = plane
    basket_x = basket.axis / max(float(np.linalg.norm(basket.axis)), 1e-9)
    basket_y = np.cross(normal, basket_x)
    basket_y /= max(float(np.linalg.norm(basket_y)), 1e-9)

    def convert(items, is_stable):
        if not items:
            return []
        faces = top_faces([t for _, t in items], k, d, normal, plane_d)
        out = []
        for (rank, target), (origin_cam, axis_cam, length_m, width_m) in zip(items, faces):
            rel = origin_cam - basket.center
            xy = np.array([float(np.dot(rel, basket_x)), float(np.dot(rel, basket_y))])
            ax = np.array([float(np.dot(axis_cam, basket_x)), float(np.dot(axis_cam, basket_y))])
            ax_norm = float(np.linalg.norm(ax))
            ax = ax / ax_norm if ax_norm > 1e-9 else np.array([1.0, 0.0])
            frame = np.column_stack((ax, np.array([-ax[1], ax[0]])))
            if target.pose_label == 'standing':
                side = max(length_m, width_m, params.known_short)
                half = np.array([side / 2.0, side / 2.0])
            else:
                half = np.array([max(length_m, params.known_long) / 2.0,
                                 max(width_m, params.known_short) / 2.0])
            out.append(CellBox(
                cell_id=int(rank),
                center=xy,
                frame=frame,
                half_size=half,
                top_height=float(target.top_height),
                pose_label=str(target.pose_label),
                stable=is_stable,
            ))
        return out

    stable_list = sorted(stable_targets.items(), key=lambda kv: kv[0])
    return convert(stable_list, True) + convert(list(depth_only_targets), False)


def basket_base_frame(basket, normal_cam, rotation, translation, params=None):
    """Return (origin_base, rot_base) for the basket in base_link with camera bias removed."""
    params = params or GraspParams()
    bias = np.array([params.camera_x_bias, params.camera_y_bias, params.camera_z_bias])
    origin_base = rotation @ basket.center + translation - bias
    up = rotation @ normal_cam
    up /= max(float(np.linalg.norm(up)), 1e-9)
    axis = rotation @ basket.axis
    axis = axis - float(np.dot(axis, up)) * up
    axis /= max(float(np.linalg.norm(axis)), 1e-9)
    across = np.cross(up, axis)
    across /= max(float(np.linalg.norm(across)), 1e-9)
    return origin_base, np.column_stack((axis, across, up))


def is_cluster_blocked(failed_grasps, total_ranked, skipped_count):
    """True when pick planning failed due to cell-to-cell clustering interference.

    Distinguishes neighbor clustering from empty baskets, skipped-out cells, or
    wall-only / single-cell failures.
    """
    if total_ranked < 2 or skipped_count >= total_ranked or not failed_grasps:
        return False
    for grasp in failed_grasps:
        if grasp.chosen is not None:
            return False
        for cand in grasp.candidates:
            if cand.reason == LYING_BLOCKED:
                return True
            if cand.neighbor > 0.0:
                return True
            if cand.blocked > 0 and 'wall' not in cand.reason.lower():
                return True
    return False

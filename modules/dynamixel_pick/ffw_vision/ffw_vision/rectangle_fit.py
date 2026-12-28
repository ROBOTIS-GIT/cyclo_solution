"""Direction of a box top face: a rectangle of the known size fitted around the OBB center.

Every direction is tried (the box angle does not limit the search). A candidate is scored by color
edges along its four sides, by the depth points at the top height it covers and, for the best few,
by the silhouette of the whole box against the seg mask.
"""
from dataclasses import dataclass
import math

import cv2
from ffw_vision.seg_detector import plane_axes, project
import numpy as np

COARSE_DEG, FINE_DEG = 3.0, 0.5
PEAKS = 4  # coarse maxima refined and compared by silhouette
PEAK_GAP_DEG = 12.0  # directions closer than this belong to one maximum
SIDE_BAND = 0.005  # m; edges up to this far from a side count, less and less (1 px is 1-2.5 mm)
ALIGN_SQUARINGS = 4  # edge weight cos(angle to the side)^32: half at 12 deg
MIN_TOP_PX = 20  # fewer top points in the depth: no depth score
MIN_SIDE_WEIGHT = 0.25  # a side seen less than this share of the best seen one is left out


@dataclass(frozen=True)
class RectFit:
    """Best rectangle; the scores are 0..1, nan = no data for it."""

    axis: np.ndarray  # long side on the plane, camera frame
    deg: float  # long side in plane_axes coordinates, [0, 180)
    total: float
    edge: float
    depth: float
    mask: float
    confidence: float  # total minus the best total of another direction
    start_total: float  # total of the start (legacy) direction


def silhouette_iou(center, axis, n, dims, k, d, mask, ignore, shift):
    """Best IoU of the box's image silhouette with mask over a cross of center shifts.

    center: top face center (camera frame), axis: long side on the plane, dims: (long, short,
    height) of the box. ignore: pixels left out of the IoU (other objects' masks: they may hide
    this one).
    """
    left, upper, w, h = cv2.boundingRect(mask.astype(np.uint8))
    pad = 30
    x0, y0 = max(left - pad, 0), max(upper - pad, 0)
    x1, y1 = min(left + w + pad, mask.shape[1]), min(upper + h + pad, mask.shape[0])
    keep = ~ignore[y0:y1, x0:x1]
    own = mask[y0:y1, x0:x1] & keep
    own_px = np.count_nonzero(own)
    long_m, short_m, height = dims
    across = np.cross(n, axis)
    best = 0.0
    for da, db in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)):
        c = center + shift * (da * axis + db * across)
        top = [c + sa * long_m / 2 * axis + sb * short_m / 2 * across
               for sa, sb in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        px = project(top + [p - height * n for p in top], k, d).reshape(-1, 2) - (x0, y0)
        sil = np.zeros(own.shape, np.uint8)
        cv2.fillConvexPoly(sil, cv2.convexHull(np.round(px).astype(np.int32)), 1)
        sil = sil.astype(bool) & keep
        inter = np.count_nonzero(sil & own)
        union = np.count_nonzero(sil) + own_px - inter
        if union:
            best = max(best, inter / union)
    return float(best)


class _Patch:
    """Pixels around one top face in plane coordinates, with their edge and depth evidence."""

    def __init__(self, scene, center, top_level, dims, own, others, k, d, params):
        n, (self.a, self.b) = scene.n, plane_axes(scene.n)
        self.half = np.array(dims[:2], np.float32) / 2
        reach = float(np.hypot(*self.half)) + SIDE_BAND
        ring = [center + reach * (math.cos(t) * self.a + math.sin(t) * self.b)
                for t in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
        px = project(ring, k, d)
        height, width = scene.valid.shape
        x0, y0 = np.maximum(np.floor(px.min(axis=0)).astype(int) - 1, 0)
        x1, y1 = np.minimum(np.ceil(px.max(axis=0)).astype(int) + 2, (width, height))
        self.ok = x1 - x0 >= 3 and y1 - y0 >= 3
        if not self.ok:
            return
        box = np.s_[y0:y1, x0:x1]
        rays = np.dstack((scene.rays[box], np.ones((y1 - y0, x1 - x0))))
        grid = rays * ((top_level - scene.plane_d) / (rays @ n))[:, :, None] - center
        x, y = (grid @ self.a).astype(np.float32), (grid @ self.b).astype(np.float32)
        near = np.hypot(x, y) <= reach
        seen = near & ~others[box]
        # color edges, their direction mapped onto the plane
        g = scene.gray[box]
        gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
        mag = np.hypot(gx, gy)
        ex = -gy * np.gradient(x, axis=1) + gx * np.gradient(x, axis=0)
        ey = -gy * np.gradient(y, axis=1) + gx * np.gradient(y, axis=0)
        # only from the object's non-blue pixels +1 px: the basket rim right behind a cell at the
        # wall is a strong straight line that pulls the fit parallel to the wall
        body = ~scene.blue[box] if own is None or not own.any() else (own & ~scene.blue)[box]
        body = cv2.dilate(body.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        far = seen & body & (np.hypot(x, y) >= self.half[1] - SIDE_BAND)  # no side runs closer in
        self.ex, self.ey = x[far], y[far]
        turn = 2 * np.arctan2(ey, ex)[far]
        self.cos2, self.sin2 = np.cos(turn), np.sin(turn)
        # strong markings must not outweigh a plain rim: magnitudes saturate
        ref = np.percentile(mag[far], 75) if far.any() else 0.0
        self.edge_mag = np.minimum(mag[far] / max(ref, 1e-6), 1.0)
        # depth points at the top height
        usable = seen & scene.valid[box]
        top = usable & ~scene.blue[box] & (
            np.abs(scene.heights[box] - top_level) < params.top_tolerance)
        self.dx, self.dy, self.top = x[usable], y[usable], top[usable].astype(np.float32)
        self.depth_trust = (float(usable.sum()) / max(near.sum(), 1)
                            if self.top.sum() >= MIN_TOP_PX else 0.0)

    def edge(self, rad):
        """Mean over the visible sides of the aligned edge strength along each side."""
        cos, sin = np.cos(rad)[:, None], np.sin(rad)[:, None]
        along, across = cos * self.ex + sin * self.ey, cos * self.ey - sin * self.ex
        # cos of twice the angle to the long side: 1 = parallel, -1 = parallel to the short side
        cos2 = np.cos(2 * rad)[:, None] * self.cos2 + np.sin(2 * rad)[:, None] * self.sin2
        scores, weights = [], []
        for pos, other, half, reach, align in (
                (across, along, self.half[1], self.half[0], (1 + cos2) / 2),
                (along, across, self.half[0], self.half[1], (1 - cos2) / 2)):
            for _ in range(ALIGN_SQUARINGS):
                align = align * align
            strength = align * self.edge_mag
            on_side = np.abs(other) <= reach
            for end in (half, -half):
                w = np.maximum(1 - ((pos - end) / SIDE_BAND) ** 2, 0) * on_side
                total = w.sum(axis=1)
                weights.append(total / reach)
                scores.append(np.einsum('ij,ij->i', w, strength) / np.maximum(total, 1e-6))
        weights = np.array(weights)
        shown = weights >= MIN_SIDE_WEIGHT * weights.max(axis=0)
        return (np.array(scores) * shown).sum(axis=0) / np.maximum(shown.sum(axis=0), 1)

    def depth(self, rad):
        """IoU of the rectangle with the top points, over the pixels with usable depth."""
        cos, sin = np.cos(rad)[:, None], np.sin(rad)[:, None]
        inside = ((np.abs(cos * self.dx + sin * self.dy) <= self.half[0])
                  & (np.abs(cos * self.dy - sin * self.dx) <= self.half[1])).astype(np.float32)
        inter = inside @ self.top
        return inter / np.maximum(inside.sum(axis=1) + self.top.sum() - inter, 1)


def _apart(x, y, period):
    return abs((x - y + period / 2) % period - period / 2)


def fit_rectangle(scene, center, start_axis, top_level, dims, own, others, k, d, params):
    """RectFit around center on the plane raised by top_level; None without edges and depth.

    start_axis: the legacy direction, scored too. dims: (long, short, height) of the box in this
    pose. own: seg mask of the object or None, others: pixels of the other objects.
    """
    patch = _Patch(scene, center, top_level, dims, own, others, k, d, params)
    if not patch.ok or len(patch.ex) < params.edge_min_px:
        return None
    w_edge, w_depth = params.rect_edge_weight, params.rect_depth_weight * patch.depth_trust
    w_mask = params.rect_mask_weight if own is not None and own.any() else 0.0
    if w_edge + w_depth <= 0:
        return None

    def score(deg):
        rad = np.radians(np.asarray(deg, np.float32))
        edge = patch.edge(rad)
        depth = patch.depth(rad) if w_depth > 0 else np.zeros_like(edge)
        return (w_edge * edge + w_depth * depth), edge, depth

    def axis_of(deg):
        return (math.cos(math.radians(deg)) * patch.a + math.sin(math.radians(deg)) * patch.b)

    # the long side over 180 deg = both side assignments over 90 deg
    coarse = np.arange(0.0, 180.0, COARSE_DEG)
    total = score(coarse)[0]
    peaks = []
    for i in np.argsort(-total):
        if all(_apart(coarse[i], p, 180) > PEAK_GAP_DEG for p in peaks):
            peaks.append(coarse[i])
        if len(peaks) == PEAKS:
            break
    steps = np.arange(-COARSE_DEG, COARSE_DEG + FINE_DEG / 2, FINE_DEG)
    fine = (np.array(peaks)[:, None] + steps) % 180
    total = score(fine.ravel())[0].reshape(fine.shape)
    start = math.degrees(math.atan2(start_axis @ patch.b, start_axis @ patch.a)) % 180
    degs = np.append(fine[np.arange(len(peaks)), total.argmax(axis=1)], start)
    total, edge, depth = score(degs)
    mask = np.full(len(degs), math.nan)
    if w_mask > 0:
        mask = np.array([silhouette_iou(center, axis_of(deg), scene.n, dims, k, d, own, others,
                                        params.silhouette_shift) for deg in degs])
        total = total + w_mask * mask
    total = total / (w_edge + w_depth + w_mask)
    best = int(np.argmax(total[:-1]))
    # a standing cell turned 90 deg is the same grasp: not a rival direction
    period = 90 if top_level >= params.standing_min_height else 180
    rivals = [t for t, deg in zip(total, degs) if _apart(deg, degs[best], period) > PEAK_GAP_DEG]
    return RectFit(axis_of(degs[best]), float(degs[best]), float(total[best]), float(edge[best]),
                   float(depth[best]) if w_depth > 0 else math.nan, float(mask[best]),
                   float(total[best] - max(rivals, default=0.0)), float(total[-1]))

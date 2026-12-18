"""Depth-only cup region and upright rim estimation; no robot commands."""

import cv2
import numpy as np


def cup_candidates(meters, keep, intrinsics, diameter=0.10):
    """Diagnostic heuristics, not semantic recognition or rim reconstruction.

    Image connectivity proposes regions; metric spans reject unlikely sizes.
    No closing/filling: do not invent depth across the gripper's occlusion.
    """
    fx, fy, cx, cy = intrinsics
    # Cut depth discontinuities so a few image pixels cannot join cup and table.
    connected = keep.copy()
    for axis in (0, 1):
        before, after = [slice(None)] * 2, [slice(None)] * 2
        before[axis], after[axis] = slice(None, -1), slice(1, None)
        before, after = tuple(before), tuple(after)
        with np.errstate(invalid="ignore"):
            edge = keep[before] & keep[after] & (np.abs(meters[before] - meters[after]) > 0.015)
        connected[before] &= ~edge
        connected[after] &= ~edge
    clean = cv2.morphologyEx(connected.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(clean, 8)
    candidates = []
    height, width = meters.shape
    for label in range(1, count):
        x, y, w, h, area = [int(v) for v in stats[label]]
        if area < 80 or x <= 1 or y <= 1 or x + w >= width - 1 or y + h >= height - 1:
            continue  # Clipped regions cannot provide a reliable size estimate.
        rows, cols = np.nonzero(labels == label)
        z = meters[rows, cols]
        points = np.column_stack(((cols - cx) * z / fx, (rows - cy) * z / fy, z))
        spans = np.percentile(points, 95, axis=0) - np.percentile(points, 5, axis=0)
        projected = np.array([w / fx, h / fy]) * np.median(z)
        major, minor = max(projected), min(projected)
        fill = area / (w * h)
        if not (
            0.5 * diameter <= major <= 1.8 * diameter
            and 0.25 * diameter <= minor <= 1.5 * diameter
            and major / minor <= 3
            and fill >= 0.3
            and max(spans) <= 0.22
        ):
            continue
        score = float(np.exp(-abs(major - diameter) / (0.5 * diameter)) * fill)
        mask = (labels == label).astype(np.uint8)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates.append(
            {
                "xyz": np.median(points, axis=0).tolist(),
                "pixel": [int(np.median(cols)), int(np.median(rows))],
                "span_m": spans.tolist(),
                "bbox": [x, y, w, h],
                "score": score,
                "contours": contours,
                "_mask": mask,
            }
        )
    return sorted(candidates, key=lambda item: item["score"], reverse=True)


def rotation_matrix(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not np.all(np.isfinite(q)) or norm < 0.99 or norm > 1.01:
        raise ValueError("Invalid transform quaternion")
    x, y, z, w = q / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def deproject(meters, mask, intrinsics):
    rows, cols = np.nonzero(mask)
    z = meters[rows, cols]
    fx, fy, cx, cy = intrinsics
    points = np.column_stack(((cols - cx) * z / fx, (rows - cy) * z / fy, z))
    return points, np.column_stack((cols, rows))


def _fit_free_radius_rim(points, inner_radius=0.045, wall=0.005):
    """Fit a horizontal rim in gravity-aligned coordinates, rejecting short arcs.

    Only the top 8 mm of the region is considered. This does not reconstruct an
    invisible rim from the body centroid. A failed fit is never a motion target.
    """
    points = np.asarray(points, dtype=float)
    points = points[np.all(np.isfinite(points), axis=1)]
    if len(points) < 50:
        return None, "RIM_UNCERTAIN: too few points"
    top = np.percentile(points[:, 2], 98)
    band = points[(points[:, 2] >= top - 0.008) & (points[:, 2] <= top + 0.003)]
    if len(band) < 30:
        return None, "RIM_UNCERTAIN: insufficient upper edge depth"
    # Bound work deterministically; do not repeatedly use one angular cluster.
    if len(band) > 1000:
        band = band[np.linspace(0, len(band) - 1, 1000).astype(int)]
    xy = band[:, :2]
    rng = np.random.default_rng(71)
    best = None
    for _ in range(180):
        sample = xy[rng.choice(len(xy), 3, replace=False)]
        a = 2 * (sample[1:] - sample[0])
        if abs(np.linalg.det(a)) < 1e-5:
            continue
        center = np.linalg.solve(a, np.sum(sample[1:] ** 2, axis=1) - np.sum(sample[0] ** 2))
        radius = np.linalg.norm(center - sample[0])
        if not inner_radius - 0.004 <= radius <= inner_radius + wall + 0.004:
            continue
        errors = np.abs(np.linalg.norm(xy - center, axis=1) - radius)
        inliers = errors < 0.003
        if best is None or np.count_nonzero(inliers) > best[0]:
            best = (np.count_nonzero(inliers), inliers)
    if best is None or best[0] < 30 or best[0] / len(band) < 0.55:
        return None, "RIM_UNCERTAIN: upper edge does not match cup radius"
    inliers = best[1]
    selected = xy[inliers]
    # Refit and re-evaluate consensus, conditioning, coverage, and vertical spread.
    a = np.column_stack((2 * selected, np.ones(len(selected))))
    solution, _, _, _ = np.linalg.lstsq(a, np.sum(selected**2, axis=1), rcond=None)
    center = solution[:2]
    radius_squared = solution[2] + np.dot(center, center)
    if radius_squared <= 0:
        return None, "RIM_UNCERTAIN: invalid circle"
    radius = np.sqrt(radius_squared)
    errors = np.abs(np.linalg.norm(xy - center, axis=1) - radius)
    inliers = errors < 0.003
    if np.count_nonzero(inliers) < 30 or np.mean(inliers) < 0.55:
        return None, "RIM_UNCERTAIN: unstable circle fit"
    angles = np.sort(
        np.mod(np.arctan2(xy[inliers, 1] - center[1], xy[inliers, 0] - center[0]), 2 * np.pi)
    )
    coverage = 2 * np.pi - np.max(np.diff(np.r_[angles, angles[0] + 2 * np.pi]))
    sectors = len(np.unique(np.floor(angles / (np.pi / 6)).astype(int)))
    scatter = np.std(band[inliers, 2])
    residual = np.sqrt(np.mean(errors[inliers] ** 2))
    if (
        not inner_radius - 0.004 <= radius <= inner_radius + wall + 0.004
        or coverage < np.deg2rad(120)
        or sectors < 5
        or scatter > 0.0035
    ):
        return None, "RIM_UNCERTAIN: short arc, incorrect size, or non-level edge"
    xyz = np.r_[center, np.median(band[inliers, 2])]
    # This is a quality bound for gating, not a calibrated uncertainty guarantee.
    uncertainty = max(0.006, residual * 3 + scatter + 0.003)
    return {
        "center": xyz,
        "radius": radius,
        "points": band[inliers],
        "coverage_deg": float(np.rad2deg(coverage)),
        "error": float(uncertainty),
        "method": "measured_radius",
    }, "RIM_FIT"


def _fit_known_radius_rim(points, inner_radius, wall):
    """Estimate a center from measured partial arcs using the known rim annulus.

    Fit the middle of the configured inner/outer radii. Both centers of each
    chord are tested; competing centers remain invalid, not arbitrarily chosen.
    """
    points = np.asarray(points, dtype=float)
    points = points[np.all(np.isfinite(points), axis=1)]
    if len(points) < 50:
        return None, "too few points"
    top = np.percentile(points[:, 2], 98)
    band = points[(points[:, 2] >= top - .008) & (points[:, 2] <= top + .003)]
    if len(band) < 30:
        return None, "insufficient upper edge depth"
    if len(band) > 1000:
        band = band[np.linspace(0, len(band) - 1, 1000).astype(int)]
    xy = band[:, :2]
    radius = inner_radius + wall / 2
    rng = np.random.default_rng(71)
    solutions = []
    for _ in range(180):
        pair = xy[rng.choice(len(xy), 2, replace=False)]
        delta = pair[1] - pair[0]
        length = np.linalg.norm(delta)
        if length < radius * .6 or length >= 2 * radius:
            continue
        normal = np.array([-delta[1], delta[0]]) / length
        offset = np.sqrt(radius ** 2 - length ** 2 / 4) * normal
        for center in (pair.mean(axis=0) + offset, pair.mean(axis=0) - offset):
            # Robust fixed-radius least squares; never synthesize occluded points.
            for _ in range(8):
                vectors = center - xy
                lengths = np.linalg.norm(vectors, axis=1)
                inliers = (np.abs(lengths - radius) < .003) & (lengths > 1e-6)
                if np.count_nonzero(inliers) < 30:
                    break
                jacobian = vectors[inliers] / lengths[inliers, None]
                update, _, _, _ = np.linalg.lstsq(jacobian, lengths[inliers] - radius, rcond=None)
                center = center - update
                if np.linalg.norm(update) < 1e-6:
                    break
            vectors = xy - center
            lengths = np.linalg.norm(vectors, axis=1)
            errors = np.abs(lengths - radius)
            inliers = (errors < .003) & (lengths > 1e-6)
            count = np.count_nonzero(inliers)
            if count < 30 or count / len(band) < .55:
                continue
            directions = vectors[inliers] / lengths[inliers, None]
            eigenvalues = np.linalg.eigvalsh(directions.T @ directions / count)
            if eigenvalues[0] < .03:
                continue  # Nearly collinear patches cannot constrain both center axes.
            residual = float(np.sqrt(np.mean(errors[inliers] ** 2)))
            solutions.append((count, residual, center, inliers, eigenvalues[0]))
    if not solutions:
        return None, "known radius lacks well-conditioned depth support"
    solutions.sort(key=lambda item: (-item[0], item[1]))
    count, residual, center, inliers, conditioning = solutions[0]
    for other_count, other_residual, other_center, _, _ in solutions[1:]:
        if (other_count >= count * .9 and other_residual <= residual + .0005
                and np.linalg.norm(other_center - center) > .008):
            return None, "known radius gives ambiguous centers"
    angles = np.sort(np.mod(np.arctan2(xy[inliers, 1] - center[1],
                                      xy[inliers, 0] - center[0]), 2 * np.pi))
    coverage = 2 * np.pi - np.max(np.diff(np.r_[angles, angles[0] + 2 * np.pi]))
    scatter = float(np.std(band[inliers, 2]))
    if coverage < np.deg2rad(75) or scatter > .0035:
        return None, f"known-radius arc={np.rad2deg(coverage):.0f}deg height_spread={scatter:.4f}m"
    # Include annulus uncertainty and sensitivity to arc geometry, not just fit residual.
    uncertainty = max(.006, 3 * residual + scatter + .003,
                      (wall / 2 + residual) / np.sqrt(conditioning))
    if uncertainty > .015:
        return None, f"known-radius center uncertainty={uncertainty:.4f}m exceeds .015m"
    return {
        "center": np.r_[center, np.median(band[inliers, 2])],
        "radius": radius,
        "points": band[inliers],
        "coverage_deg": float(np.rad2deg(coverage)),
        "error": float(uncertainty),
        "method": "known_radius",
    }, "RIM_FIT_KNOWN_RADIUS"


def fit_upright_rim(points, inner_radius=0.045, wall=0.005):
    fit, reason = _fit_free_radius_rim(points, inner_radius, wall)
    if fit is not None:
        return fit, reason
    fit, fallback_reason = _fit_known_radius_rim(points, inner_radius, wall)
    if fit is not None:
        return fit, fallback_reason
    return None, reason + "; " + fallback_reason


def fit_rim_candidates(meters, candidates, intrinsics, rotation, translation,
                       inner_radius=0.045, wall=0.005):
    """Validate each visible region before deciding whether the scene is ambiguous.

    Missing/self-masked depth stays missing. A valid circle must be supported by
    the measured arc; size scores alone never authorize a motion target.
    """
    evaluated = []
    for candidate in candidates:
        points, _ = deproject(meters, candidate["_mask"], intrinsics)
        fit, detail = fit_upright_rim(points @ rotation.T + translation, inner_radius, wall)
        evaluated.append((candidate, fit, detail))
    valid = [(candidate, fit) for candidate, fit, _ in evaluated if fit is not None]
    if len(valid) == 1:
        candidate, fit = valid[0]
        return candidate, fit, "RIM_FIT", evaluated
    if len(valid) > 1:
        return None, None, "RIM_UNCERTAIN: multiple geometrically valid rims", evaluated
    detail = "; ".join(f"candidate {i + 1}: {reason.removeprefix('RIM_UNCERTAIN: ')}"
                       for i, (_, _, reason) in enumerate(evaluated))
    return None, None, "RIM_UNCERTAIN: " + (detail or "no candidates"), evaluated


def far_edge_ratio(meters, mask, limit):
    """Share of a region's outline pixels at depth >= limit (cut by the far depth limit)."""
    inner = cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    edge = mask & ~inner
    if not edge.any():
        return 0.0
    with np.errstate(invalid="ignore"):
        return float(np.mean(meters[edge] >= limit))


def table_cup_rim(meters, keep, intrinsics, rotation, translation, table_z, cup_height,
                  workspace, inner_radius=0.045, wall=0.005, band=0.015, max_residual=0.02,
                  far=None, far_margin=0.02, max_far_edge=0.2, merge_split=False,
                  merge_span=1.2):
    """Rim-band circle of one upright cup above a known-height table, in base_link.

    far: depth limit used for keep; a region whose outline lies mostly near it is a
    slice of a farther object (size unreliable) and is dropped, never used as the cup.
    merge_split: cup-sized regions whose points together span at most merge_span cup
    diameters on the table are one cup. Seen from above (the cup view), a depth shadow
    along the rim splits the top from the outer side wall (seen: 6.5 + 7.0 cm
    pieces, 7.3 cm together). The side wall stays inside the cup's footprint, so one cup
    spans at most about its diameter from any view; two separate cups span more.
    """
    fx, fy, cx, cy = intrinsics
    rows, cols = np.nonzero(keep)
    z = meters[rows, cols]
    camera = np.column_stack(((cols - cx) * z / fx, (rows - cy) * z / fy, z))
    world = np.full(meters.shape + (3,), np.nan)
    world[rows, cols] = camera @ rotation.T + translation
    x0, x1, y0, y1 = workspace
    with np.errstate(invalid="ignore"):
        height = world[..., 2] - table_z
        above = keep & (height > 0.02) & (height < cup_height + 0.055)
        above &= (world[..., 0] > x0) & (world[..., 0] < x1)
        above &= (world[..., 1] > y0) & (world[..., 1] < y1)
    clean = cv2.morphologyEx(above.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(clean, 8)
    diameter = 2 * (inner_radius + wall)
    regions = []
    clipped = 0
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] < 200:
            continue
        mask = labels == label
        points = world[mask]
        span = np.percentile(points[:, :2], 95, axis=0) - np.percentile(points[:, :2], 5, axis=0)
        top = np.percentile(points[:, 2], 98) - table_z
        if 0.5 * diameter <= span.max() <= 1.6 * diameter and top >= 0.8 * cup_height:
            if far is not None and far_edge_ratio(meters, mask, far - far_margin) >= max_far_edge:
                clipped += 1
                continue
            regions.append({"mask": mask, "points": points})
    note = f" ({clipped} depth-clipped ignored)" if clipped else ""
    if not regions:
        return None, "NO_CANDIDATE: no cup-height region above the table" + note, regions
    merged = 1
    if len(regions) > 1 and merge_split:
        union = np.vstack([region["points"] for region in regions])
        span = np.percentile(union[:, :2], 95, axis=0) - np.percentile(union[:, :2], 5, axis=0)
        if span.max() <= merge_span * diameter:
            merged = len(regions)
            regions = [{"mask": np.logical_or.reduce([region["mask"] for region in regions]),
                        "points": union}]
        else:
            note += f" (together {span.max() * 100:.1f} cm, not one cup)"
    if len(regions) > 1:
        return None, f"AMBIGUOUS: {len(regions)} cup-height regions" + note, regions
    points = regions[0]["points"]
    rim = points[points[:, 2] > table_z + cup_height - band]
    if len(rim) < 30:
        return None, f"RIM_UNCERTAIN: {len(rim)} rim-band points", regions
    # Algebraic circle fit on the horizontal rim band.
    xy = rim[:, :2]
    design = np.c_[2 * xy, np.ones(len(xy))]
    solution, *_ = np.linalg.lstsq(design, (xy**2).sum(1), rcond=None)
    center = solution[:2]
    radius = float(np.sqrt(solution[2] + center @ center))
    residual = float(np.sqrt(np.mean((np.linalg.norm(xy - center, axis=1) - radius) ** 2)))
    angles = np.arctan2(xy[:, 1] - center[1], xy[:, 0] - center[0])
    coverage = 10.0 * np.count_nonzero(np.histogram(angles, bins=36, range=(-np.pi, np.pi))[0])
    if not 0.6 * inner_radius <= radius <= inner_radius + 2 * wall + 0.01 or residual > max_residual:
        return None, f"RIM_UNCERTAIN: radius={radius:.3f}m residual={residual:.4f}m", regions
    if coverage < 120:
        return None, f"RIM_UNCERTAIN: arc={coverage:.0f}deg", regions
    return {
        "center": np.r_[center, np.median(rim[:, 2])],
        "radius": radius,
        "residual": residual,
        "coverage_deg": coverage,
        "points": rim,
        "merged": merged,
    }, "RIM_FIT", regions


# Saved-cup check before the release (menu 5): rim locate + ring ray-cast, tapered cup.
CUP_HEIGHT, CUP_R_TOP, CUP_R_BOT, CUP_WALL, CUP_FLOOR = 0.135, 0.0425, 0.0375, 0.005, 0.008
RIM_BAND = (-0.020, 0.010)      # m; band around the saved rim height
RIM_ANNULUS = (0.0355, 0.0445)  # m; rim top, outer/inner wall tops, +-1.5 mm noise
RIM_SPAN = 0.035                # m; search half range around the saved center
RING_DEPTH = 0.02               # m; top part of the cup used by the ring check


def pixel_rays(shape, intrinsics, rotation, step=2):
    """Base-frame ray per subsampled pixel, scaled so that origin + ray * depth is the point."""
    fx, fy, cx, cy = intrinsics
    v, u = np.mgrid[0:shape[0]:step, 0:shape[1]:step]
    rays = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones(u.shape)], -1).reshape(-1, 3)
    return rays @ np.asarray(rotation, float).T


def depth_to_points(depth, rays, origin, min_depth=0.05):
    """Base-frame points of valid depths (meters along the optical axis) and the valid mask."""
    with np.errstate(invalid="ignore"):
        valid = np.isfinite(depth) & (depth > min_depth)
    return origin + rays[valid] * depth[valid, None], valid


def _cone_hits(origin, rays, center, r_bot, r_top, z_bot, height):
    """Both ray depths where each ray meets the vertical cone r(z) = r_bot + k (z - z_bot)."""
    k = (r_top - r_bot) / height
    ox, oy = origin[0] - center[0], origin[1] - center[1]
    a0 = r_bot + k * (origin[2] - z_bot)
    b0 = k * rays[:, 2]
    a = rays[:, 0] ** 2 + rays[:, 1] ** 2 - b0 * b0
    b = 2 * (ox * rays[:, 0] + oy * rays[:, 1] - a0 * b0)
    c = ox * ox + oy * oy - a0 * a0
    disc = b * b - 4 * a * c
    root = np.sqrt(np.where(disc >= 0, disc, np.nan))
    return (-b - root) / (2 * a), (-b + root) / (2 * a)


def expected_cup_depth(origin, rays, rim, height=CUP_HEIGHT, r_top=CUP_R_TOP, r_bot=CUP_R_BOT,
                       wall=CUP_WALL, floor=CUP_FLOOR):
    """Expected depth of a tapered cup with this rim center, and hit height above its bottom."""
    z_rim, z_bot = rim[2], rim[2] - height
    with np.errstate(invalid="ignore", divide="ignore"):
        t_side, _ = _cone_hits(origin, rays, rim, r_bot, r_top, z_bot, height)
        z_side = origin[2] + t_side * rays[:, 2]
        side = (t_side > 0) & (z_side >= z_bot) & (z_side <= z_rim)
        t_top = (z_rim - origin[2]) / rays[:, 2]
        r_hit = np.hypot(origin[0] + t_top * rays[:, 0] - rim[0],
                         origin[1] + t_top * rays[:, 1] - rim[1])
        top = (rays[:, 2] < 0) & (t_top > 0) & (r_hit <= r_top)
        # Ray through the opening: far inner wall, or the floor if the wall hit is lower.
        _, t_in = _cone_hits(origin, rays, rim, r_bot - wall, r_top - wall, z_bot, height)
        z_in = origin[2] + t_in * rays[:, 2]
        t_floor = (z_bot + floor - origin[2]) / rays[:, 2]
        inside = np.where(z_in >= z_bot + floor, t_in, t_floor)
        depth = np.full(len(rays), np.nan)
        depth[top] = np.where(r_hit >= r_top - wall, t_top, inside)[top]
        depth[side] = t_side[side]  # Front outer wall wins where the ray enters through the side.
        hit_height = origin[2] + depth * rays[:, 2] - z_bot
    return depth, hit_height


def depth_counts(measured, expected, select, tol=0.010):
    """Pixels where measured depth matches, is nearer (occluded) or farther (cup missing)."""
    with np.errstate(invalid="ignore"):
        valid = select & np.isfinite(expected) & np.isfinite(measured) & (measured > 0.05)
        diff = np.where(valid, measured - expected, 0.0)
    match = int(np.sum(valid & (np.abs(diff) <= tol)))
    nearer = int(np.sum(valid & (diff < -tol)))
    farther = int(np.sum(valid & (diff > tol)))
    return match, nearer, farther


def _xy_grid(cx, cy, half, step):
    """Square grid of xy centers around (cx, cy)."""
    g = np.arange(-half, half + 1e-9, step)
    gx, gy = np.meshgrid(cx + g, cy + g)
    return np.stack([gx.ravel(), gy.ravel()], 1)


def _best_annulus_center(xy, centers, annulus):
    """Center whose annulus holds the most xy points, and that vote count."""
    r = np.hypot(xy[None, :, 0] - centers[:, None, 0], xy[None, :, 1] - centers[:, None, 1])
    votes = ((r >= annulus[0]) & (r <= annulus[1])).sum(1)
    i = int(np.argmax(votes))
    return centers[i], int(votes[i])


def locate_rim(points, rim, band=RIM_BAND, annulus=RIM_ANNULUS, span=RIM_SPAN):
    """Rim xy offset from the saved rim by annulus voting: returns (dx, dy, votes, band_points)."""
    rel = np.asarray(points, float) - rim
    keep = (rel[:, 2] > band[0]) & (rel[:, 2] < band[1])
    keep &= np.hypot(rel[:, 0], rel[:, 1]) < span + annulus[1] + 0.005
    xy = rel[keep, :2]
    if len(xy) < 10:
        return 0.0, 0.0, 0, len(xy)
    coarse, coarse_votes = _best_annulus_center(xy, _xy_grid(0.0, 0.0, span, 0.002), annulus)
    fine, fine_votes = _best_annulus_center(xy, _xy_grid(coarse[0], coarse[1], 0.002, 0.0005),
                                            annulus)
    best, votes = (fine, fine_votes) if fine_votes > coarse_votes else (coarse, coarse_votes)
    return float(best[0]), float(best[1]), votes, len(xy)


def check_rim(depth, intrinsics, rotation, origin, rim, step=2, tol=0.010, band=RIM_BAND,
              annulus=RIM_ANNULUS, span=RIM_SPAN, ring_depth=RING_DEPTH, height=CUP_HEIGHT,
              r_top=CUP_R_TOP, r_bot=CUP_R_BOT):
    """Locate the rim near the saved rim, then count ring pixels of a cup ray-cast there.

    depth: HxW meters (0/NaN invalid); rotation, origin: camera optical frame in base_link.
    """
    origin = np.asarray(origin, float)
    rim = np.asarray(rim, float)
    rays = pixel_rays(depth.shape, intrinsics, rotation, step)
    measured = np.asarray(depth, float)[::step, ::step].ravel()
    points, _ = depth_to_points(measured, rays, origin)
    dx, dy, votes, band_points = locate_rim(points, rim, band, annulus, span)
    found = rim + np.array([dx, dy, 0.0])
    expected, hit_height = expected_cup_depth(origin, rays, found, height, r_top, r_bot)
    with np.errstate(invalid="ignore"):
        ring = hit_height >= height - ring_depth
    match, nearer, farther = depth_counts(measured, expected, ring, tol)
    return {
        "found_center_xy": found[:2],
        "offset_xy": np.array([dx, dy]),
        "votes": votes,
        "band_points": band_points,
        "ring_match": match,
        "ring_nearer": nearer,
        "ring_farther": farther,
    }


def rim_state(result, min_match=30, max_farther_ratio=0.2, absent_min_farther=20):
    """Per-frame state: FOUND, ABSENT (table seen past the ring) or UNCLEAR (ring occluded)."""
    match, farther = result["ring_match"], result["ring_farther"]
    if match >= min_match and farther / max(match + farther, 1) <= max_farther_ratio:
        return "FOUND"
    if farther >= absent_min_farther and farther >= match:
        return "ABSENT"
    return "UNCLEAR"


def rim_found(result, min_match=30, max_farther_ratio=0.2):
    """Per-frame rule: enough ring pixels match and few of them see past the cup."""
    return rim_state(result, min_match, max_farther_ratio) == "FOUND"

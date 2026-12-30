import math

import cv2
import numpy as np

GRID_PX = 50
GRID_COLOR = (160, 160, 160)
TEXT_COLOR = (255, 255, 255)
ROI_COLOR = (0, 255, 0)
COLOR_BOX_COLOR = (128, 128, 128)
VALID_COLOR = (0, 255, 0)
AMBIGUOUS_COLOR = (0, 165, 255)
POSE_TEXT = {'lying': 'L', 'standing': 'S', 'unknown': '?'}
# hybrid direction: s = seg kept, o = seg peak near the OBB box, b = box angle (no seg partner),
# r = rectangle fit
ANGLE_SOURCE_TEXT = {'hybrid:seg': 's', 'hybrid:obb-peak': 'o', 'hybrid:obb': 'b',
                     'hybrid:rect': 'r',
                     'hybrid:seg+sil': 's*', 'hybrid:obb-peak+sil': 'o*'}  # * = silhouette swap
FONT = cv2.FONT_HERSHEY_PLAIN


def put_text_cw(image, text, org, font, scale, color, thickness=1, line_type=cv2.LINE_8):
    """cv2.putText for the web panel, which shows this image rotated 90 deg CCW: the text reads
    upright there, and org is the source pixel that becomes the bottom-left of its box (kept inside
    the image)."""
    (width, height), baseline = cv2.getTextSize(text, font, scale, thickness)
    pad = thickness + 1  # strokes spill past getTextSize
    rows, cols = image.shape[:2]
    width, tall = min(width + 2 * pad, rows), min(height + baseline + 2 * pad, cols)
    u = int(np.clip(org[0], 0, cols - tall))
    v = int(np.clip(org[1], 0, rows - width))
    region = image[v:v + width, u:u + tall]
    upright = cv2.rotate(region, cv2.ROTATE_90_COUNTERCLOCKWISE)
    cv2.putText(upright, text, (pad, height + pad), font, scale, color, thickness, line_type)
    region[:] = cv2.rotate(upright, cv2.ROTATE_90_CLOCKWISE)


def draw_grid(image, step=GRID_PX):
    out = image.copy()
    height, width = out.shape[:2]
    for u in range(0, width, step):
        cv2.line(out, (u, 0), (u, height - 1), GRID_COLOR, 1)
        cv2.putText(out, str(u), (u + 2, 10), FONT, 0.7, TEXT_COLOR, 1)
    for v in range(step, height, step):
        cv2.line(out, (0, v), (width - 1, v), GRID_COLOR, 1)
        cv2.putText(out, str(v), (2, v + 10), FONT, 0.7, TEXT_COLOR, 1)
    return out


def draw_roi(image, roi):
    u0, v0, u1, v1 = roi
    out = image.copy()
    cv2.rectangle(out, (u0, v0), (u1 - 1, v1 - 1), ROI_COLOR, 1)
    return out


def depth_colormap(depth, mask):
    """Color valid depth by its 2-98 percentile range; invalid pixels stay black."""
    out = np.zeros((*depth.shape, 3), np.uint8)
    if not mask.any():
        return out, float('nan'), float('nan')
    low, high = np.percentile(depth[mask], (2, 98))
    scaled = np.nan_to_num(np.clip((depth - low) / max(high - low, 1e-6), 0.0, 1.0))
    colored = cv2.applyColorMap((scaled * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    out[mask] = colored[mask]
    text = f'{low:.2f}m (blue) - {high:.2f}m (red), black = invalid'
    cv2.putText(out, text, (2, out.shape[0] - 4), FONT, 0.8, TEXT_COLOR, 1)
    return out, float(low), float(high)


def draw_box(image, box, color, thickness=1, line_type=cv2.LINE_8):
    u, v, length, width, angle = box
    rect = ((u, v), (length, width), math.degrees(angle))
    cv2.polylines(image, [np.intp(cv2.boxPoints(rect))], True, color, thickness, line_type)


def draw_observation_boxes(image, objects):
    """Draw clean oriented detection boxes only (no index or score text)."""
    out = image.copy()
    height, width = out.shape[:2]
    for obj in objects:
        if not (math.isfinite(obj.u) and math.isfinite(obj.v)
                and math.isfinite(obj.length) and math.isfinite(obj.width)
                and math.isfinite(obj.angle)):
            continue
        if not (0 <= obj.u < width and 0 <= obj.v < height):
            continue
        if obj.length <= 0 or obj.width <= 0:
            continue
        color = AMBIGUOUS_COLOR if getattr(obj, 'status', 0) == 3 else VALID_COLOR
        draw_box(out, (obj.u, obj.v, obj.length, obj.width, obj.angle),
                 color, thickness=2, line_type=cv2.LINE_AA)
    return out


def draw_blobs(image, blobs, roi=None, floor=float('nan')):
    """Gray = whole color blob, green/orange = output box, letter = pose, number = mm."""
    out = image.copy()
    if roi is not None and any(roi):
        out = draw_roi(out, roi)
    for blob in blobs:
        color = AMBIGUOUS_COLOR if blob.ambiguous else VALID_COLOR
        if blob.color_box is not None:
            draw_box(out, blob.color_box, COLOR_BOX_COLOR)
        draw_box(out, (blob.u, blob.v, blob.length, blob.width, blob.angle), color)
        half = blob.length / 2
        tip = (blob.u + half * math.cos(blob.angle), blob.v + half * math.sin(blob.angle))
        cv2.line(out, (round(blob.u), round(blob.v)), (round(tip[0]), round(tip[1])), color, 1)
        height = f'{blob.height * 1000:.0f}' if math.isfinite(blob.height) else '-'
        put_text_cw(out, f'{POSE_TEXT.get(blob.pose_label, "?")}{height}',
                    (round(blob.u) + 4, round(blob.v) + 4), FONT, 0.9, color, 1)
    floor_text = f'{floor:.3f}m' if math.isfinite(floor) else '-'
    put_text_cw(out, f'n={len(blobs)} floor={floor_text}', (2, 2), FONT, 0.9, TEXT_COLOR, 1)
    return out


def draw_seg_objects(image, objects, plane_found):
    """Top face (known size projected from the plane, see seg_detector.face_corners), its center
    and '#number score' (the number of the info panel row): green = usable, orange = ambiguous."""
    out = image.copy()
    height, width = out.shape[:2]
    for i, obj in enumerate(objects, 1):
        if not (0 <= obj.u < width and 0 <= obj.v < height):
            continue  # center off the image or not finite: cv2 may reject it
        color = AMBIGUOUS_COLOR if obj.ambiguous else VALID_COLOR
        if obj.face_corners is not None:
            cv2.polylines(out, [obj.face_corners], True, color, 1, cv2.LINE_AA)
            corners = obj.face_corners.reshape(-1, 2)
            # Right of the face, near its top, as seen in the rotated web view.
            at = (int(corners[:, 0].max()) - 8, int(corners[:, 1].max()) + 3)
        else:
            draw_box(out, (obj.u, obj.v, obj.length, obj.width, obj.angle), color)
            at = (round(obj.u) + 6, round(obj.v) + 6)
        cv2.circle(out, (round(obj.u), round(obj.v)), 2, color, -1)
        put_text_cw(out, f'#{i} {obj.score:.2f}', at, FONT, 0.8, color, 1, cv2.LINE_AA)
    return out


# Minimal Gripper Claw AR colors (matches ffw_grasp/overlay.py BGR palette)
GRASP_TOP_FILL = (110, 220, 60)
GRASP_TOP_EDGE = (128, 222, 74)
GRASP_CHOSEN_FILL = (248, 189, 56)
GRASP_CHOSEN_EDGE = (252, 211, 125)
GRASP_CHOSEN_ARROW = (254, 242, 224)
GRASP_BLOCKED_FILL = (68, 68, 239)
GRASP_BLOCKED_EDGE = (113, 113, 248)
GRASP_NEAR_Z = 0.025  # m: clip points behind or too close to camera optical plane


def compile_grasp_overlay_3d(payload):
    """Pre-pack JSON 3D grasp geometry into one contiguous (N, 3) float64 array for <0.3ms/frame AR."""
    if not isinstance(payload, dict) or not payload.get('top'):
        return None
    pts = []

    def add_group(items):
        if not items:
            return None
        start = len(pts)
        pts.extend(items)
        return (start, len(pts))

    top_slice = add_group(payload.get('top'))
    center_slice = add_group([payload['center']]) if payload.get('center') else None
    finger_slices = [s for f in (payload.get('fingers') or ()) if (s := add_group(f)) is not None]
    yoke_slice = add_group(payload.get('yoke'))
    apex_slice = add_group([payload['apex']]) if payload.get('apex') else None
    arrow_slices = [s for a in (payload.get('arrows') or ()) if (s := add_group(a)) is not None]
    if not pts:
        return None
    arr = np.asarray(pts, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] != 3 or not np.all(np.isfinite(arr)):
        return None
    return {
        'frame_id': str(payload.get('frame_id') or 'base_link'),
        'blocked': bool(payload.get('blocked', False)),
        'points': arr,
        'top': top_slice,
        'center': center_slice,
        'fingers': finger_slices,
        'yoke': yoke_slice,
        'apex': apex_slice,
        'arrows': arrow_slices,
    }


def _fill_poly_alpha_roi(image, pixels, fill_color, edge_color, alpha, thickness):
    """Alpha-blend a polygon inside its tight clipped ROI only (avoids full-frame copies)."""
    h, w = image.shape[:2]
    x, y, bw, bh = cv2.boundingRect(pixels)
    x0 = max(0, x - 2)
    y0 = max(0, y - 2)
    x1 = min(w, x + bw + 2)
    y1 = min(h, y + bh + 2)
    if x1 <= x0 or y1 <= y0:
        return
    roi = image[y0:y1, x0:x1]
    shifted = pixels - np.array([x0, y0], dtype=np.int32)
    layer = roi.copy()
    cv2.fillPoly(layer, [shifted], fill_color, cv2.LINE_AA)
    cv2.addWeighted(layer, alpha, roi, 1.0 - alpha, 0.0, dst=roi)
    if thickness > 0:
        cv2.polylines(roi, [shifted], True, edge_color, thickness, cv2.LINE_AA)


def _slice_pixels(projected, valid, sl, limit):
    if sl is None:
        return None
    s, e = sl
    if not valid[s:e].all():
        return None
    pts = projected[s:e]
    if np.abs(pts).max() > limit:
        return None
    return np.round(pts).astype(np.int32)


def project_point_3d(point_base, r_cb, t_cb, k, d):
    """Project one 3D base_frame point into the live camera; returns (u, v, z_cam) or None."""
    pt_cam = r_cb @ point_base + t_cb
    z = float(pt_cam[2])
    if z <= GRASP_NEAR_Z:
        return None
    pts_2d, _ = cv2.projectPoints(
        pt_cam.reshape(1, 1, 3),
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        k, d,
    )
    return float(pts_2d[0, 0, 0]), float(pts_2d[0, 0, 1]), z


def draw_grasp_overlay_3d(image, compiled, r_cb, t_cb, k, d, in_place=False,
                          snap_shift=(0.0, 0.0), alpha_scale=1.0):
    """Project base-frame 3D grasp claw into the live wrist camera frame in <0.5 ms.

    snap_shift=(du, dv) applies a 2D visual-servo offset in pixel coordinates;
    alpha_scale in [0, 1] smoothly fades out the whole overlay at close range.
    """
    if compiled is None or alpha_scale <= 0.02:
        return image
    pts_cam = compiled['points'] @ r_cb.T + t_cb
    valid = pts_cam[:, 2] > GRASP_NEAR_Z
    if not valid.any():
        return image

    projected = np.empty((len(pts_cam), 2), dtype=np.float64)
    pts_2d, _ = cv2.projectPoints(
        pts_cam[valid].reshape(-1, 1, 3),
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        k, d,
    )
    projected[valid] = pts_2d.reshape(-1, 2)
    du, dv = float(snap_shift[0]), float(snap_shift[1])
    if du != 0.0 or dv != 0.0:
        projected[valid, 0] += du
        projected[valid, 1] += dv

    out = image if in_place else image.copy()
    h, w = out.shape[:2]
    limit = float(max(w, h) * 4)

    # When fading out (alpha_scale < 0.99), draw onto a tight ROI copy and blend once.
    fade_roi = None
    draw_target = out
    offset_xy = np.array([0, 0], dtype=np.int32)
    if alpha_scale < 0.99:
        vpts = projected[valid]
        finite = np.isfinite(vpts).all(axis=1) & (np.abs(vpts).max(axis=1) <= limit)
        if not finite.any():
            return out
        xs, ys = vpts[finite, 0], vpts[finite, 1]
        x0 = max(0, int(math.floor(xs.min())) - 12)
        y0 = max(0, int(math.floor(ys.min())) - 12)
        x1 = min(w, int(math.ceil(xs.max())) + 12)
        y1 = min(h, int(math.ceil(ys.max())) + 12)
        if x1 <= x0 or y1 <= y0:
            return out
        fade_roi = (x0, y0, x1, y1)
        draw_target = out[y0:y1, x0:x1].copy()
        offset_xy = np.array([x0, y0], dtype=np.int32)
        projected[valid, 0] -= x0
        projected[valid, 1] -= y0

    th, tw = draw_target.shape[:2]
    blocked = compiled['blocked']

    top_pts = _slice_pixels(projected, valid, compiled['top'], limit)
    if top_pts is not None:
        _fill_poly_alpha_roi(
            draw_target, top_pts,
            GRASP_BLOCKED_FILL if blocked else GRASP_TOP_FILL,
            GRASP_BLOCKED_EDGE if blocked else GRASP_TOP_EDGE,
            0.22, 2,
        )

    if blocked:
        for sl in compiled['fingers']:
            f_pts = _slice_pixels(projected, valid, sl, limit)
            if f_pts is not None:
                _fill_poly_alpha_roi(draw_target, f_pts, GRASP_BLOCKED_FILL, GRASP_BLOCKED_EDGE, 0.28, 1)
        c_pts = _slice_pixels(projected, valid, compiled['center'], limit)
        if c_pts is not None:
            cx, cy = int(c_pts[0, 0]), int(c_pts[0, 1])
            if 0 <= cx < tw and 0 <= cy < th:
                cv2.line(draw_target, (cx - 6, cy - 6), (cx + 6, cy + 6), GRASP_BLOCKED_EDGE, 2, cv2.LINE_AA)
                cv2.line(draw_target, (cx + 6, cy - 6), (cx - 6, cy + 6), GRASP_BLOCKED_EDGE, 2, cv2.LINE_AA)
    else:
        # U-bracket bridge (semi-transparent via tight ROI)
        yoke_pts = _slice_pixels(projected, valid, compiled['yoke'], limit)
        if yoke_pts is not None:
            x, y, bw, bh = cv2.boundingRect(yoke_pts)
            x0, y0 = max(0, x - 3), max(0, y - 3)
            x1, y1 = min(tw, x + bw + 3), min(th, y + bh + 3)
            if x1 > x0 and y1 > y0:
                roi = draw_target[y0:y1, x0:x1]
                shifted = yoke_pts - np.array([x0, y0], dtype=np.int32)
                layer = roi.copy()
                cv2.polylines(layer, [shifted], False, GRASP_CHOSEN_FILL, 2, cv2.LINE_AA)
                cv2.addWeighted(layer, 0.80, roi, 0.20, 0.0, dst=roi)

        apex_pts = _slice_pixels(projected, valid, compiled['apex'], limit)
        if apex_pts is not None:
            ax, ay = int(apex_pts[0, 0]), int(apex_pts[0, 1])
            if 0 <= ax < tw and 0 <= ay < th:
                cv2.circle(draw_target, (ax, ay), 3, GRASP_CHOSEN_FILL, -1, cv2.LINE_AA)

        for sl in compiled['fingers']:
            f_pts = _slice_pixels(projected, valid, sl, limit)
            if f_pts is not None:
                _fill_poly_alpha_roi(draw_target, f_pts, GRASP_CHOSEN_FILL, GRASP_CHOSEN_EDGE, 0.40, 2)

        for sl in compiled['arrows']:
            a_pts = _slice_pixels(projected, valid, sl, limit)
            if a_pts is not None:
                cv2.fillPoly(draw_target, [a_pts], GRASP_CHOSEN_ARROW, cv2.LINE_AA)

        c_pts = _slice_pixels(projected, valid, compiled['center'], limit)
        if c_pts is not None:
            cx, cy = int(c_pts[0, 0]), int(c_pts[0, 1])
            if 0 <= cx < tw and 0 <= cy < th:
                cv2.line(draw_target, (cx - 5, cy), (cx + 5, cy), GRASP_CHOSEN_ARROW, 1, cv2.LINE_AA)
                cv2.line(draw_target, (cx, cy - 5), (cx, cy + 5), GRASP_CHOSEN_ARROW, 1, cv2.LINE_AA)

    if fade_roi is not None:
        x0, y0, x1, y1 = fade_roi
        dst = out[y0:y1, x0:x1]
        cv2.addWeighted(draw_target, float(alpha_scale), dst, 1.0 - float(alpha_scale), 0.0, dst=dst)

    return out

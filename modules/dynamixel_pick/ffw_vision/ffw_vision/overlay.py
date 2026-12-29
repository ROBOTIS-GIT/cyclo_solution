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

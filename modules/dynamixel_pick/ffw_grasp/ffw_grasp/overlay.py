import cv2
from ffw_vision.seg_detector import project
import numpy as np

# BGR colors for crisp readability on rotated 9:16 wrist views.
TOP_FILL = (110, 220, 60)
TOP_EDGE = (128, 222, 74)
CHOSEN_FILL = (248, 189, 56)
CHOSEN_EDGE = (252, 211, 125)
CHOSEN_ARROW = (254, 242, 224)
BLOCKED_FILL = (68, 68, 239)
BLOCKED_EDGE = (113, 113, 248)
BASKET = (11, 158, 245)
YOKE_HEIGHT = 0.035  # m above the finger tips for the U-bracket bridge


def _box_pixels(center, axis, normal, half_along, half_across, k, d):
    across = np.cross(normal, axis)
    corners = [
        center + su * half_along * axis + sv * half_across * across
        for su, sv in ((1, 1), (1, -1), (-1, -1), (-1, 1))
    ]
    return np.round(project(corners, k, d)).astype(np.int32)


def _fill_poly_alpha(image, pixels, color, alpha):
    layer = image.copy()
    cv2.fillPoly(layer, [pixels], color, cv2.LINE_AA)
    cv2.addWeighted(layer, alpha, image, 1.0 - alpha, 0.0, dst=image)


def _draw_filled_box(image, center, axis, normal, half_along, half_across,
                     fill_color, edge_color, alpha, thickness, k, d):
    pixels = _box_pixels(center, axis, normal, half_along, half_across, k, d)
    _fill_poly_alpha(image, pixels, fill_color, alpha)
    cv2.polylines(image, [pixels], True, edge_color, thickness, cv2.LINE_AA)
    return pixels


def draw_box(image, center, axis, normal, half_along, half_across, color, thickness, k, d):
    pixels = _box_pixels(center, axis, normal, half_along, half_across, k, d)
    cv2.polylines(image, [pixels], True, color, thickness, cv2.LINE_AA)


def _draw_pinch_arrow(image, finger_center, tip, close_axis, normal, side, params, k, d):
    """Draw a crisp inward-pointing triangle on the inner edge of a finger pad."""
    across = np.cross(normal, close_axis)
    inward = -side * close_axis
    inner_edge = finger_center + inward * (params.finger_max / 2)
    arrow_len = min(0.008, max(0.004, params.finger_max * 0.45))
    arrow_half_w = min(0.0055, max(0.003, params.finger_width * 0.28))
    pts_3d = [
        inner_edge + inward * arrow_len,
        inner_edge + across * arrow_half_w,
        inner_edge - across * arrow_half_w,
    ]
    pts = np.round(project(pts_3d, k, d)).astype(np.int32)
    cv2.fillPoly(image, [pts], CHOSEN_ARROW, cv2.LINE_AA)


def _draw_cross(image, center_px, size, color, thickness, diagonal=False):
    cx, cy = int(round(center_px[0])), int(round(center_px[1]))
    if diagonal:
        cv2.line(image, (cx - size, cy - size), (cx + size, cy + size), color, thickness, cv2.LINE_AA)
        cv2.line(image, (cx + size, cy - size), (cx - size, cy + size), color, thickness, cv2.LINE_AA)
    else:
        cv2.line(image, (cx - size, cy), (cx + size, cy), color, thickness, cv2.LINE_AA)
        cv2.line(image, (cx, cy - size), (cx, cy + size), color, thickness, cv2.LINE_AA)


def draw_grasp(image, grasp, k, d, params):
    """Minimal Gripper Claw overlay: clean target cell + chosen finger pads, U-yoke, and pinch arrows."""
    out = image.copy()
    n = grasp.normal
    center_px = project([grasp.center], k, d)[0]

    if grasp.chosen is None:
        # All candidates blocked: show clean red target + X and the primary candidate's pads.
        _draw_filled_box(
            out, grasp.center, grasp.axis, n, grasp.length_m / 2, grasp.width_m / 2,
            BLOCKED_FILL, BLOCKED_EDGE, 0.20, 2, k, d,
        )
        if grasp.candidates:
            c = grasp.candidates[0]
            tip = grasp.center - n * (grasp.target.top_height - c.tip_height)
            rise = c.opening / 2 * np.sin(c.roll) * np.cos(c.tilt)
            for side in (1, -1):
                finger = (
                    tip + side * (c.opening / 2 + params.finger_max / 2) * c.close_axis
                    + side * rise * n
                )
                _draw_filled_box(
                    out, finger, c.close_axis, n, params.finger_max / 2, params.finger_width / 2,
                    BLOCKED_FILL, BLOCKED_EDGE, 0.28, 1, k, d,
                )
        _draw_cross(out, center_px, 6, BLOCKED_EDGE, 2, diagonal=True)
        return out

    # Succeeded: draw only the final chosen grasp cleanly.
    c = grasp.chosen
    _draw_filled_box(
        out, grasp.center, grasp.axis, n, grasp.length_m / 2, grasp.width_m / 2,
        TOP_FILL, TOP_EDGE, 0.20, 2, k, d,
    )

    tip = grasp.center - n * (grasp.target.top_height - c.tip_height)
    rise = c.opening / 2 * np.sin(c.roll) * np.cos(c.tilt)
    fingers = [
        tip + side * (c.opening / 2 + params.finger_max / 2) * c.close_axis + side * rise * n
        for side in (1, -1)
    ]

    # U-bracket bridge connecting the two fingers (leans smoothly with tilt).
    yoke_offset = n * YOKE_HEIGHT + (c.lean * YOKE_HEIGHT * np.tan(c.tilt) if c.tilt else 0.0)
    yoke_pts = np.round(project(
        [fingers[0], fingers[0] + yoke_offset, fingers[1] + yoke_offset, fingers[1]], k, d
    )).astype(np.int32)
    yoke_layer = out.copy()
    cv2.polylines(yoke_layer, [yoke_pts], False, CHOSEN_FILL, 2, cv2.LINE_AA)
    cv2.addWeighted(yoke_layer, 0.78, out, 0.22, 0.0, dst=out)
    if c.tilt:
        mid_px = project([tip + yoke_offset], k, d)[0]
        cv2.circle(out, (int(round(mid_px[0])), int(round(mid_px[1]))), 3, CHOSEN_FILL, -1, cv2.LINE_AA)

    # Finger pads + inward pinch arrows.
    for side, finger in zip((1, -1), fingers, strict=True):
        _draw_filled_box(
            out, finger, c.close_axis, n, params.finger_max / 2, params.finger_width / 2,
            CHOSEN_FILL, CHOSEN_EDGE, 0.40, 2, k, d,
        )
        _draw_pinch_arrow(out, finger, tip, c.close_axis, n, side, params, k, d)

    _draw_cross(out, center_px, 5, CHOSEN_ARROW, 1, diagonal=False)
    return out


def draw_basket(image, basket, normal, k, d, params):
    """Subtle amber L-shaped corner brackets marking the basket rim."""
    out = image.copy()
    rim_center = basket.center + normal * params.basket_height
    across = np.cross(normal, basket.axis)
    half_l = params.basket_length / 2
    half_w = params.basket_width / 2
    leg_l = params.basket_length * 0.14
    leg_w = params.basket_width * 0.18
    for su, sv in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
        corner = rim_center + su * half_l * basket.axis + sv * half_w * across
        p1 = corner - su * leg_l * basket.axis
        p2 = corner - sv * leg_w * across
        pts = np.round(project([p1, corner, p2], k, d)).astype(np.int32)
        cv2.polylines(out, [pts], False, BASKET, 2, cv2.LINE_AA)
    return out

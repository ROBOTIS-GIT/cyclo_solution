from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class GraspCheckParams:
    """Where a held object shows in the wrist image (camera fixed to the hand)."""

    check_roi: tuple = (128, 112, 144, 130)  # u_min, v_min, u_max, v_max, max exclusive
    check_image_size: tuple = (424, 240)  # the roi holds for this image only
    check_near_depth: float = 0.225  # m: held 0.175-0.194, behind it 0.260 or more


def grasp_shares(depth, params):
    """(near, valid): share of the roi's valid pixels under check_near_depth, share with depth.

    depth: meters, NaN = no depth. near is 0 without any valid pixel: check valid first.
    """
    height, width = depth.shape
    if (width, height) != tuple(params.check_image_size):
        raise ValueError(f'depth image {width}x{height}, grasp check is set for'
                         f' {params.check_image_size[0]}x{params.check_image_size[1]}')
    u0, v0, u1, v1 = params.check_roi
    if not (0 <= u0 < u1 <= width and 0 <= v0 < v1 <= height):
        raise ValueError(f'grasp check roi {params.check_roi} is not inside {width}x{height}')
    values = depth[v0:v1, u0:u1]
    valid = values[np.isfinite(values)]
    near = float((valid < params.check_near_depth).mean()) if valid.size else 0.0
    return near, valid.size / values.size

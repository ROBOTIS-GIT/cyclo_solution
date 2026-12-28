"""Scene with whole boxes (side faces too), for the rectangle fit tests and tools."""
import itertools
import math

import cv2
import numpy as np
from test_seg_detector import D405, HEIGHT, K, Scene, WIDTH

from ffw_vision.seg_detector import project

SIDES = (0.0465, 0.034, 0.0285)
TOP, SIDE = (105, 110, 112), (35, 35, 38)  # BGR; the wrist light makes the top face brighter


class BoxScene(Scene):
    """Boxes given as (x, y, deg, up[, slope_deg]): up = the side standing on the table ('long',
    'mid' or 'short'), deg = long side of the top face, slope = turned about its short side."""

    def __init__(self, boxes, tilt_deg=45, stripes_deg=None, noise=0.0, holes=0.0, seed=0):
        super().__init__(tilt_deg=tilt_deg, d=D405)
        rng = np.random.default_rng(seed)
        solids = []
        self.boxes = []
        for x, y, deg, up, *slope in boxes:
            height = dict(zip(('long', 'mid', 'short'), SIDES))[up]
            long_m, short_m = [s for s in SIDES if s != height]
            lift = math.radians(slope[0]) if slope else 0.0
            foot, a, b = self.table_point(x, y)
            flat = math.cos(math.radians(deg)) * a + math.sin(math.radians(deg)) * b
            side = np.cross(self.n, flat)
            axis = math.cos(lift) * flat + math.sin(lift) * self.n
            normal = np.cross(axis, side)
            middle = foot + (height * math.cos(lift) + long_m * math.sin(abs(lift))) / 2 * self.n
            half = np.array([long_m, short_m, height]) / 2
            solids.append((middle, np.array([axis, side, normal]), half))
            self.boxes.append((middle + half[2] * normal, axis, side, long_m, short_m))
        # color from 9 rays per pixel: a real camera has no pixel staircases along the edges
        du, dv = np.gradient(self.rays, axis=1), np.gradient(self.rays, axis=0)
        corners = [middle + (np.array(s) * half) @ axes for middle, axes, half in solids
                   for s in itertools.product((-1, 1), repeat=3)]
        px = project(corners, K, self.d)
        u0, v0 = np.maximum(px.min(axis=0).astype(int) - 3, 0)
        u1, v1 = px.max(axis=0).astype(int) + 4
        near = np.s_[v0:v1, u0:u1]  # only this part shows boxes
        looks = [self._render(near, self.rays + i / 3 * du + j / 3 * dv, solids, stripes_deg)[2]
                 for i in (-1, 0, 1) for j in (-1, 0, 1)]
        owner = np.full((HEIGHT, WIDTH), -1)
        owner[near], self.depth[near], _ = self._render(near, self.rays, solids, None)
        self.color[near] = np.mean(looks, axis=0).round()
        self.color = cv2.GaussianBlur(self.color, (3, 3), 0)
        self.masks = [owner == i for i in range(len(boxes))]
        if noise > 0:  # depth errors of the D405 are smooth over a few pixels, plus outliers
            rough = cv2.GaussianBlur(rng.normal(0, 1, self.depth.shape), (0, 0), 2.0)
            self.depth += (noise * rough / rough.std()).astype(np.float32)
            self.color = np.clip(self.color + rng.normal(0, 4, self.color.shape), 0, 255
                                 ).astype(np.uint8)
        if holes > 0:
            blobs = cv2.GaussianBlur(rng.normal(0, 1, self.depth.shape), (0, 0), 1.5)
            self.depth[blobs > np.quantile(blobs, 1 - holes)] = math.nan

    def _render(self, near, all_rays, solids, stripes_deg):
        """(solid index or -1, depth, color) seen along each ray of the image part near."""
        depth, color = self.depth[near].copy(), self.color[near].copy()
        owner = np.full(depth.shape, -1)
        for index, (middle, axes, half) in enumerate(solids):
            rays, start = all_rays[near] @ axes.T, axes @ -middle  # in box coordinates
            with np.errstate(divide='ignore', invalid='ignore'):
                t0, t1 = (-half - start) / rays, (half - start) / rays
            enter, leave = np.minimum(t0, t1), np.maximum(t0, t1)
            z = enter.max(axis=2)
            hit = (z < leave.min(axis=2)) & (z < depth)
            top = hit & (enter.argmax(axis=2) == 2)
            owner[hit], depth[hit] = index, z[hit]
            color[hit] = SIDE
            color[top] = TOP
            if stripes_deg is not None and index == 0:  # strong marking clear of the rim
                p, t = start + rays * z[:, :, None], math.radians(stripes_deg)
                phase = p[:, :, 0] * math.sin(t) - p[:, :, 1] * math.cos(t)
                inner = (np.abs(p[:, :, :2]) < half[:2] - 0.004).all(axis=2)
                color[top & inner & (phase % 0.009 < 0.0045)] = (250, 250, 250)
        return owner, depth, color

    def corners(self, i=0, turn_deg=0.0, grow=1.0, shift=(0.0, 0.0)):
        """Image corners of top face i turned about its center (an OBB model's guess)."""
        center, axis, side, long_m, short_m = self.boxes[i]
        t = math.radians(turn_deg)
        u, v = math.cos(t) * axis + math.sin(t) * side, math.cos(t) * side - math.sin(t) * axis
        center = center + shift[0] * axis + shift[1] * side
        return project([center + grow * (sa * long_m / 2 * u + sb * short_m / 2 * v)
                        for sa, sb in ((1, 1), (1, -1), (-1, -1), (-1, 1))], K, self.d)

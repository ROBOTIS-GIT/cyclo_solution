from dataclasses import dataclass
import math
import time

from ffw_vision.obb_detector import detect_obb, face_object, ObbParams, windowed_peak
from ffw_vision.rectangle_fit import fit_rectangle, silhouette_iou
from ffw_vision.seg_detector import (
    add_time, detect_seg, known_face, plane_axes, support_scene)
import numpy as np

# angle sources: seg direction kept / seg vote peak near the box / box angle (no seg partner)
SEG, OBB_PEAK, OBB = 'hybrid:seg', 'hybrid:obb-peak', 'hybrid:obb'
RECT = 'hybrid:rect'  # rectangle of the known size (hybrid_orientation_method: rectangle_fit)


@dataclass(frozen=True)
class HybridParams(ObbParams):
    hybrid_window_deg: float = 25.0  # seg direction kept within this of the box angle
    hybrid_match_px: float = 10.0  # seg partner = mask center this close to the box center
    # m; a box larger than this holds two objects (ambiguous). Single boxes measured up to 67 x
    # 44 mm (they run large), two side by side are 57+ mm wide, end to end 93+ mm long
    box_max_length: float = 0.075
    box_max_width: float = 0.048
    silhouette_margin: float = 0.0  # IoU gap for the known box silhouette to swap long; 0 = off
    silhouette_shift: float = 0.004  # m; box center searched this far along each axis
    hybrid_orientation_method: str = 'legacy'  # or 'rectangle_fit': known-size rectangle over all
    # directions (rectangle_fit.py); the legacy direction stays where the fit is not sure
    rect_edge_weight: float = 1.0  # color edges along the four sides
    rect_depth_weight: float = 0.25  # top height points inside the rectangle (blurry on the D405)
    rect_mask_weight: float = 1.0  # silhouette of the whole box against the seg mask
    rect_min_confidence: float = 0.01  # score lead over other directions; less = legacy direction

    def __post_init__(self):
        if self.hybrid_orientation_method not in ('legacy', 'rectangle_fit'):
            raise ValueError('unknown hybrid_orientation_method: '
                             f'{self.hybrid_orientation_method}')


def plane_deg(axis, a, b):
    """Direction of a plane vector in plane_axes coordinates, deg mod 90 (box axes)."""
    return math.degrees(math.atan2(axis @ b, axis @ a)) % 90.0


def diff90(x, y):
    return abs((x - y + 45) % 90 - 45)


def known_dims(top_level, params):
    """(long, short, height) of the known box for the top height; None without face_long."""
    face = known_face(top_level, params)
    if face is None:
        return None
    sides = [params.face_long, params.face_mid, params.face_short]
    for side in face:
        sides.remove(side)
    return face[0], face[1], sides[0]


def box_dims(top_level, params):
    """known_dims of a lying box; None if standing."""
    return None if top_level >= params.standing_min_height else known_dims(top_level, params)


def split_masks(segments, core, params):
    """(own, others): raw masks sharing dup_overlap of the smaller one with core, and the rest."""
    own, others, core_px = np.zeros_like(core), np.zeros_like(core), np.count_nonzero(core)
    for mask, score in segments:
        if score < params.conf:
            continue
        if np.count_nonzero(mask & core) >= params.dup_overlap * min(np.count_nonzero(mask),
                                                                     core_px):
            own |= mask
        else:
            others |= mask
    return own, others & ~own


def detect_hybrid(color_bgr, depth, k, d, segments, boxes, params, rays=None, debug=None,
                  timings=None):
    """OBB boxes give the objects, center and top height; the seg mask gives the direction (color
    edge votes) and the size (top face points; the boxes come out 4-12 mm too large). The seg
    direction is kept within hybrid_window_deg of the box angle; further off (a wrong peak won,
    seen on tilted objects) the strongest seg vote peak near the box is used. Which side is long
    comes with the direction: the seg axis (as measured with the seg size) when the seg direction
    is kept, else the box's long side. A box without a seg partner keeps its own angle and size.
    Ambiguity (two objects as one) is judged on the box size only (box_max_length/width): the
    boxes count the objects, and a seg mask can swell with a wall shadow next to the object.
    With silhouette_margin > 0, a lying object with a seg partner gets its long side from the
    known box's silhouette: swapped when the turned box fits the mask better by the margin.
    With hybrid_orientation_method 'rectangle_fit' all of this gives only the legacy direction:
    the known rectangle fitted over every direction replaces it, except without a known size, on
    a box holding two objects, without enough edges or below rect_min_confidence.

    segments: [(bool mask, score)], boxes: [(4x2 corners, score)] in source pixels.
    Returns (objects, plane or None) like detect_seg; debug gets one dict per object.
    timings: dict that gets the seconds of each step added (None = off); 'rect_fit' only with
    that method.
    """
    scene = support_scene(color_bgr, depth, k, d, params, rays, timings)
    if scene is None:
        return [], None
    start = time.perf_counter()
    n, plane_d = scene.n, scene.plane_d
    a, b = plane_axes(n)
    seg_info, box_info = [], []
    seg_objects, _ = detect_seg(color_bgr, depth, k, d, segments, params, scene.rays, seg_info,
                                scene)
    start = add_time(timings, 'seg_tops', start)
    box_objects, _ = detect_obb(color_bgr, depth, k, d, boxes, params, scene.rays, box_info,
                                scene)
    start = add_time(timings, 'obb_tops', start)
    objects = []
    for box, info in zip(box_objects, box_info):
        box_deg = plane_deg(info['axis'], a, b)
        partner = None
        for seg, sinfo in zip(seg_objects, seg_info):
            dist = math.hypot(seg.u - box.u, seg.v - box.v)
            if dist <= params.hybrid_match_px and (partner is None or dist < partner[0]):
                partner = (dist, seg, sinfo)
        final, source, mask_outline, votes = box_deg, OBB, None, {}
        length_m, width_m = info['length_m'], info['width_m']
        box_large = (length_m > params.box_max_length or width_m > params.box_max_width)
        if partner is not None:
            _, seg, sinfo = partner
            mask_outline, votes = seg.outline, sinfo
            length_m, width_m = seg.length_m, seg.width_m
            seg_deg = plane_deg(sinfo['axis'], a, b)
            if diff90(seg_deg, box_deg) <= params.hybrid_window_deg:
                final, source = seg_deg, SEG
            elif 'edge_deg' in sinfo:
                peak = windowed_peak(sinfo['edge_deg'], sinfo['edge_w'], box_deg,
                                     params.hybrid_window_deg)
                if peak is not None:
                    final, source = peak, OBB_PEAK
        if source == SEG:  # seg long side, the one its size was measured along
            axis = partner[2]['axis']
        else:  # turn the box's long axis onto the final direction (the long side stays long)
            turn = math.radians((final - box_deg + 45) % 90 - 45)
            axis = math.cos(turn) * info['axis'] + math.sin(turn) * np.cross(n, info['axis'])
        sil = None
        dims = box_dims(info['top_level'], params) if partner is not None else None
        if params.silhouette_margin > 0 and dims is not None:
            # raw masks: merged duplicates are their intersection, often a fragment
            own, others = split_masks(segments, partner[2]['mask'], params)
            across = np.cross(n, axis)
            sil = tuple(silhouette_iou(info['center'], ax, n, dims, k, d, own, others,
                                       params.silhouette_shift) for ax in (axis, across))
            if sil[1] - sil[0] >= params.silhouette_margin:
                axis, length_m, width_m = across, width_m, length_m
                source += '+sil'
        fit, legacy_axis, legacy_source = None, axis, source
        dims = known_dims(info['top_level'], params)
        if (params.hybrid_orientation_method == 'rectangle_fit' and dims is not None
                and not box_large):
            lap = time.perf_counter()
            # raw masks here too: detect_seg drops cells that hide the basket rim
            own, others = split_masks(segments, info['mask'], params)
            fit = fit_rectangle(scene, info['center'], axis, info['top_level'], dims, own, others,
                                k, d, params)
            if fit is not None and fit.confidence >= params.rect_min_confidence:
                axis, (length_m, width_m), source = fit.axis, dims[:2], RECT
                final = fit.deg % 90.0
            start += add_time(timings, 'rect_fit', lap) - lap  # not part of 'match'
        # the face is ambiguous exactly when the box is too large (limits set accordingly)
        limits = (0.0, 0.0) if box_large else (math.inf, math.inf)
        objects.append(face_object(info['center'], axis, length_m, width_m, info['top_level'],
                                   box.score, box.outline, source, n, k, d, params, mask_outline,
                                   limits))
        if debug is not None:
            region = info['region'] if partner is None else partner[2]['region']
            debug.append(dict(votes, mask=info['mask'], region=region | info['region'],
                              top_level=info['top_level'], rect_deg=box_deg, box_deg=box_deg,
                              final_deg=final, source=source, silhouette_iou=sil, rect_fit=fit,
                              legacy_source=legacy_source,
                              legacy_deg=math.degrees(math.atan2(legacy_axis @ b,
                                                                 legacy_axis @ a)) % 180.0))
    add_time(timings, 'match', start)
    return objects, (n, plane_d)


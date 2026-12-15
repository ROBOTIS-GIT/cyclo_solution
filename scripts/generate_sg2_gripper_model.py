#!/usr/bin/env python3
"""Build the demo's SG2 model with 45 mm fingers and explicit tool frames.

The bringup model/frames stay unchanged. Extra collision boxes are attached to
the existing distal finger links, so they follow the real gripper/mimic joints.
"""
import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

# The fixed planning TCP and moving distal geometry have different reference frames.
CONFIG = json.loads((Path(__file__).resolve().parents[1] / 'config/sg2_finger.json').read_text())


def mm(key):
    value = CONFIG[key] / 1000
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f'Invalid dimension: {key}')
    return value


def profile(key):
    points = tuple((h / 1000, v / 1000) for h, v in CONFIG[key])
    if (not points or points[0][0] != 0
            or any(not math.isfinite(h) or not math.isfinite(v) or v <= 0 for h, v in points)
            or any(a[0] >= b[0] for a, b in zip(points, points[1:]))):
        raise ValueError(f'Invalid finger profile: {key}')
    return points


EXTENSION_M = mm('tcp_extension_mm')
TIP_Z = mm('distal_pin_to_tip_mm')
PIN_TO_FACE = mm('inner_face_inset_mm')
FULLY_OPEN_GAP = mm('fully_open_gap_mm')
LAYER_M = mm('layer_mm')
PROFILE_END = mm('profile_end_mm')
FINGER_PROFILE = profile('thickness_by_height_mm')
WIDTH_PROFILE = profile('width_by_height_mm')
JOINT7_LIMITS = {'l': ('-2.0944', '1.5804'), 'r': ('-1.5804', '2.0944')}


def interpolate(points, height):
    if height >= points[-1][0]:
        return points[-1][1]
    for (h0, t0), (h1, t1) in zip(points, points[1:]):
        if height <= h1:
            return t0 + (t1 - t0) * max(height - h0, 0.0) / (h1 - h0)
    return points[-1][1]


def finger_thickness(height):
    return interpolate(FINGER_PROFILE, height)


def finger_layers():
    """Split at every profile knot so each layer encloses both linear segments."""
    if not TIP_Z - 0.040 < PROFILE_END <= TIP_Z:
        raise ValueError('Profile must overlap the distal STL ending at local Z = 40 mm')
    edges = {i * LAYER_M for i in range(math.ceil(PROFILE_END / LAYER_M))}
    edges.update(h for h, _ in FINGER_PROFILE + WIDTH_PROFILE if h < PROFILE_END)
    edges = sorted({round(h, 9) for h in edges | {PROFILE_END}})
    return [(a, b, max(finger_thickness(a), finger_thickness(b)))
            for a, b in zip(edges, edges[1:])]


def opening_correction(root, side):
    """SG2 joint frames are aligned at q=0. Fit the pad gap symmetrically."""
    def y(index):
        origin = root.find(f"joint[@name='gripper_{side}_joint{index}']/origin")
        if origin is None:
            raise ValueError(f'Missing gripper joint origin: {side}/{index}')
        return float(origin.get('xyz').split()[1])

    span = y(1) + y(2) - y(3) - y(4)
    if not math.isfinite(span) or span <= FULLY_OPEN_GAP:
        raise ValueError(f'Invalid distal link span for {side}: {span}')
    return (span - FULLY_OPEN_GAP) / 2 - PIN_TO_FACE


def extended_model(text):
    root = ET.fromstring(text)
    for side in ('l', 'r'):
        if root.find(f"link[@name='gripper_{side}_tcp']") is not None:
            raise ValueError('Model already has extended TCP frames')
        limit = root.find(f"joint[@name='arm_{side}_joint7']/limit")
        limit.set('lower', JOINT7_LIMITS[side][0])
        limit.set('upper', JOINT7_LIMITS[side][1])
        parent = f'end_effector_{side}_link'
        if root.find(f"link[@name='{parent}']") is None:
            raise ValueError(f'Missing SG2 tool link: {parent}')
        ET.SubElement(root, 'link', name=f'gripper_{side}_tcp')
        joint = ET.SubElement(root, 'joint', name=f'gripper_{side}_tcp_joint', type='fixed')
        ET.SubElement(joint, 'parent', link=parent)
        ET.SubElement(joint, 'child', link=f'gripper_{side}_tcp')
        ET.SubElement(joint, 'origin', xyz=f'0 0 {-EXTENSION_M}', rpy='0 0 0')
        inset = PIN_TO_FACE + opening_correction(root, side)
        for finger, sign in (('r2', 1), ('l2', -1)):
            link = root.find(f"link[@name='gripper_{side}_rh_p12_rn_{finger}']")
            if link is None:
                raise ValueError(f'Missing SG2 distal finger: {side}/{finger}')
            # RH-P12-RN distal STL ends at local Z=40 mm; measured taper in layers.
            for index, (low, high, thickness) in enumerate(finger_layers()):
                width = max(interpolate(WIDTH_PROFILE, h) for h in (low, high))
                y = sign * (thickness / 2 - inset)
                xyz = f'0 {y:.9f} {TIP_Z - (low + high) / 2:.9f}'
                size = f'{width:.9f} {thickness:.9f} {high - low:.9f}'
                for kind in ('collision', 'visual'):
                    part = ET.SubElement(link, kind, name=f'demo_extension_{index}')
                    ET.SubElement(part, 'origin', xyz=xyz, rpy='0 0 0')
                    ET.SubElement(ET.SubElement(part, 'geometry'), 'box', size=size)
                    if kind == 'visual':
                        material = ET.SubElement(part, 'material', name='demo_finger_extension')
                        ET.SubElement(material, 'color', rgba='0.3 0.3 0.3 1')
    ET.indent(root)
    return ET.tostring(root, encoding='unicode') + '\n'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    Path(args.output).parent.mkdir(parents=True, exist_ok=True)
    Path(args.output).write_text(extended_model(Path(args.input).read_text()))

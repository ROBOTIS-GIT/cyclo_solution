"""Arm chain from the URDF: forward kinematics, joint limits and the link sets the pick needs."""
from functools import lru_cache
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

FLIP = np.diag([-1.0, -1.0, 1.0])  # gripper is symmetric: same grasp turned 180 deg about z


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_matrix(axis, angle):
    x, y, z = axis / np.linalg.norm(axis)
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * k @ k


def transform(rotation, translation):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = rotation, translation
    return out


def quat_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def floats(element, attribute, default):
    text = default if element is None else element.get(attribute, default)
    return np.array([float(v) for v in text.split()])


class Chain:
    """Joints from root to tip link, read from URDF text."""

    def __init__(self, urdf, root, tip):
        joints = {}
        for joint in ET.fromstring(urdf).findall('joint'):  # skip ros2_control joints
            limit = joint.find('limit')
            joints[joint.find('child').get('link')] = {
                'name': joint.get('name'),
                'type': joint.get('type'),
                'parent': joint.find('parent').get('link'),
                'xyz': floats(joint.find('origin'), 'xyz', '0 0 0'),
                'rpy': floats(joint.find('origin'), 'rpy', '0 0 0'),
                'axis': floats(joint.find('axis'), 'xyz', '1 0 0'),
                'limit': (-math.inf, math.inf) if limit is None else
                (float(limit.get('lower', -math.inf)), float(limit.get('upper', math.inf))),
                'velocity': math.inf if limit is None else float(limit.get('velocity', math.inf)),
                'mimic': None if joint.find('mimic') is None else (
                    joint.find('mimic').get('joint'),
                    float(joint.find('mimic').get('multiplier', 1.0)),
                    float(joint.find('mimic').get('offset', 0.0))),
            }
        self.joints = []
        link = tip
        while link != root:
            if link not in joints:
                raise ValueError(f'no path from {root} to {tip} (stopped at {link})')
            self.joints.insert(0, joints[link])
            link = joints[link]['parent']
        for j in self.joints:  # origin transforms never change
            j['static'] = transform(rpy_matrix(*j['rpy']), j['xyz'])

    def moving(self):
        return [j['name'] for j in self.joints if j['type'] != 'fixed']

    def limits(self, name):
        return next(j['limit'] for j in self.joints if j['name'] == name)

    def velocity(self, name):
        """URDF velocity limit of a joint (inf when not given)."""
        return next(j['velocity'] for j in self.joints if j['name'] == name)

    def fk(self, values):
        """Tip pose (4x4) in the root frame; joints missing from values are 0."""
        out = np.eye(4)
        for j in self.joints:
            out = out @ j['static']
            if j['mimic']:
                source, multiplier, offset = j['mimic']
                q = values.get(source, 0.0) * multiplier + offset
            else:
                q = values.get(j['name'], 0.0)
            if j['type'] in ('revolute', 'continuous'):
                out = out @ transform(axis_matrix(j['axis'], q), np.zeros(3))
            elif j['type'] == 'prismatic':
                out = out @ transform(np.eye(3), j['axis'] * q)
        return out


def urdf_links(urdf, below=None):
    """Link names of the URDF text, or only those at and below link below."""
    root = ET.fromstring(urdf)
    if below is None:
        return {link.get('name') for link in root.findall('link')}
    children = {}
    for joint in root.findall('joint'):
        children.setdefault(joint.find('parent').get('link'), []).append(
            joint.find('child').get('link'))
    out, todo = set(), [below]
    while todo:
        out.add(todo[-1])
        todo += children.get(todo.pop(), [])
    return out


@lru_cache(maxsize=32)
def mesh_bounds(uri):
    """Local bounds of the SG2 binary collision STLs, before URDF scaling."""
    if uri.startswith('package://'):
        from ament_index_python.packages import get_package_share_directory
        package, relative = uri[len('package://'):].split('/', 1)
        path = Path(get_package_share_directory(package)) / relative
    else:
        path = Path(uri.removeprefix('file://'))
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], 'little')
    if not count or len(data) != 84 + count * 50:
        raise ValueError(f'Expected binary STL collision mesh: {uri}')
    triangles = np.frombuffer(data, dtype='3<f4,(3,3)<f4,<u2', offset=84)
    vertices = triangles['f1'].reshape(-1, 3).astype(float)
    return vertices.min(axis=0), vertices.max(axis=0)


def link_boxes(urdf, root, frame, links, values):
    """Box collisions and local STL bounding boxes of links in frame (both below root) at joint values: [(rotation, centers,
    halves)], boxes of equal rotation in one entry; [] when the links have no boxes."""
    to_frame = np.linalg.inv(Chain(urdf, root, frame).fk(values))
    groups = []
    for link in ET.fromstring(urdf).findall('link'):
        if link.get('name') not in links:
            continue
        pose = to_frame @ Chain(urdf, root, link.get('name')).fk(values)
        for collision in link.findall('collision'):
            shape = collision.find('geometry/box')
            mesh = collision.find('geometry/mesh')
            origin = collision.find('origin')
            at = pose @ transform(rpy_matrix(*floats(origin, 'rpy', '0 0 0')),
                                  floats(origin, 'xyz', '0 0 0'))
            if shape is not None:
                half = floats(shape, 'size', '0 0 0') / 2
            elif mesh is not None:
                low, high = mesh_bounds(mesh.get('filename'))
                scale = floats(mesh, 'scale', '1 1 1')
                at[:3, 3] += at[:3, :3] @ ((low + high) * scale / 2)
                half = (high - low) * np.abs(scale) / 2
            else:
                raise ValueError(f"Unsupported finger collision on {link.get('name')}")
            for rotation, centers, halves in groups:
                if np.allclose(rotation, at[:3, :3], atol=1e-6):
                    break
            else:
                centers, halves = [], []
                groups.append((at[:3, :3], centers, halves))
            centers.append(at[:3, 3])
            halves.append(half)
    return [(r, np.array(c), np.array(h)) for r, c, h in groups]


def tip(chain, values, tip_below):
    """Fingertip position: tip_below m down the end effector z axis."""
    pose = chain.fk(values)
    return pose[:3, 3] - tip_below * pose[:3, 2]


def pose_parts(msg):
    """(position, rotation matrix) of a PoseStamped."""
    p, o = msg.pose.position, msg.pose.orientation
    return np.array([p.x, p.y, p.z]), quat_matrix(o.x, o.y, o.z, o.w)

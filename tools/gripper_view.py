"""Export a self-contained offline SG2 collision viewer from the generated URDF."""
import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
PICK = ROOT / 'modules/dynamixel_pick/ffw_pick'
sys.path.insert(0, str(PICK))
from ffw_pick.kinematics import Chain, floats, rpy_matrix, transform, mesh_bounds


def export_hand(urdf, description, side):
    robot = ET.fromstring(urdf)
    wrist = f'arm_{side}_link7'
    prefix = f'gripper_{side}_'
    base = prefix + 'rh_p12_rn_'
    reference = np.linalg.inv(Chain(urdf, wrist, base + 'base').fk({}))

    def pose(name):
        chain = Chain(urdf, wrist, name)
        def at(q):
            matrix = reference @ chain.fk({prefix + 'joint1': q})
            matrix[:3, 3] *= 1000
            return matrix[:3]
        # Parallel SG2 fingers have only constant, cos(q) and sin(q) terms.
        fixed = (at(0) + at(np.pi)) / 2
        cosine, sine = at(0) - fixed, at(np.pi / 2) - fixed
        for q in (.2, .6, 1.):
            np.testing.assert_allclose(fixed + cosine*np.cos(q) + sine*np.sin(q), at(q), atol=1e-7)
        return np.round([fixed, cosine, sine], 9).tolist()

    result = {'tcp': pose(prefix + 'tcp')[0], 'links': []}
    for suffix in ('base', 'l1', 'r1', 'l2', 'r2'):
        name = base + suffix
        link = robot.find(f"link[@name='{name}']")
        parts = []
        for collision in link.findall('collision'):
            origin = collision.find('origin')
            frame = transform(rpy_matrix(*floats(origin, 'rpy', '0 0 0')),
                              floats(origin, 'xyz', '0 0 0') * 1000)
            mesh = collision.find('geometry/mesh')
            if mesh is not None:
                path = description / mesh.get('filename').removeprefix('package://ffw_description/')
                low, high = mesh_bounds(str(path))
                scale = floats(mesh, 'scale', '1 1 1') * 1000
                data = np.fromfile(path, dtype='3<f4,(3,3)<f4,<u2', offset=84)
                parts.append(dict(frame=frame[:3].tolist(), mesh=(data['f1'] * scale).round(5).tolist(),
                                  center=((low+high)*scale/2).tolist(), size=((high-low)*abs(scale)).tolist()))
            else:
                parts.append(dict(frame=frame[:3].tolist(),
                                  size=(floats(collision.find('geometry/box'), 'size', '')*1000).tolist(),
                                  tip=collision.get('name') == 'demo_extension_0'))
        result['links'].append(dict(pose=pose(name), name=suffix, parts=parts))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, default=ROOT/'build/sg2_extended_grippers.urdf')
    parser.add_argument('--description', type=Path, default=ROOT.parent/'ai_worker/ffw_description')
    parser.add_argument('--output', type=Path, default=ROOT/'build/sg2_gripper_view.html')
    args = parser.parse_args()
    urdf = args.urdf.read_text()
    data = {s: export_hand(urdf, args.description, s) for s in 'lr'}
    data['table'] = yaml.safe_load((PICK/'config/gripper_table.yaml').read_text())['table']
    page = Path(__file__).with_suffix('.html').read_text()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(page.replace('/*MODEL*/', json.dumps(data, separators=(',', ':'))))
    print(args.output)


if __name__ == '__main__':
    main()

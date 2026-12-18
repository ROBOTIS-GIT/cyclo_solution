#!/usr/bin/env python3
"""Read-only: move menu 7 (cup_left_to_right) arm targets by DELTA along base x, y or z (default).

--arm right (default): the right cup_ready / insert targets. --arm left: the shared left hold,
checked along the right insert and the left linear moves of menus 7 and 9. Never sends motion
goals; uses /compute_fk, /compute_ik and /check_state_validity only. Seeds IK with the current
targets (same posture); prints YAML to paste.
Usage: python3 shift_cup_receiver_height.py 0.004 --axis x --arm left [--config .../handover.yaml]
"""
import argparse
import math
import sys

import rclpy
import yaml
from cup_layout_check import Checker

RIGHT = [f"arm_r_joint{i}" for i in range(1, 8)]
LEFT = [f"arm_l_joint{i}" for i in range(1, 8)]
LEFT_GRIP = [f"gripper_l_joint{i}" for i in range(1, 5)]
RIGHT_GRIP = [f"gripper_r_joint{i}" for i in range(1, 5)]
HELD = 0.32  # rad, gripper closed on the cup


def with_joints(state, names, values):
    joint_state = state.joint_state
    positions = list(joint_state.position)
    for i, name in enumerate(joint_state.name):
        if name in names:
            positions[i] = values[names.index(name)]
    joint_state.position = positions
    return state


def joints_of(state, names):
    values = dict(zip(state.joint_state.name, state.joint_state.position))
    return [round(float(values[name]), 8) for name in names]


def shift(node, arm, joints, other, delta, axis):
    """(new joints, new TCP pose, solved state) for one arm target moved along axis; exits on failure."""
    names, others = (LEFT, RIGHT) if arm == "left" else (RIGHT, LEFT)
    state = with_joints(with_joints(node.read_scene().robot_state, others, other), names, joints)
    position, q = node.link_pose(f"gripper_{arm[0]}_tcp", state)
    index = "xyz".index(axis)
    goal = list(position)
    goal[index] += delta
    status, solved = node.check(arm, (tuple(goal), q), state)
    if solved is None:
        sys.exit(f"{arm} at {axis} {goal[index]:.4f}: {status}")
    values = joints_of(solved, names)
    jump = max(abs(a - b) for a, b in zip(values, joints))
    reached, _ = node.link_pose(f"gripper_{arm[0]}_tcp", solved)
    print(f"{arm}: TCP {axis} {position[index]:.4f} -> {reached[index]:.4f} at "
          f"[{reached[0]:.4f}, {reached[1]:.4f}, {reached[2]:.4f}], max joint change {math.degrees(jump):.1f} deg")
    if jump > math.radians(20):
        sys.exit("posture flipped (joint change above 20 deg); not writing")
    return values, (reached, q), solved


def posed(node, left, right, left_grip, right_grip):
    state = node.read_scene().robot_state
    for names, values in ((LEFT, left), (RIGHT, right),
                          (LEFT_GRIP, [left_grip] * 4), (RIGHT_GRIP, [right_grip] * 4)):
        with_joints(state, names, values)
    return state


def check_left(node, sequences, left, pose, start, goal, delta, axis):
    """Check the shifted left hold against the right insert and the left lines of menus 7 and 9."""
    failed = False
    for label, right_grip, samples in (("right insert line, right open", 0.0, 41),
                                       ("right inserted and closed", HELD, 1)):
        contacts = set()
        for i in range(samples):
            t = i / (samples - 1) if samples > 1 else 1.0
            right = [a + (b - a) * t for a, b in zip(start, goal)]
            contacts.update(node.state_collisions(posed(node, left, right, HELD, right_grip)))
        print(f"{label}: {', '.join(sorted(contacts)) or 'no contact'}")
        failed = failed or bool(contacts)
    state, previous = posed(node, left, goal, 0.0, HELD), pose
    for seq, step in (("cup_left_to_right_release", "cup_retreat"),
                      ("cup_right_to_left_grasp", "cup_insert")):
        target = list(sequences[seq][step]["target"])
        target["xyz".index(axis)] += delta
        goal_pose = (tuple(target[:3]), (target[6], target[3], target[4], target[5]))
        status, state = node.line("left", previous, goal_pose, state)
        print(f"left line to {seq} {step}: {status}")
        if state is None:
            return False
        previous = goal_pose
    return not failed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("delta", type=float, help="TCP change in m along --axis")
    parser.add_argument("--axis", choices=("x", "y", "z"), default="z")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--config", default="/root/ros2_ws/src/demo_1f/config/handover.yaml")
    args = parser.parse_args()
    if abs(args.delta) > 0.05:
        sys.exit("delta above 5 cm; regenerate with generate_cup_handover_targets.py instead")

    with open(args.config) as f:
        sequences = yaml.safe_load(f)["handover_demo"]["ros__parameters"]["motion_sequences"]
    ready = sequences["cup_left_to_right"]["cup_ready"]
    insert = sequences["cup_left_to_right_continuous"]["cup_insert_joint"]
    if ready["left_target"] != insert["left_target"]:
        sys.exit("cup_ready and cup_insert_joint left_target differ")
    left = ready["left_target"]
    index = "xyz".index(args.axis)

    rclpy.init()
    node = Checker()
    try:
        new = {}
        if args.arm == "right":
            new["cup_ready right_target"], ready_pose, ready_state = shift(
                node, "right", ready["right_target"], left, args.delta, args.axis)
            new["cup_insert_joint right_target"], insert_pose, _ = shift(
                node, "right", insert["right_target"], left, args.delta, args.axis)
            status, _ = node.line("right", ready_pose, insert_pose, ready_state)
            print(f"ready -> insert straight-line IK/collision walk: {status}")
            if status != "OK":
                sys.exit("not writing targets")
            changed = (("cup_left_to_right_grasp", "cup_insert"),)
        else:
            values, pose, _ = shift(node, "left", left, insert["right_target"], args.delta, args.axis)
            if not check_left(node, sequences, values, pose, ready["right_target"],
                              insert["right_target"], args.delta, args.axis):
                sys.exit("not writing targets")
            new["left_target (cup_ready and cup_insert_joint)"] = values
            changed = (("cup_left_to_right_release", "cup_retreat"),
                       ("cup_right_to_left_grasp", "cup_insert"))
        for seq, step in changed:
            value = sequences[seq][step]["target"][index]
            print(f"{seq} {step} {args.axis}: {value} -> {round(value + args.delta, 6)}")
        print("\n# paste")
        for name, values in new.items():
            print(f"{name}:")
            for v in values:
                print(f"  - {v}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

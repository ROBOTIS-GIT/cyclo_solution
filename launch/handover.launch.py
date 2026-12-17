"""Demo only; hardware bringup remains in its existing container."""

from pathlib import Path
from typing import List
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from rclpy.utilities import remove_ros_args


def pour_fixed_parameters(context):
    path = Path(LaunchConfiguration("pour_fixed_config").perform(context))
    try:
        base = path.suffix == ".mcap"
        data = None if base else yaml.safe_load(path.read_text(encoding="utf-8"))
        if base or (isinstance(data, dict) and ("profile" in data or "trajectory" in data)):
            from pour_mcap import read_base, read_motion, read_profile

            fixed = read_base(path) if base else read_motion(*read_profile(path))
            # Preserve quoted settings and timestamps as strings through launch_ros.
            parameters = {}
            for key, value in fixed.items():
                if key in ("enabled", "speed_scale", "basket_tolerance", "load_error"):
                    raise ValueError(f"Unexpected control in MCAP: {key}")
                if isinstance(value, str):
                    value = ParameterValue(value, value_type=str)
                elif isinstance(value, list) and value and isinstance(value[0], str):
                    value = ParameterValue(value, value_type=List[str])
                parameters[f"pour_fixed.{key}"] = value
            return parameters
        if not isinstance(data, dict) or list(data) not in (["handover_demo"], ["/handover_demo"]):
            raise ValueError("expected one handover_demo parameter block")
        node = next(iter(data.values()))
        if not isinstance(node, dict) or list(node) != ["ros__parameters"]:
            raise ValueError("expected a ros__parameters mapping")
        parameters = node["ros__parameters"]
        controls = {"pour_fixed.enabled", "pour_fixed.speed_scale", "pour_fixed.basket_tolerance",
                    "pour_fixed.load_error"}
        if not isinstance(parameters, dict) or any(
                not isinstance(name, str) or not name.startswith("pour_fixed.") or name in controls
                for name in parameters):
            raise ValueError("expected flat pour_fixed trajectory parameters")
        # Check with the ROS argument parser before passing the original parameter file to the node.
        remove_ros_args(["handover_demo_node", "--ros-args", "--params-file", str(path)])
        return str(path)
    except (ImportError, OSError, ValueError, RuntimeError, TypeError, KeyError, yaml.YAMLError) as error:
        return {"pour_fixed.load_error": ParameterValue(
            f"{path}: {' '.join(str(error).splitlines())}", value_type=str)}


def demo_node(context):
    package = Path(get_package_share_directory("demo_1f"))
    model = Path(LaunchConfiguration("description_file").perform(context))
    description = model.read_text()
    robot = ET.fromstring(description)
    frames = []
    for side in ('l', 'r'):
        joint = robot.find(f"joint[@name='gripper_{side}_tcp_joint']")
        if joint is None:
            raise ValueError('description_file must include the demo extended-gripper TCPs')
        xyz = joint.find('origin').get('xyz').split()
        frames.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'demo_gripper_{side}_tcp',
            arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                       '--frame-id', joint.find('parent').get('link'),
                       '--child-frame-id', joint.find('child').get('link')],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]))
    return [
        *frames,
        Node(
            package="demo_1f",
            executable="handover_demo_node",
            name="handover_demo",
            output="screen",
            remappings=[("/perception/cup", LaunchConfiguration("cup_topic"))],
            parameters=[
                LaunchConfiguration("config"),
                LaunchConfiguration("demo_config"),
                LaunchConfiguration("approach_config"),
                LaunchConfiguration("pick_config"),
                LaunchConfiguration("speeds_config"),
                pour_fixed_parameters(context),
                {
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "robot_description": description,
                    "robot_description_semantic": (
                        package / "config/sg2_handover.srdf"
                    ).read_text(),
                    "robot_description_planning": yaml.safe_load(
                        (package / "config/sg2_joint_limits.yaml").read_text()
                    ),
                },
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("demo_1f"), "config", "handover.yaml"]
                ),
            ),
            DeclareLaunchArgument(
                "approach_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("demo_1f"), "config", "approach.yaml"]
                ),
            ),
            DeclareLaunchArgument(
                "pick_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("demo_1f"), "config", "pick.yaml"]
                ),
            ),
            DeclareLaunchArgument(
                "speeds_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("demo_1f"), "config", "speeds.yaml"]
                ),
            ),
            DeclareLaunchArgument("demo_config", default_value=PathJoinSubstitution(
                [FindPackageShare("demo_1f"), "config", "demo.yaml"])),
            DeclareLaunchArgument("pour_fixed_config", default_value=PathJoinSubstitution(
                [FindPackageShare("demo_1f"), "config", "pour_fixed_shake.yaml"])),
            DeclareLaunchArgument("cup_topic", default_value="/perception/cup"),
            DeclareLaunchArgument("start_moveit", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "description_file",
                default_value=str(
                    Path(get_package_share_directory("demo_1f"))
                    / "urdf/sg2_extended_grippers.urdf"
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("demo_1f"), "launch", "sg2_moveit.launch.py"]
                    )
                ),
                condition=IfCondition(LaunchConfiguration("start_moveit")),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "description_file": LaunchConfiguration("description_file"),
                }.items(),
            ),
            OpaqueFunction(function=demo_node),
        ]
    )

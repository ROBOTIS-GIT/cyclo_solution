"""Wrist cup perception + browser viewer only; no MoveIt or motion action servers."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    profile = yaml.safe_load(Path(arg("profiles")).read_text())["head"]
    port = int(arg("port") or profile["port"])
    if not 1 <= port <= 65535:
        raise ValueError("port must be between 1 and 65535")
    depth_head_topic = arg("depth_topic") or profile["depth_topic"]
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return [
        Node(
            package="demo_1f",
            executable="wrist_perception.py",
            name="wrist_cup_right",
            output="screen",
            parameters=[
                {
                    "arm": "right",
                    "use_sim_time": use_sim_time,
                    "inner_radius": float(arg("inner_radius")),
                }
            ],
            remappings=[
                ("/wrist_cup/image", "/wrist_cup_right/image"),
                ("/wrist_cup/status", "/wrist_cup_right/status"),
            ],
        ),
        Node(
            package="demo_1f",
            executable="wrist_perception.py",
            name="wrist_cup",
            output="screen",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "inner_radius": float(arg("inner_radius")),
                }
            ],
        ),
        Node(
            package="demo_1f",
            executable="wrist_cup_init.py",
            name="wrist_cup_init",
            output="screen",
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "inner_radius": float(arg("inner_radius")),
                    "table_z": float(arg("table_z")),
                }
            ],
        ),
        Node(
            package="demo_1f",
            executable="wrist_cup_check.py",
            name="wrist_cup_check",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        Node(
            package="demo_1f",
            executable="wrist_basket_init.py",
            name="wrist_basket_init",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        Node(
            package="demo_1f",
            executable="wrist_table_init.py",
            name="wrist_table_init",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        ),
        Node(
            package="demo_1f",
            executable="perception_viewer.py",
            name="perception_viewer_head",
            output="screen",
            parameters=[
                {
                    "depth_head_topic": depth_head_topic,
                    "left_exclude_rect": yaml.safe_load(arg("left_exclude_rect")),
                    "host": arg("host"),
                    "port": port,
                    "use_sim_time": use_sim_time,
                }
            ],
        ),
    ]


def generate_launch_description():
    defaults = {
        "profiles": str(
            Path(get_package_share_directory("demo_1f")) / "config/perception_test.yaml"
        ),
        "depth_topic": "",
        "inner_radius": "0.0375",
        "table_z": "0.725",
        "left_exclude_rect": "[0.0, 0.32, 0.23, 0.72]",
        "host": "127.0.0.1",
        "port": "",
        "use_sim_time": "false",
    }
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()]
        # OpenBLAS threads on busy cores: wrist_cup_init 150% -> 42% CPU at idle; same results
        + [SetEnvironmentVariable("OPENBLAS_NUM_THREADS", "1"), OpaqueFunction(function=nodes)]
    )

"""One launch for the demo. Only /run_demo requests move the robot."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package = Path(get_package_share_directory('demo_1f'))

    def include(name, arguments=None, condition=None):
        options = {'launch_arguments': (arguments or {}).items()}
        if condition is not None:
            options['condition'] = condition
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package / 'launch' / name)), **options)

    return LaunchDescription([
        DeclareLaunchArgument('pick_python', default_value='/opt/demo-pick-venv/bin/python3'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('start_moveit', default_value='true'),
        DeclareLaunchArgument('start_cup_perception', default_value='true'),
        DeclareLaunchArgument('start_dynamixel_pick', default_value='true'),
        DeclareLaunchArgument('speeds_config', default_value=str(package / 'config/speeds.yaml')),
        DeclareLaunchArgument('pour_fixed_config', default_value=str(package / 'config/pour_fixed_trajectory.yaml')),
        DeclareLaunchArgument('cup_topic', default_value='/perception_test_head/cup'),
        # Head cup node is unused: the approach takes the cup from the left wrist (wrist_left_init).
        DeclareLaunchArgument('start_head_perception', default_value='false'),
        DeclareLaunchArgument('viewer_host', default_value='0.0.0.0'),
        # Appends every d/l run's step and pick times to /root/demo_runs (subscribe-only).
        DeclareLaunchArgument('log_runs', default_value='true'),
        DeclareLaunchArgument('runs_dir', default_value='/root/demo_runs'),
        include('handover.launch.py', {
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'start_moveit': LaunchConfiguration('start_moveit'),
            'speeds_config': LaunchConfiguration('speeds_config'),
            'pour_fixed_config': LaunchConfiguration('pour_fixed_config'),
            'cup_topic': LaunchConfiguration('cup_topic')}),
        include('perception_test.launch.py', {
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'host': LaunchConfiguration('viewer_host'),
            'head_perception': LaunchConfiguration('start_head_perception')},
            IfCondition(LaunchConfiguration('start_cup_perception'))),
        Node(package='demo_1f', executable='demo_run_logger.py', name='demo_run_logger',
             output='log', parameters=[{'out_dir': LaunchConfiguration('runs_dir')}],
             condition=IfCondition(LaunchConfiguration('log_runs'))),
        include('dynamixel_pick.launch.py', {'pick_python': LaunchConfiguration('pick_python')}, condition=IfCondition(LaunchConfiguration('start_dynamixel_pick'))),
    ])

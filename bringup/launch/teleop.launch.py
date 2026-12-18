"""Launch CHR pose IK and keyboard input in a dedicated terminal."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
    ThisLaunchFileDir,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch DLS-IK simulation and keyboard input in a new terminal."""
    render = LaunchConfiguration('render')
    record = LaunchConfiguration('record')
    bag_directory = LaunchConfiguration('bag_directory')
    return LaunchDescription([
        DeclareLaunchArgument(
            'flexible_mount', default_value='true', choices=['true', 'false'],
            description='Allow passive roll and pitch at the arm attachment'),
        DeclareLaunchArgument(
            'motor_lag', default_value='true', choices=['true', 'false'],
            description='Apply first-order rotor speed dynamics'),
        DeclareLaunchArgument(
            'state_source', default_value='ekf', choices=['ekf', 'ground_truth'],
            description='Base feedback for /chr/state'),
        DeclareLaunchArgument(
            'render', default_value='true',
            description='Open the passive MuJoCo viewer'),
        DeclareLaunchArgument(
            'record', default_value='true',
            description='Automatically record the maintained CHR topic set'),
        DeclareLaunchArgument(
            'bag_directory',
            default_value=PathJoinSubstitution([
                EnvironmentVariable('HOME'), 'Desktop', 'chr_sim_ws', 'src',
                'data_logging', 'bags']),
            description='Directory that receives timestamped CHR bags'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    ThisLaunchFileDir(), 'simulation.launch.py'])),
            launch_arguments={
                'planner_mode': 'dls_ik',
                'state_source': LaunchConfiguration('state_source'),
                'flexible_mount': LaunchConfiguration('flexible_mount'),
                'motor_lag': LaunchConfiguration('motor_lag'),
                'render': render,
                'record': record,
                'bag_directory': bag_directory,
            }.items()),
        Node(
            package='chr_commander', executable='keyboard_commander',
            parameters=[PathJoinSubstitution([
                FindPackageShare('chr_commander'), 'config',
                'commander.yaml'])],
            prefix='gnome-terminal --wait --',
            output='screen')
    ])

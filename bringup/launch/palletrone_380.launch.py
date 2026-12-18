"""Flight-only closed loop for the upright XL430 Palletrone 380."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    model = Path(arg('model_dir')).expanduser().resolve()
    if not (model / 'scene.xml').is_file() or not (model / 'cine77_bench.csv').is_file():
        raise RuntimeError(f'Cannot find the XL430 scene or thrust table under {model}')

    def config(package, filename):
        return str(Path(get_package_share_directory(package)) / 'config' / filename)

    def flag(name):
        return ParameterValue(LaunchConfiguration(name), value_type=bool)

    flight = 'palletrone_flight_controller'
    settings = [config(flight, flight + '.yaml'), config(flight, 'palletrone_380.yaml')]
    if arg('boom') == 'true':
        settings.append(config(flight, 'palletrone_380_boom.yaml'))
    if arg('dob') != 'config':
        settings.append({'dob_enabled': arg('dob') == 'true'})
    ref_args = ['--reference-only'] + (['--boom'] if arg('boom') == 'true' else [])
    nodes = [
        Node(package='chr_mujoco', executable='simulator_node', name='chr_mujoco',
             parameters=[config('chr_mujoco', 'simulator.yaml'), {
                 'palletrone_380_directory': str(model),
                 'boom': flag('boom'),
                 'grid_m': ParameterValue(LaunchConfiguration('grid_m'), value_type=float),
                 'state_source': arg('state_source'), 'render': flag('render'),
                 'motor_lag': flag('motor_lag')}], output='screen'),
        Node(package=flight, executable=flight + '_node', parameters=settings, output='screen'),
        Node(package='bringup', executable='palletrone_380', arguments=ref_args,
             condition=UnlessCondition(LaunchConfiguration('external_reference')), output='screen'),
    ]
    if IfCondition(LaunchConfiguration('record')).evaluate(context):
        bags = Path(arg('bag_directory')).expanduser().resolve()
        bags.mkdir(parents=True, exist_ok=True)
        topics = ['/chr/state', '/chr/ground_truth', '/chr/imu/raw', '/chr/imu/combined',
                  '/chr/imu/filtered', '/chr/rtk/fix', '/chr/reference',
                  '/chr/target/base_pose', '/chr/actuator/palletrone', '/chr/diagnostics/flight']
        if arg('boom') == 'true':
            topics.extend(['/chr/xm430/target_deg', '/chr/xm430/state'])
        nodes.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', *topics],
                                    cwd=str(bags), output='screen'))
    return nodes


def generate_launch_description():
    bools = ['true', 'false']
    model_dir = Path(get_package_share_directory('chr_description')) / 'mujoco' / 'palletrone_380'
    return LaunchDescription([
        DeclareLaunchArgument('model_dir', default_value=str(model_dir)),
        DeclareLaunchArgument('boom', default_value='false', choices=bools,
                              description='Mount the independently commanded XM430 boom'),
        DeclareLaunchArgument('grid_m', default_value='0.20',
                              description='Floor grid spacing in metres, 0 for original floor'),
        DeclareLaunchArgument('render', default_value='true', choices=bools),
        DeclareLaunchArgument('state_source', default_value='ekf', choices=['ekf', 'ground_truth']),
        DeclareLaunchArgument('motor_lag', default_value='true', choices=bools),
        DeclareLaunchArgument('dob', default_value='config', choices=['config', *bools]),
        DeclareLaunchArgument('external_reference', default_value='false', choices=bools,
                              description='Supply /chr/reference from a separate publisher'),
        DeclareLaunchArgument('record', default_value='false', choices=bools),
        DeclareLaunchArgument('bag_directory', default_value=str(Path.cwd() / 'bags')),
        OpaqueFunction(function=start),
    ])

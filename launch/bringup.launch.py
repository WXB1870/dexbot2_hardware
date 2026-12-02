"""Start the Dexbot-2 adapter and record its state in the same namespace."""
import json
from pathlib import Path
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from bindu_runtime.robot_setup import resolve_file


def start_nodes(context):
    robot = Path(LaunchConfiguration('robot_config').perform(context)).expanduser().resolve()
    namespace = LaunchConfiguration('namespace')
    run_id = ParameterValue(LaunchConfiguration('run_id'), value_type=str)
    params_file = LaunchConfiguration('params_file').perform(context)
    parameters = [params_file] if params_file else []
    parameters.append({'robot_config': str(robot), 'run_id': run_id})
    adapter = Node(package='dexbot2_hardware', executable='dexbot2_real', namespace=namespace,
                   parameters=parameters, output='screen')
    mode = LaunchConfiguration('recording_mode').perform(context)
    if mode == 'off':
        return [adapter]
    profile = resolve_file(json.loads(robot.read_text())['profile'], robot)
    recorder = Node(package='bindu_runtime', executable='recorder', namespace=namespace,
                    parameters=[{'runtime_mode': 'real', 'device_backend': 'dexbot2',
                                 'profile': str(profile), 'run_id': run_id, 'recording_mode': mode,
                                 'output': ParameterValue(LaunchConfiguration('output'), value_type=str)}],
                    output='screen')
    return [recorder, adapter]


def generate_launch_description():
    share = Path(get_package_share_directory('dexbot2_hardware'))
    return LaunchDescription([
        DeclareLaunchArgument('robot_config', default_value=str(share / 'config/robot_wheel_gen2.json')),
        DeclareLaunchArgument('params_file', default_value='', description='ROS parameter file for dexbot2_real'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('run_id', default_value=uuid4().hex),
        DeclareLaunchArgument('output', default_value=str(Path.home() / 'dexbot2-runs')),
        DeclareLaunchArgument('recording_mode', default_value='normal', choices=['normal', 'compact', 'off']),
        OpaqueFunction(function=start_nodes),
    ])

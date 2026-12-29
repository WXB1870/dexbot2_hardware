"""Start the Dexbot-2 adapter with optional VR input and recording."""
import json
import sys
from pathlib import Path
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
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
    nodes = [adapter]
    mode = LaunchConfiguration('recording_mode').perform(context)
    vr_enabled = LaunchConfiguration('vr_enabled').perform(context) == 'true'
    if mode == 'off' and not vr_enabled:
        return nodes
    profile = resolve_file(json.loads(robot.read_text())['profile'], robot)
    common = {'runtime_mode': 'real', 'profile': str(profile), 'run_id': run_id}
    if vr_enabled:
        vr = {key: ParameterValue(LaunchConfiguration('vr_' + key), value_type=str)
              for key in ('host', 'cert_file', 'key_file')}
        vr['port'] = ParameterValue(LaunchConfiguration('vr_port'), value_type=int)
        nodes.append(Node(package='bindu_runtime', executable='vr_input', namespace=namespace,
                          parameters=[{**common, **vr, 'input_timing_enabled': True, 'side': 'both', 'mapping': 'whole_body_v1'}], output='screen'))
    if mode != 'off':
        nodes.insert(0, Node(package='bindu_runtime', executable='recorder', namespace=namespace,
                             parameters=[{**common, 'device_backend': 'dexbot2', 'recording_mode': mode,
                                          'feedback_topic': '/robot/feedback',
                                          'feedback_type': 'soem_shm_control/msg/RobotFeedback',
                                          'output': ParameterValue(LaunchConfiguration('output'), value_type=str)}],
                             output='screen'))
        if vr_enabled:
            # Health-only observer. No control dependency or restart handler.
            nodes.append(ExecuteProcess(name='v18_input_gaps', output='log',
                cmd=[sys.executable, '-B', str(Path(__file__).with_name('input_gaps.py')),
                     LaunchConfiguration('run_id'), namespace]))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('dexbot2_hardware'))
    return LaunchDescription([
        DeclareLaunchArgument('robot_config', default_value=str(share / 'config/robot_wheel_gen2.json')),
        DeclareLaunchArgument('params_file', default_value='', description='ROS parameter file for dexbot2_real'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('run_id', default_value=uuid4().hex),
        DeclareLaunchArgument('output', default_value=str(Path.home() / 'dexbot2-runs')),
        DeclareLaunchArgument('recording_mode', default_value='normal', choices=['normal', 'compact', 'off']),
        DeclareLaunchArgument('vr_enabled', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('vr_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('vr_port', default_value='8012'),
        DeclareLaunchArgument('vr_cert_file', default_value=''),
        DeclareLaunchArgument('vr_key_file', default_value=''),
        OpaqueFunction(function=start_nodes),
    ])

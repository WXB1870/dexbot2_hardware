"""Preview Dexbot-2 dual-arm teleoperation in RViz using only simulated joints."""
import json
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_nodes(context):
    share = Path(get_package_share_directory('dexbot2_hardware'))
    model = ElementTree.parse(share / 'urdf/dexbot2/dexbot-2.urdf')
    for mesh in model.iter('mesh'):
        mesh.attrib['filename'] = 'package://dexbot2_hardware/urdf/dexbot2/' + mesh.attrib['filename']
    description = ElementTree.tostring(model.getroot(), encoding='unicode')
    namespace = 'dexbot2_vrview'
    nodes = [
        Node(package='dexbot2_hardware', executable='dexbot2_rviz_teleop',
             namespace=namespace, output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace, parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
             output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'config/rviz_teleop.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz_enabled')), output='screen'),
    ]
    if LaunchConfiguration('vr_enabled').perform(context) == 'true':
        robot = json.loads((share / 'config/robot_wheel_gen2.json').read_text())
        vr = {key: ParameterValue(LaunchConfiguration('vr_' + key), value_type=str)
              for key in ('host', 'cert_file', 'key_file')}
        vr['port'] = ParameterValue(LaunchConfiguration('vr_port'), value_type=int)
        nodes.append(Node(package='bindu_runtime', executable='vr_input', namespace=namespace,
                          parameters=[{**vr, 'runtime_mode': 'simulation', 'side': 'both',
                                       'profile': str(share / 'config' / robot['profile'])}], output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz_enabled', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('vr_enabled', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('vr_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('vr_port', default_value='8012'),
        DeclareLaunchArgument('vr_cert_file', default_value=''),
        DeclareLaunchArgument('vr_key_file', default_value=''),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        OpaqueFunction(function=start_nodes),
    ])

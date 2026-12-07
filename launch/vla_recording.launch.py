"""Run the Dexbot-2 VLA camera and recorder without a control node."""
from pathlib import Path
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('dexbot2_hardware')) / 'config'
    vla_config = Path(__file__).resolve().parent.parent / 'config' / 'vla_dexbot2.json'
    return LaunchDescription([
        DeclareLaunchArgument('output', default_value=str(Path.home() / 'dexbot2-vla-runs')),
        Node(package='v4l2_camera', executable='v4l2_camera_node', namespace='dexbot2_vla_camera',
             name='d435i_color', output='screen', parameters=[{
                 'video_device': '/dev/v4l/by-path/platform-3610000.usb-usb-0:3.4.4.3:1.3-video-index0',
                 'camera_frame_id': 'dexbot2_d435i_color',
                 'pixel_format': 'YUYV', 'image_size': [640, 480],
             }]),
        Node(package='bindu_runtime', executable='recorder', namespace='dexbot2_vla', output='screen',
             parameters=[{
                 'profile': str(config / 'profile_dexbot2.json'), 'run_id': uuid4().hex,
                 'runtime_mode': 'real', 'device_backend': 'dexbot2', 'recording_mode': 'normal',
                 'output': ParameterValue(LaunchConfiguration('output'), value_type=str),
                 'vla_config': str(vla_config), 'feedback_topic': '/robot/feedback',
                 'feedback_type': 'soem_shm_control/msg/RobotFeedback',
                 'feedback_mapping': str(config / 'position_mapping_dexbot2.json'),
             }], remappings=[(topic, '/' + topic) for topic in (
                 'execution/state', 'execution/accepted', 'events', 'perception/observations', 'teleop/vr/input',
             )]),
    ])

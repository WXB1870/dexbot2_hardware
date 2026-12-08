"""Run the dual-arm solver against an in-memory joint state for RViz."""
from dataclasses import replace
import json
import time
from types import SimpleNamespace
from xml.etree import ElementTree

from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from bindu_contracts.resources import package_share
from bindu_interfaces.msg import VRInput
from bindu_runtime.common import spin
from bindu_runtime.robot_setup import RobotSetup

from .outlet import Dexbot2Execution, Dexbot2Node
from .teleop import SelfCollision


class KinematicViewer(Node):
    runtime_mode = 'simulation'

    # Share input decoding and session handling with the outlet without creating its device I/O.
    _on_frame = Dexbot2Node._on_frame
    _ready = Dexbot2Node._ready
    _begin_source = Dexbot2Node._begin_source
    _advance_source = Dexbot2Node._advance_source

    def __init__(self):
        super().__init__('kinematic_viewer')
        share = package_share('dexbot2_hardware')
        robot = RobotSetup.load(share / 'config/robot_wheel_gen2.json')
        model = ElementTree.parse(share / 'urdf/dexbot2/dexbot-2.urdf')
        self.display_joints = [joint.attrib['name'] for joint in model.iter('joint')
                               if joint.attrib['type'] != 'fixed' and joint.find('mimic') is None]
        config = json.loads(robot.tool_config.read_text())
        profile = robot.profile
        self.positions = dict.fromkeys((*self.display_joints, *profile.limits), 0.)
        self.positions.update(xiaotui_joint=.2, datui_joint=-.4, qugan_joint=.2)
        self.positions.update(config['posture_reference'])
        arm_joints = (*profile.groups['left_arm'], *profile.groups['right_arm'])
        # Use the per-joint speed limits of the kinematic preview.
        profile = replace(profile, max_speed=min(profile.speed(name) for name in arm_joints),
                          max_tick_gap=config['input_max_age'])
        self.robot = replace(robot, profile=profile)
        self.execution = Dexbot2Execution(profile, self._apply_reference)
        self.requested = 'teleop'
        self.teleop = None
        self.frames = {}
        self.reason = 'Waiting for both controllers'
        self.latched = False
        self.applied = 0
        self.last_state = 0.
        self.joints = self.create_publisher(JointState, 'joint_states', 3)
        self.state = self.create_publisher(String, 'state', 5)
        self.create_subscription(VRInput, 'teleop/vr/input', self._on_frame, 5)
        self.create_timer(profile.control_period, self._tick)

    def _apply_reference(self, reference):
        self.positions.update(reference)
        self.applied += 1

    def _teleop_stop(self, reason, now):
        self.latched |= self.teleop.collision_latched
        self._end_session(reason)

    def _end_session(self, reason):
        self.execution.end()
        if self.reason != reason:
            self.get_logger().info(reason)
        self.reason = reason

    def _tick(self):
        stamp = self.get_clock().now()
        now, monotonic_now = stamp.nanoseconds * 1e-9, time.monotonic()
        try:
            if not self.latched:
                feedback = SimpleNamespace(stamp=now, positions=self.positions.copy())
                if self.execution.mode == 'teleop':
                    self._advance_source(feedback, now, monotonic_now)
                elif self._ready(now, feedback):
                    self._begin_source(self.positions, now, monotonic_now)
                    self.reason = 'Waiting for grips'
        except (ValueError, RuntimeError, OSError) as exc:
            self.latched |= isinstance(exc, SelfCollision)
            self._end_session(str(exc))

        joints = JointState(name=self.display_joints,
                            position=[self.positions[name] for name in self.display_joints])
        joints.header.stamp = stamp.to_msg()
        self.joints.publish(joints)
        if monotonic_now - self.last_state >= .2:
            self.last_state = monotonic_now
            mask = self.teleop.session.active_mask if self.execution.mode == 'teleop' else 0
            arms = [side for bit, side in ((1, 'left'), (2, 'right')) if mask & bit]
            self.state.publish(String(data=json.dumps(dict(
                phase='latched' if self.latched else self.execution.mode or 'waiting',
                applied=self.applied, have_frames=sorted(self.frames), active_arms=arms,
                reason=self.reason, teleop=self.teleop.status if self.teleop is not None else {}))))

    def destroy_node(self):
        if self.teleop is not None:
            self.teleop.close()
        return super().destroy_node()


def main():
    spin(KinematicViewer, threaded=False)

"""Dexbot-2 sources reuse Bindu VR/IK and the existing OCS2 stdio bridge."""
from copy import deepcopy
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
import os
import subprocess
import time
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import xml.etree.ElementTree as ET


class Dexbot2Teleop:
    def __init__(self, configs):
        from bindu_kinematics.worker import KinematicsWorker
        self.configs = configs
        self.workers = {side: KinematicsWorker(cfg['kinematics']) for side, cfg in configs.items()}
        self.frames = {}
        self.reset()

    def reset(self):
        from bindu_teleoperation.session import TeleopSession
        self.sessions = {side: TeleopSession(cfg, cfg['kinematics']['joint_names'])
                         for side, cfg in self.configs.items()}
        self.hold = {}
        self.pending = {}

    def ready(self, now):
        for worker in self.workers.values():
            worker.poll()
        return all(worker.ready and side in self.frames and
                   0 <= now - self.frames[side].stamp <= self.configs[side]['input_max_age']
                   for side, worker in self.workers.items())

    def tick(self, execution, feedback, now, monotonic_now):
        target, stamps, deadlines = {}, [], []
        result_until = math.inf
        timing = execution.profile.stream_timing
        for side, session in self.sessions.items():
            frame = self.frames[side]
            result = self.workers[side].poll()
            if frame.stamp <= execution.started_at:
                continue
            session.ingest(frame, now)
            session.check(now)
            positions = {**feedback.positions, **execution.reference}
            if session.mode == 'idle':
                self.pending.pop(side, None)
                deadline = frame.stamp + session.cfg['input_max_age']
                if timing:
                    origin = min(frame.stamp, feedback.measured_at)
                    if not execution.started_at < feedback.measured_at <= now < origin + timing.result_window:
                        continue
                    result_until = min(result_until, origin + timing.result_window)
                    deadline = min(deadline, origin + timing.command_ttl)
                if side not in self.hold:
                    self.hold[side] = {name: positions[name] for name in session.names}
                target.update(self.hold[side])
                stamps.append(frame.stamp)
                deadlines.append(deadline)
                continue

            self.hold.pop(side, None)
            if result is not None and session.accept_result(result, now):
                request = result.request
                context = sorted(session.cfg['kinematics']['locked_joints'])
                if any(abs(positions[name] - value) > .01 for name, value in zip(context, request.context)
                       if name not in execution.arm_names):
                    raise ValueError('DEXBOT2_IK_CONTEXT_CHANGED')
                self.pending[side] = (dict(zip(request.names, map(float, result.positions))), request)
            worker = self.workers[side]
            if (side not in self.pending and not worker.busy and
                    (not timing or feedback.measured_at > execution.started_at)):
                request = session.request(positions, feedback.measured_at, now)
                if request is not None:
                    worker.submit(request)
            if side in self.pending:
                arm, request = self.pending[side]
                if (request.generation != session.generation or
                        (request.result_valid_until is not None and now >= request.result_valid_until)):
                    del self.pending[side]
                    continue
                if request.result_valid_until is not None:
                    result_until = min(result_until, request.result_valid_until)
                target.update(arm)
                stamps.append(request.stamp)
                deadlines.append(min(request.expires, frame.stamp + session.cfg['input_max_age']))

        if len(stamps) == len(self.sessions):
            now = execution.admission_time(now)
            if now < result_until and execution.submit_teleop(
                    execution.active_epoch, target, max(stamps), min(deadlines), now, monotonic_now):
                self.pending.clear()

    def close(self):
        for worker in self.workers.values():
            worker.close()


RIGHT_WRIST_FRAME = 'right_hand'


def measured_wrist(model, data, positions):
    import numpy as np
    import pinocchio as pin

    q = np.zeros(model.nq)
    for name, value in positions.items():
        q[model.joints[model.getJointId(name)].idx_q] = value
    pin.framesForwardKinematics(model, data, q)
    return data.oMf[model.getFrameId(RIGHT_WRIST_FRAME)]


@dataclass(frozen=True)
class Dexbot2MpcReference:
    stamp: float
    points: tuple
    planar: tuple = ()

    @property
    def expires(self):
        return self.stamp + self.points[-1][0]

    @classmethod
    def from_trajectory(cls, stamp, msg, reference_frame, *, planar_frame=None):
        names = (RIGHT_WRIST_FRAME,) if planar_frame is None else (RIGHT_WRIST_FRAME, planar_frame)
        if msg.header.frame_id != reference_frame or tuple(msg.joint_names) != names:
            raise ValueError('DEXBOT2_MPC_REFERENCE_FRAME')
        if len(msg.points) < 2:
            raise ValueError('DEXBOT2_MPC_REFERENCE_POINTS')
        points, planar = [], []
        for point in msg.points:
            offset = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
            if len(point.transforms) != len(names) or offset < 0 or (points and offset <= points[-1][0]):
                raise ValueError('DEXBOT2_MPC_REFERENCE_POINTS')
            transform = point.transforms[0]
            xyz = transform.translation.x, transform.translation.y, transform.translation.z
            quat = transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w
            length = math.hypot(*quat)
            if not length or not all(map(math.isfinite, (*xyz, length))):
                raise ValueError('DEXBOT2_MPC_REFERENCE_POSE')
            points.append((offset, *xyz, *(v / length for v in quat)))
            if planar_frame is not None:
                if len(point.velocities) != 2:
                    raise ValueError('DEXBOT2_MPC_PLANAR_REFERENCE')
                transform, speed = point.transforms[1], point.velocities[1]
                p, q = transform.translation, transform.rotation
                norm = math.hypot(q.z, q.w)
                v, w = speed.linear.x, speed.angular.z
                if (not norm or not all(map(math.isfinite, (p.x, p.y, norm, v, w))) or
                        any((p.z, q.x, q.y, speed.linear.y, speed.linear.z, speed.angular.x, speed.angular.y))):
                    raise ValueError('DEXBOT2_MPC_PLANAR_REFERENCE')
                yaw = math.remainder(2. * math.atan2(q.z, q.w), math.tau)
                if planar:
                    previous = planar[-1][2]
                    yaw = previous + math.remainder(yaw - previous, math.tau)
                planar.append((p.x, p.y, yaw, v, w))
        return cls(stamp, tuple(points), tuple(planar))

    def solver_rows(self, origin, anchor=None, *, base_yaw=None):
        shift = self.stamp - origin
        rows = [(shift + point[0], *point[1:]) for point in self.points]
        if self.planar:
            yaw = self.planar[0][2]
            offset = base_yaw + math.remainder(yaw - base_yaw, math.tau) - yaw
            rows = [(*row, x, y, yaw + offset, v, w)
                    for row, (x, y, yaw, v, w) in zip(rows, self.planar)]
        if anchor is not None:
            rows = [(0., *anchor), *(row for row in rows if row[0] > 0)]
        continuous = []
        for row in rows:
            if continuous and sum(a*b for a, b in zip(continuous[-1][4:8], row[4:8])) < 0:
                row = (*row[:4], *(-v for v in row[4:8]), *row[8:])
            continuous.append(row)
        return tuple(continuous)


def gated_motion_rows(rows, posture, gates, weight):
    rates = (0.,) * len(posture)
    return tuple((*row[:-2], *posture, gate, weight, *row[-2:], *rates)
                 for row, gate in zip(rows, gates))


@dataclass(frozen=True)
class _PendingSolve:
    observed: float
    result_until: float
    command_until: float
    solve_until_mono: float
    reference_stamp: float | None
    lease: object


class Dexbot2Mpc:
    """One outstanding OCS2 solve using measured q and a Cartesian horizon."""

    def __init__(self, command, command_joints, model_joints, *, context=None, reference=None, anchor=None,
                 compliance=None, tracer=None, coupled_calf=False, nominal_base=False, gated_motion=None):
        self.tracer = tracer
        self.reference = reference
        self.compliance = compliance
        self.gated_motion = gated_motion
        self.anchor = anchor
        self.first_reference = None
        self.submitted_reference = None
        self.applied_reference = None
        self.command_joints = tuple(command_joints)
        self.solve_joints = frozenset(command_joints) | ({'xiaotui_joint'} if coupled_calf else set())
        self.model_joints = frozenset(model_joints)
        self.context = dict.fromkeys(self.model_joints - self.solve_joints, 0.) if context is None else context
        self.workdir = None
        args = list(command)
        if coupled_calf:
            args.extend(('--velocity-coupling', 'datui_joint', 'xiaotui_joint', '-.5'))
        if reference is not None:
            args.append('--reference-updates')
        if nominal_base:
            args.append('--gated' if gated_motion is not None else '--base-reference')
        self.process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        os.set_blocking(self.process.stdin.fileno(), False)
        # Capture pipe arrival separately from the 50 Hz control poll.
        self.reader = ThreadPoolExecutor(max_workers=1, thread_name_prefix='dexbot2-mpc-reply')
        self.next_reply = self.reader.submit(self._receive)
        self.unsent = b''
        self.names = ()
        self.pending = None
        self.last_requested = 0.
        self.warmup = None

    @classmethod
    def warm_model(cls, urdf):
        import pinocchio as pin

        model = pin.buildModelFromUrdf(str(urdf))
        return ET.parse(urdf), model, model.createData()

    @classmethod
    def from_measured(cls, bridge, task, robot, measured, displacement, *, reference=None, compliance=None,
                      tracer=None, base=None, waist=False, nominal_base=False, anchor_positions=None,
                      model_cache=None):
        import numpy as np
        import pinocchio as pin

        gated_motion = getattr(compliance, 'motion_reference', None)
        joints = tuple(robot.profile.groups['left_arm']) + tuple(robot.profile.groups['right_arm'])
        passive = ()
        if waist:
            joints += tuple(robot.profile.groups['waist'])
            passive = ('xiaotui_joint',)
        anchor_positions = measured if anchor_positions is None else anchor_positions
        context = {name: measured[name] for name in robot.context_joints if name not in joints + passive}
        template, model, state = cls.warm_model(robot.urdf) if model_cache is None else model_cache
        tree = deepcopy(template)
        for joint in tree.getroot().findall('joint'):
            name = joint.get('name')
            if name not in context:
                continue
            origin = joint.find('origin')
            axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
            rotations = np.fromstring(origin.get('rpy'), sep=' ')
            rotation = pin.rpy.rpyToMatrix(rotations) @ pin.exp3(axis * anchor_positions[name] / np.linalg.norm(axis))
            origin.set('rpy', ' '.join(map(str, pin.rpy.matrixToRpy(rotation))))

        pose = measured_wrist(model, state, anchor_positions)
        mode, track, speed = 'fixed-arm', 1., 1.
        if tracer is not None:
            mode, track, speed = 'diffdrive', tracer.track, tracer.wheel_cap
            root = tree.getroot()
            ET.SubElement(root, 'link', name='s600_drive_base')
            mount = ET.SubElement(root, 'joint', name='s600_cad_mount', type='fixed')
            ET.SubElement(mount, 'parent', link='s600_drive_base')
            ET.SubElement(mount, 'child', link=robot.base_frame)
            ET.SubElement(mount, 'origin', xyz='0 0 0', rpy=f'0 0 {tracer.cad_yaw}')
            x, y, yaw = base.pose
            origin = pin.SE3(pin.rpy.rpyToMatrix(np.array([0., 0., yaw + tracer.cad_yaw])),
                             np.array([x, y, 0.]))
            pose = origin * pose
        quaternion = pin.Quaternion(pose.rotation).coeffs()
        planar_anchor = (*base.pose, 0., 0.) if nominal_base else ()
        final = pose.translation + np.asarray(displacement)
        rows = [(t, *xyz, *quaternion, *planar_anchor) for t, xyz in ((0., pose.translation), (.5, final), (3., final))]
        if gated_motion is not None:
            posture = tuple(anchor_positions[name] for name in model.names if name in joints + passive)
            rows = gated_motion_rows(rows, posture, (0.,) * len(rows), 0.)

        directory = TemporaryDirectory(prefix='dexbot2-ocs2-')
        path = Path(directory.name)
        try:
            tree.write(path/'captured.urdf', encoding='unicode')
            (path/'reference.txt').write_text(''.join(
                ' '.join(map(str, row)) + '\n' for row in rows))
            args = [bridge, task, str(path/'captured.urdf'), str(path/'codegen'),
                    str(path/'reference.txt'), mode, str(track), str(speed)]
            source = cls(args, joints, joints + passive, context=context, reference=reference,
                         anchor=(*pose.translation, *quaternion, *planar_anchor), compliance=compliance,
                         tracer=tracer, coupled_calf=waist, nominal_base=nominal_base, gated_motion=gated_motion)
            # The first numerical solve is slower than subsequent iterations. Complete it
            # in CSP hold, before selecting the source. Discard its control output.
            source.warmup = (base.pose if tracer is not None else (), dict(measured),
                             rows if reference is not None else ())
        except BaseException:
            directory.cleanup()
            raise
        source.workdir = directory
        return source

    def _receive(self):
        line = self.process.stdout.readline()
        if not line.endswith(b'\n'):
            raise RuntimeError('DEXBOT2_MPC_BRIDGE_EXITED')
        return time.monotonic(), line

    def _read(self):
        if not self.next_reply.done():
            return None
        self.reply_received, line = self.next_reply.result()
        self.next_reply = self.reader.submit(self._receive)
        return line.decode().split()

    def ready(self):
        if not self.names:
            reply = self._read()
            if reply is None:
                return False
            names = reply[1:]
            if (reply[0:1] != ['ready'] or len(set(names)) != len(names) or
                    not self.solve_joints <= set(names) <= self.model_joints):
                raise RuntimeError('DEXBOT2_MPC_JOINT_ORDER')
            self.names = tuple(names)
            if self.warmup is not None:
                base, positions, rows = self.warmup
                values = [0., *base, *(positions[name] for name in names)]
                if rows:
                    values.extend((len(rows), *(value for row in rows for value in row)))
                self.unsent = (' '.join(map(str, values)) + '\n').encode()
        if self.warmup is not None:
            if self.unsent:
                self._flush_request()
                if self.unsent:
                    return False
            reply = self._read()
            if reply is None:
                return False
            size = (12 if self.tracer is not None else 10) + len(self.names)
            if (reply[:1] != ['input'] or len(reply) != size or
                    not all(math.isfinite(float(value)) for value in reply[1:])):
                raise RuntimeError('DEXBOT2_MPC_WARMUP_FAILED:' + ' '.join(reply))
            self.warmup = None
        return True

    def _write_request(self, now):
        if now >= self.pending.result_until:
            raise TimeoutError('DEXBOT2_MPC_REQUEST_EXPIRED')
        self._flush_request()

    def _flush_request(self):
        try:
            count = os.write(self.process.stdin.fileno(), self.unsent)
        except BlockingIOError:
            return
        self.unsent = self.unsent[count:]

    def tick(self, execution, feedback, now, monotonic_now):
        reference = self.reference() if self.reference is not None else None
        if self.reference is not None and (reference is None or now >= reference.expires):
            raise ValueError('DEXBOT2_MPC_REFERENCE_EXPIRED')
        base = self.tracer.latest(now) if self.tracer is not None else None
        if self.tracer is not None and base is None:
            raise ValueError('DEXBOT2_TRACER_FEEDBACK_LOST')
        load = self.compliance.measure(feedback, now) if self.compliance is not None else None
        if self.unsent:
            self._write_request(now)
            return
        if self.pending is not None:
            reply = self._read()
            if reply is None:
                return
            joint_start = 10 if base is None else 12
            if reply[0:1] != ['input'] or len(reply) != joint_start + len(self.names):
                raise RuntimeError('DEXBOT2_MPC_SOLVE:' + ' '.join(reply))
            if base is None and tuple(map(float, reply[1:3])) != (0., 0.):
                raise ValueError('DEXBOT2_MPC_BASE_MOVEMENT')
            velocity = None if base is None else tuple(map(float, reply[10:12]))
            speeds = dict(zip(self.names, map(float, reply[joint_start:])))
            if any(not math.isfinite(value) for value in speeds.values()):
                raise ValueError('DEXBOT2_MPC_NONFINITE')
            if any(abs(speeds[name]) > 1e-8 for name in set(speeds) - self.solve_joints):
                raise ValueError('DEXBOT2_MPC_BODY_MOVEMENT')
            pending = self.pending
            self.pending = None
            if pending.lease != execution.active_epoch:
                return
            now = execution.admission_time(now)
            # A slow first live solve can consume most of the sample budget. Use that
            # result only to maintain the frozen hold when RT has too little time.
            hold = (execution.engine is not None and velocity is not None and
                    velocity != (0., 0.) and execution.last_observed == execution.started_at and
                    pending.command_until - now < 2 * execution.profile.control_period)
            if self.reply_received <= pending.solve_until_mono and now < pending.result_until:
                accepted = execution.submit_mpc(pending.lease, {name: speeds[name] for name in self.command_joints},
                                                pending.observed, pending.command_until, now, monotonic_now,
                                                base_velocity=velocity, hold=hold)
                if accepted and not hold and pending.reference_stamp is not None:
                    if execution.engine is None:
                        self.mark_applied_reference(pending.reference_stamp, now)
                    else:
                        self.submitted_reference = execution.engine.stream_state.active, pending.reference_stamp

        observed = feedback.measured_at
        timing = execution.profile.stream_timing
        oldest = min(observed, base.stamp, base.can_stamp) if base is not None else observed
        result_until = oldest + (timing.result_window if timing else execution.profile.max_tick_gap)
        command_until = oldest + (timing.command_ttl if timing else execution.profile.max_tick_gap)
        if reference is not None:
            result_until = min(result_until, reference.expires)
            command_until = min(command_until, reference.expires)
        if max(execution.started_at, self.last_requested) < observed <= now < result_until:
            tolerance = execution.profile.feedback_tolerances['joint_position']
            if any(abs(feedback.positions[name] - q) > tolerance
                   for name, q in self.context.items() if name not in self.names):
                raise ValueError('DEXBOT2_MPC_FIXED_JOINTS_MISMATCH')
            values = [observed - execution.started_at]
            if base is not None:
                values.extend(base.pose)
            values.extend(feedback.positions[name] for name in self.names)
            if reference is not None:
                if self.first_reference is None:
                    self.first_reference = reference
                anchor = self.anchor if reference is self.first_reference else None
                rows = reference.solver_rows(execution.started_at, anchor,
                                             base_yaw=base.pose[2] if base else None)
                if self.compliance is not None:
                    first = int(anchor is not None)
                    offsets = self.compliance.offsets_at(reference, feedback, load, [row[1:4] for row in rows[first:]])
                    rows = rows[:first] + tuple((t, x+dx, y+dy, z+dz, *target)
                                               for (t, x, y, z, *target), (dx, dy, dz) in zip(rows[first:], offsets))
                if self.gated_motion is not None:
                    posture, gates, weight = self.gated_motion(rows, self.names, self.anchor[3:7], values[0])
                    rows = gated_motion_rows(rows, posture, gates, weight)
                values.extend((len(rows), *(value for row in rows for value in row)))
            self.unsent = (' '.join(map(str, values)) + '\n').encode()
            solve_until = time.monotonic() + timing.solve_budget if timing else math.inf
            self.pending = _PendingSolve(observed, result_until, command_until, solve_until,
                                         reference.stamp if reference is not None else None, execution.active_epoch)
            self.last_requested = observed
            self._write_request(now)

    def mark_applied_reference(self, stamp, now):
        if self.applied_reference is None or self.applied_reference[0] != stamp:
            self.applied_reference = stamp, now

    def close(self):
        process, directory = self.process, self.workdir
        if process.poll() is None:
            process.kill()
        process.stdin.close()

        def reap():
            process.wait()
            self.reader.shutdown()
            process.stdout.close()
            if directory is not None:
                directory.cleanup()

        Thread(target=reap, daemon=True).start()

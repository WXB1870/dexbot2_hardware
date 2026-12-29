#!/usr/bin/env python3
"""Receive-only Tracer AGX-V2 wheel odometry. No CAN/robot commands.

Source: can2 0x221, signed big-endian v(mm/s), w(mrad/s), per installed
ugv_sdk protocol_v2. Pose is integrated velocity feedback, not global position.
The USB adapter hardware RX clock uses a ten-second initial calibration and
bounded tracking from previous accepted observations. Absolute sensor
sampling/USB latency is not measured. Source-contiguous buffered feedback up to
500 ms old may be integrated while draining the queue, but is never restamped
or published stale. Publication still requires a source age of at most 100 ms.
All covariance diagonals are 1e6 (uncalibrated); not a calibrated fusion input.
Restart establishes a new odometry origin. Gaps, drops, or clock discontinuities
are fatal: do not resume the same origin after losing motion observations.
"""
import argparse
from collections import deque
import json
import math
import os
import select
import socket
import struct
import statistics
import subprocess
import sys
import time


def check_tf_authority(record, own_gid, base_frame):
    """Allow map->odom and sensor edges; reject another parent/source of base."""
    if record['child'].lstrip('/') != base_frame.lstrip('/'):
        return
    if record['gid'] != own_gid:
        raise ValueError('Other TF authority for %s -> %s; odom origin invalid' %
                         (record['parent'], record['child']))


def wait_for_delivery(last_rx, now, queued):
    """Keep the origin while awaiting the already supported bounded backlog.

    No pose is published here. Source continuity is checked by integrate(),
    and ClockAlignment still rejects frames older than its 500 ms replay bound.
    """
    gap = now-last_rx
    if gap <= .2:
        return False
    if queued:
        return True
    if gap > .5:
        raise ValueError('No CAN delivery for >500 ms; odom origin invalid '
                         '(receive_gap_ms=%.3f)' % (gap*1000))
    return True


class TfAuthorityMonitor:
    """Overlap native probes and hand over only after verified own-TF data."""
    def __init__(self, own_gid, base_frame, static_topic, executable=None):
        from ament_index_python.packages import get_package_prefix
        self.continuous = executable is not None
        self.executable = executable or os.path.join(get_package_prefix('bindu_navigation'),
                                                     'lib/bindu_navigation/navigation_tf_probe')
        if not os.path.isfile(self.executable):
            raise ValueError('navigation_tf_probe is required for TF authority checks')
        self.own_gid, self.base_frame = own_gid, base_frame
        self.static_topic = static_topic
        self.records_seen = 0
        self.expected_since = None
        self.last_record = None
        self.handovers = 0
        self.pending = None
        self.retired = []
        self.active = self.start()

    @property
    def process(self):
        return self.active['process']

    def start(self):
        process = subprocess.Popen(
            ['stdbuf', '-oL', self.executable, '/tf', self.static_topic,
             '0' if self.continuous else '30'],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE)
        os.set_blocking(process.stdout.fileno(), False)
        os.set_blocking(process.stderr.fileno(), False)
        return dict(process=process, started=time.monotonic(), buffer=b'',
                    errors=b'', last_own=None, code=None)

    def read(self, probe, now):
        process = probe['process']
        probe['code'] = process.poll()
        for _ in range(32):
            try:
                data = os.read(process.stdout.fileno(), 65536)
            except BlockingIOError:
                break
            if not data:
                break
            probe['buffer'] += data
            if len(probe['buffer']) > 1048576:
                raise ValueError('TF authority monitor queue overflow')
        try:
            errors = os.read(process.stderr.fileno(), 8192)
            probe['errors'] = (probe['errors']+errors)[-8192:]
        except BlockingIOError:
            pass
        while b'\n' in probe['buffer']:
            line, probe['buffer'] = probe['buffer'].split(b'\n', 1)
            record = json.loads(line)
            check_tf_authority(record, self.own_gid, self.base_frame)
            self.records_seen += 1
            if record['gid'] == self.own_gid and record['child'].lstrip('/') == self.base_frame.lstrip('/'):
                probe['last_own'] = now
                self.last_record = now
        if probe['code'] is not None and (probe['code'] != 0 or probe['buffer']):
            raise ValueError('TF monitor process failed (pid=%s, rc=%s): %s' %
                             (process.pid, probe['code'], probe['errors'].decode(errors='replace')[-1000:]))

    def retire(self, probe, now):
        process = probe['process']
        if process.poll() is None:
            process.terminate()
        probe['retired'] = now
        self.retired.append(probe)

    def reap(self, now):
        remaining = []
        for probe in self.retired:
            process = probe['process']
            if process.poll() is None:
                if now-probe['retired'] > 1.:
                    process.kill()
                remaining.append(probe)
            else:
                process.stdout.close()
                process.stderr.close()
        self.retired = remaining

    def poll(self):
        now = time.monotonic()
        self.reap(now)
        self.read(self.active, now)
        # The old probe stays live while its replacement discovers DDS and
        # receives actual own-GID TF records. No blocking wait in the CAN loop.
        if self.continuous and self.active['code'] is not None:
            raise ValueError('Persistent TF authority monitor exited')
        if not self.continuous and self.pending is None and now-self.active['started'] >= 20.:
            self.pending = self.start()
        if self.pending is not None:
            self.read(self.pending, now)
            if (self.pending['code'] is None and self.pending['last_own'] is not None
                    and now-self.pending['last_own'] < 1.):
                self.retire(self.active, now)
                self.active, self.pending = self.pending, None
                self.handovers += 1
        if self.expected_since is not None and now-max(
                self.expected_since, self.last_record or self.expected_since) > 3.:
            raise ValueError('TF own-source metadata stopped advancing '
                             '(active_pid=%s, pending_pid=%s, handovers=%s)' %
                             (self.process.pid, self.pending['process'].pid if self.pending else None,
                              self.handovers))

    def close(self):
        probes = [self.active]+([self.pending] if self.pending else [])+self.retired
        for probe in probes:
            if probe['process'].poll() is None:
                probe['process'].terminate()
        for probe in probes:
            process = probe['process']
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
            process.stdout.close()
            process.stderr.close()
        self.retired = []


def decode_velocity(data):
    if len(data) != 8:
        raise ValueError('Expected eight-byte AGX-V2 motion feedback')
    v, w = struct.unpack('>hh', data[:4])
    return v / 1000.0, w / 1000.0


def integrate(pose, v, w, dt):
    if not 0 < dt <= 0.2:
        raise ValueError('Source gap/regression: restart with a new odom origin')
    x, y, yaw = pose
    turn = w * dt
    # Exact constant-twist arc, including a numerically stable straight limit.
    half = turn / 2
    distance = v * dt * (math.sin(half) / half if abs(half) > 1e-9 else 1.0)
    return (x + distance * math.cos(yaw + half),
            y + distance * math.sin(yaw + half),
            math.atan2(math.sin(yaw + turn), math.cos(yaw + turn)))


class ClockAlignment:
    def __init__(self, calibration_seconds=10.0):
        self.calibration_seconds = calibration_seconds
        self.samples = []
        self.offset = None
        self.scale = None
        self.source_anchor = None
        self.wall_anchor = None
        self.wall_minus_mono = None
        self.last_source = None
        self.history = deque()
        self.last_adjustment = None
        self.last_stamp = None
        self.adjustments = 0

    def track(self, source, mono):
        # Only older, previously accepted low-latency observations may train
        # the next mapping. The current frame has already passed every guard
        # using the previous mapping and keeps that timestamp unchanged.
        if mono-self.last_adjustment < 1.0:
            return
        history = [p for p in self.history if .2 <= mono-p[2] <= 30.0]
        if len(history) < 100 or history[-1][2]-history[0][2] < 8.0:
            return
        # A lower-delay envelope (one observation per 0.5 s bucket) avoids
        # fitting scheduler/USB buffering as clock drift.
        buckets = {}
        origin = history[0][2]
        for p in history:
            key = int((p[2]-origin)/.5)
            residual = p[2]-(p[0]-self.source_anchor)*self.scale
            if key not in buckets or residual < buckets[key][0]:
                buckets[key] = (residual, p)
        points = [v[1] for v in buckets.values()]
        xs = [s-source for s, _, _ in points]
        ys = [m-mono for _, _, m in points]
        mx, my = sum(xs)/len(xs), sum(ys)/len(ys)
        rate = sum((x-mx)*(y-my) for x, y in zip(xs, ys))/sum((x-mx)**2 for x in xs)
        if not .998 <= rate <= 1.002:
            raise ValueError('Tracked hardware clock rate outside calibration bounds')
        intercepts = [y-rate*x for x, y in zip(xs, ys)]
        if max(intercepts)-min(intercepts) > .05:
            raise ValueError('Unstable tracked hardware/host clock alignment')
        predicted = self.wall_anchor+(source-self.source_anchor)*self.scale
        recent_wall_mono = statistics.median(h-m for _, h, m in history[-25:])
        target = mono+min(intercepts)+recent_wall_mono
        dt = min(mono-self.last_adjustment, 2.)
        # Slew at <=0.5 ms/s and rate change <=50 ppm/s. Never jump to a
        # received frame's wall time, or reset the age of queued observations.
        correction = max(-.0005*dt, min(.0005*dt, target-predicted))
        self.scale += max(-.00005*dt, min(.00005*dt, rate-self.scale))
        self.source_anchor = source
        self.wall_anchor = predicted+correction
        self.last_adjustment = mono
        self.adjustments += 1

    def observe(self, source, wall, mono, *, allow_buffered=False):
        if not math.isfinite(source) or source <= 0:
            raise ValueError('Hardware RX timestamp missing/invalid')
        if self.last_source is not None and source <= self.last_source:
            raise ValueError('Hardware RX clock did not advance; restart required')
        self.last_source = source
        if self.offset is None:
            self.samples.append((source, wall, mono))
            first = self.samples[0]
            if mono - first[2] < self.calibration_seconds:
                return None
            if len(self.samples) < 30 or abs((source-first[0])-(mono-first[2])) > 0.05:
                raise ValueError('Clock rate mismatch or queued/replayed startup data')
            # Initial affine mapping; runtime tracking is causal and bounded.
            xs = [s-first[0] for s, _, _ in self.samples]
            ys = [m-first[2] for _, _, m in self.samples]
            mx, my = sum(xs)/len(xs), sum(ys)/len(ys)
            self.scale = sum((x-mx)*(y-my) for x, y in zip(xs, ys)) / sum((x-mx)**2 for x in xs)
            if not 0.998 <= self.scale <= 1.002:
                raise ValueError('Hardware/host clock rate outside calibration bounds')
            wall_mono = [h-m for _, h, m in self.samples]
            if max(wall_mono)-min(wall_mono) > 0.02:
                raise ValueError('Host wall clock changed during calibration')
            self.source_anchor = first[0]
            offsets = [m-self.scale*x for x, (_, _, m) in zip(xs, self.samples)]
            if max(offsets)-min(offsets) > 0.05:
                raise ValueError('Unstable hardware/host clock alignment')
            self.wall_minus_mono = wall-mono
            self.offset = min(offsets)
            self.wall_anchor = self.offset+self.wall_minus_mono
            self.history.extend(self.samples)
            self.last_adjustment = mono
            self.samples.clear()
        if abs((wall-mono)-self.wall_minus_mono) > 0.02:
            raise ValueError('Host wall clock changed; restart required')
        stamp = self.wall_anchor + (source-self.source_anchor)*self.scale
        age = wall-stamp
        max_age = 0.5 if allow_buffered else 0.1
        if not -0.01 <= age <= max_age:
            raise ValueError('Stale/future hardware observation; not restamped '
                             '(age_ms=%.3f, host_seconds_per_hw_second=%.9f, limit_ms=%.0f)' %
                             (age*1000, self.scale, max_age*1000))
        if self.last_stamp is not None and stamp <= self.last_stamp:
            raise ValueError('Mapped source time regressed; restart required')
        self.last_stamp = stamp
        # Guard the current frame BEFORE updating the mapping. Frames older
        # than 30 ms may be published if still valid, but never train the clock.
        if age <= .03:
            self.track(source, mono)
            self.history.append((source, wall, mono))
        while self.history and mono-self.history[0][2] > 30.:
            self.history.popleft()
        return stamp


def self_test():
    assert not wait_for_delivery(10.,10.1,False)
    assert wait_for_delivery(10.,10.32,False)
    assert wait_for_delivery(10.,10.6,True)
    try:
        wait_for_delivery(10.,10.6,False)
    except ValueError:
        pass
    else:
        raise AssertionError('Unbounded receive silence accepted')
    # Recover a 320 ms delivery pause using every original source observation.
    # An actual 320 ms source gap must still invalidate the origin.
    pose=(0.,0.,0.)
    for _ in range(16):
        pose=integrate(pose,.1,0.,.02)
    assert abs(pose[0]-.032)<1e-9
    try:
        integrate((0.,0.,0.),.1,0.,.32)
    except ValueError:
        pass
    else:
        raise AssertionError('Missing source observations accepted')
    own = 'own-source-gid'
    for parent, child, gid in [('map', 'odom', 'slam-source-gid'),
                               ('base_link', 'wheel_gen2_nav_scan', 'scan-source-gid'),
                               ('odom', 'base_link', own)]:
        check_tf_authority(dict(parent=parent, child=child, gid=gid), own, 'base_link')
    for parent in ('odom', 'other_parent'):
        try:
            check_tf_authority(dict(parent=parent, child='base_link', gid='duplicate'), own, 'base_link')
        except ValueError:
            pass
        else:
            raise AssertionError('Duplicate/conflicting base TF authority accepted')
    assert decode_velocity(bytes.fromhex('03e8fdf400000000')) == (1.0, -0.524)
    assert decode_velocity(bytes.fromhex('0000fefb00000000')) == (0.0, -0.261)
    p = (0., 0., 0.)
    for _ in range(100):
        p = integrate(p, 1., 1., 0.02)
    assert abs(p[0]-math.sin(2)) < 1e-10
    assert abs(p[1]-(1-math.cos(2))) < 1e-10
    p = integrate((0., 0., math.pi/2), 1., 0., .1)
    assert abs(p[0]) < 1e-10 and abs(p[1]-.1) < 1e-10
    for dt in (-.1, 0., .3):
        try:
            integrate((0., 0., 0.), 1., 0., dt)
        except ValueError:
            pass
        else:
            raise AssertionError('Bad integration interval accepted')
    clock = ClockAlignment(calibration_seconds=1.0)
    for i in range(60):
        source, mono = 7000+i*.02, 500+i*.02
        stamp = clock.observe(source, 1793000000+i*.02, mono)
    assert stamp is not None and abs(stamp-1793000001.18) < 1e-6
    try:
        clock.observe(7001.20, 1793000001.7, 501.7)
    except ValueError:
        pass
    else:
        raise AssertionError('Stale observation accepted')
    broken = ClockAlignment(calibration_seconds=1.0)
    try:
        for i in range(60):
            broken.observe(2+i*.00002, 1793000000+i*.02, 500+i*.02)
    except ValueError:
        pass
    else:
        raise AssertionError('1000x clock scaling defect accepted')
    # Reproduce the measured ~400 ppm fast adapter clock, and the opposite
    # skew, with receive jitter. A fixed offset fails after about 25 seconds.
    for skew in (-0.0004, 0.0004):
        aligned = ClockAlignment()
        max_error = 0.
        for i in range(9001):
            elapsed = i*.02
            jitter = (i % 7)*.0001
            source = 7000+elapsed*(1+skew)
            mono = 500+elapsed+jitter
            wall = 1793000000+elapsed+jitter
            stamp = aligned.observe(source, wall, mono)
            if stamp is not None:
                max_error = max(max_error, abs(stamp-(1793000000+elapsed)))
        assert max_error < .002, (skew, max_error)
        assert abs(aligned.scale*(1+skew)-1) < .00001
        # The tracked mapping must continue rejecting delayed observations,
        # source regressions, future jumps and host-clock discontinuities.
        import copy
        probes = (
            (source+.02*(1+skew), wall+.17, mono+.17),
            (source, wall+.02, mono+.02),
            (source+.05*(1+skew), wall+.02, mono+.02),
            (source+.02*(1+skew), wall+.05, mono+.02),
        )
        for sample in probes:
            try:
                copy.deepcopy(aligned).observe(*sample)
            except ValueError:
                pass
            else:
                raise AssertionError('Invalid clock observation accepted: '+str(sample))
    # Temperature-varying oscillator, startup scheduling bias and occasional
    # 20 ms delivery delays. The fixed startup rate must not be assumed exact.
    tracked = ClockAlignment()
    source = 7000.
    worst = 0.
    old_stamp = None
    for i in range(90001):
        elapsed = i*.02
        if i:
            source += .02*(1+.0003+.00015*math.sin(elapsed/45.))
        delay = (i % 7)*.0001
        if elapsed < 10.:
            delay += .00015*elapsed
        elif i % 251 == 0:
            delay += .02
        wall_slew = .002*math.sin(elapsed/100.)
        stamp = tracked.observe(source, 1793000000+elapsed+delay+wall_slew,
                                500+elapsed+delay)
        if stamp is not None:
            worst = max(worst, abs(stamp-(1793000000+elapsed+wall_slew)))
            assert old_stamp is None or stamp > old_stamp
            old_stamp = stamp
    assert worst < .008, worst
    assert tracked.adjustments > 1700
    # A delayed current frame cannot train the clock to make itself fresh.
    count = tracked.adjustments
    try:
        tracked.observe(source+.02,1793001800.2,2300.2)
    except ValueError:
        assert tracked.adjustments == count
    else:
        raise AssertionError('Queued observation adjusted its own age')
    print('PASS: TF edge/source ownership; decode/integration; 1800 s clock drift/jitter/slew; stale/future/regression/wall-clock guards')


def run(args):
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster

    class ReadOnlyOdom(Node):
        def __init__(self):
            super().__init__('tracer_readonly_odom')
            if self.get_parameter('use_sim_time').value:
                raise ValueError('Real CAN observations require system time')
            self.publisher = self.create_publisher(Odometry, args.topic, 10)
            self.broadcaster = TransformBroadcaster(self) if args.publish_tf else None
            self.tf_monitor = None
            if self.broadcaster:
                own = [x for x in self.get_publishers_info_by_topic('/tf')
                       if (x.node_name, x.node_namespace) == (self.get_name(), self.get_namespace())]
                if len(own) != 1:
                    raise ValueError('Cannot identify a unique local odom TF publisher')
                self.own_tf_gid = bytes(own[0].endpoint_gid).hex()
            self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            # Receive only standard data frames for motion feedback. Unrelated
            # bus traffic must not occupy the odometry socket receive queue.
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                 struct.pack('=II', 0x221, 0xC00007FF))
            # SO_TIMESTAMPING: RX_HARDWARE | RX_SOFTWARE | SOFTWARE | RAW_HARDWARE.
            # gs_usb_5.15 compat incorrectly puts raw microsecond ticks into
            # skb->tstamp; use SCM_TIMESTAMPING slot 2, never the corrupt slot 0.
            self.sock.setsockopt(socket.SOL_SOCKET, 37, 4 | 8 | 16 | 64)
            self.sock.setsockopt(socket.SOL_SOCKET, 40, 1)  # SO_RXQ_OVFL
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
            self.sock.setblocking(False)
            self.sock.bind((args.interface,))
            if self.broadcaster:
                self.tf_monitor = TfAuthorityMonitor(self.own_tf_gid, args.base_frame,
                                                     args.tf_static_topic,args.tf_probe)
            self.clock = ClockAlignment()
            self.pose = (0., 0., 0.)
            self.previous = None
            self.last_rx = None
            self.last_pub = 0.
            self.last_clock_report = time.monotonic()
            self.last_published_source = None
            self.started = time.monotonic()
            self.last_tick_started = self.started
            self.messages = 0
            self.latest = None
            self.timer = self.create_timer(.005, self.tick)
            self.get_logger().info('RECEIVE ONLY: '+args.interface+' -> '+args.topic+
                                   '; aligning adapter RX clock rate and offset for 10 seconds')

        def tick(self):
            now = time.monotonic()
            callback_gap_ms = (now-self.last_tick_started)*1000
            self.last_tick_started = now
            if self.tf_monitor is not None:
                self.tf_monitor.poll()
            monitor_ms = (time.monotonic()-now)*1000
            buffered = 0
            oldest_age_ms = 0.
            received = 0
            for _ in range(2048):
                try:
                    raw, ancillary, flags, _ = self.sock.recvmsg(16, 256)
                except BlockingIOError:
                    break
                if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC) or len(raw) != 16:
                    raise ValueError('Truncated CAN data/metadata')
                source = None
                for level, kind, payload in ancillary:
                    if level == socket.SOL_SOCKET and kind == 40:
                        if struct.unpack('=I', payload[:4])[0]:
                            raise ValueError('CAN receive queue dropped data; odom origin invalid')
                    if level == socket.SOL_SOCKET and kind == 37:
                        values = struct.unpack('@6l', payload[:48])
                        source = values[4]+values[5]/1e9
                can_id, length, data = struct.unpack('=IB3x8s', raw)
                if can_id & 0x20000000:
                    raise ValueError('CAN error frame received')
                if can_id != 0x221 or length != 8:
                    continue
                if source is None:
                    raise ValueError('Adapter hardware RX timestamp not available')
                mono, wall = time.monotonic(), time.time()
                received += 1
                try:
                    # Replay every contiguous source observation, including a
                    # bounded backlog. Never drop old velocities or replace
                    # their timestamps with receipt time to appear current.
                    stamp = self.clock.observe(source, wall, mono, allow_buffered=True)
                except ValueError as exc:
                    raise ValueError(str(exc)+'; callback_gap_ms=%.3f, '
                                     'tf_monitor_ms=%.3f, received=%d' %
                                     (callback_gap_ms, monitor_ms, received)) from exc
                self.last_rx = mono
                if stamp is None:
                    continue
                age_ms = (wall-stamp)*1000
                oldest_age_ms = max(oldest_age_ms, age_ms)
                if age_ms > 100.:
                    buffered += 1
                velocity = decode_velocity(data)
                if self.previous is None:
                    self.get_logger().info('Clock aligned; host/hardware rate=%.9f; new odom origin, covariance UNCALIBRATED' % self.clock.scale)
                else:
                    old_source, old_v, old_w = self.previous
                    self.pose = integrate(self.pose, (old_v+velocity[0])/2,
                                          (old_w+velocity[1])/2, (source-old_source)*self.clock.scale)
                self.previous = (source, *velocity)
                self.latest = (source, stamp, *velocity)
            else:
                raise ValueError('CAN queue overload; cannot establish current odometry')
            now = time.monotonic()
            if self.last_rx is None:
                if now-self.started > 5:
                    raise ValueError('No 0x221 feedback on '+args.interface+' for 5 seconds')
            elif now-self.last_rx > .2:
                # A scheduler pause may occur after recvmsg reported EAGAIN.
                # Recheck readiness before declaring the input lost. Otherwise
                # await the same bounded backlog that observe() can replay.
                queued=bool(select.select([self.sock],[],[],0)[0])
                if wait_for_delivery(self.last_rx,now,queued):
                    return
            if self.latest is None or now-self.last_pub < .02:
                return
            source, stamp, v, w = self.latest
            if source == self.last_published_source:
                return
            age = time.time()-stamp
            if not -.01 <= age <= .1:
                raise ValueError('Source observation stale/future before publication '
                                 '(age_ms=%.3f, buffered=%d, callback_gap_ms=%.3f, '
                                 'tf_monitor_ms=%.3f)' %
                                 (age*1000, buffered, callback_gap_ms, monitor_ms))
            if buffered:
                self.get_logger().warning('CAN backlog replayed without stale publication; '
                                          'buffered=%d, oldest_age_ms=%.3f, latest_age_ms=%.3f, '
                                          'callback_gap_ms=%.3f, tf_monitor_ms=%.3f' %
                                          (buffered, oldest_age_ms, age*1000,
                                           callback_gap_ms, monitor_ms))
            msg = Odometry()
            stamp_ns = round(stamp*1e9)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1000000000)
            msg.header.frame_id, msg.child_frame_id = args.odom_frame, args.base_frame
            x, y, yaw = self.pose
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            msg.pose.pose.orientation.z = math.sin(yaw/2)
            msg.pose.pose.orientation.w = math.cos(yaw/2)
            msg.twist.twist.linear.x, msg.twist.twist.angular.z = v, w
            for i in range(6):
                msg.pose.covariance[i*7] = 1e6
                msg.twist.covariance[i*7] = 1e6
            self.publisher.publish(msg)
            if self.broadcaster:
                tf = TransformStamped()
                tf.header, tf.child_frame_id = msg.header, msg.child_frame_id
                tf.transform.translation.x, tf.transform.translation.y = x, y
                tf.transform.rotation = msg.pose.pose.orientation
                self.broadcaster.sendTransform(tf)
                if self.tf_monitor.expected_since is None:
                    self.tf_monitor.expected_since = time.monotonic()
            self.messages += 1
            self.last_pub, self.last_published_source = now, source
            if now-self.last_clock_report >= 30.:
                self.get_logger().info('Clock tracking; rate=%.9f; age_ms=%.3f; adjustments=%d; observations=%d' %
                                       (self.clock.scale, (time.time()-stamp)*1000,
                                        self.clock.adjustments, self.messages))
                self.last_clock_report = now

        def close(self):
            self.sock.close()
            if self.tf_monitor is not None:
                self.tf_monitor.close()
            self.get_logger().info('Published '+str(self.messages)+' source-stamped observations; CAN TX calls: 0')

    import signal
    from rclpy.signals import SignalHandlerOptions
    exiting = False
    def request_exit(signum, frame):
        nonlocal exiting
        exiting = True
    signal.signal(signal.SIGINT, request_exit)
    signal.signal(signal.SIGTERM, request_exit)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = ReadOnlyOdom()
        while not exiting and rclpy.ok() and (not args.duration or time.monotonic()-node.started < args.duration):
            rclpy.spin_once(node, timeout_sec=.02)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', default='can2')
    parser.add_argument('--topic', default='/tracer_readonly/odom')
    parser.add_argument('--odom-frame', default='odom')
    parser.add_argument('--base-frame', default='base_link')
    parser.add_argument('--publish-tf', action='store_true')
    parser.add_argument('--tf-static-topic', default='/tf_static',
                        help='Static TF topic to inspect for conflicting base authorities')
    parser.add_argument('--tf-probe',help='Persistent native TF monitor executable (duration 0 support required)')
    parser.add_argument('--duration', type=float, default=0, help='0: foreground until Ctrl+C')
    parser.add_argument('--self-test', action='store_true')
    args = parser.parse_args()
    if args.self_test:
        self_test()
    else:
        try:
            run(args)
        except Exception as exc:
            print('ODOM INVALID: '+str(exc), file=sys.stderr)
            sys.exit(1)

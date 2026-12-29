"""Local V18 hardware loop. No public command topic, control service or independent lease."""
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
from v18_tracer import (TracerBaseDriver, MOTION_ID, CAN_MODE, STANDBY,
                                   mode_frame, motion_frame)
import time
from dataclasses import replace

ZERO = (0.,0.)
GAP_LIMIT = .500  # upper bound on silence, never a motion lease

def within_rest_limits(profile, velocity):
    v, w = velocity
    tol = profile.feedback_tolerances
    return (abs(v) <= tol['base_linear_velocity']
            and abs(w) <= tol['base_angular_velocity'])


class V18Driver(TracerBaseDriver):
    """Manual velocity control only. Navigation still uses the stock pose driver."""
    rest_state = None

    def observe_brake(self, after):
        # One physical stop may span manual control and an input pause.
        self.brake_stamp = after
        self.rest_state = 'braking'
        self.quiet_since = None
        return after

    def receive_can(self, identifier, data, stamp):
        # Drain queued motion samples before deciding whether motion is missing.
        # Never discard status, conflicts, malformed packets or clock regression.
        if (identifier == MOTION_ID and len(data) == 8 and math.isfinite(stamp)
                and self.now()-stamp > self.config.feedback_timeout
                and (self.motion is None or stamp >= self.motion[0])):
            return
        previous = self.motion
        super().receive_can(identifier, data, stamp)
        # Time the contiguous run of in-band *CAN samples*, including those
        # drained in a single poll. Re-reading a sample never adds evidence.
        if (self.motion is previous or self.rest_state is None
                or stamp <= self.brake_stamp):
            return
        if not within_rest_limits(self.profile, self.motion[2]):
            self.rest_state='braking'
            self.quiet_since = None
        elif (self.quiet_since is None or previous is None
              or stamp-previous[0] > self.config.feedback_timeout):
            self.rest_state = "braking"
            self.quiet_since = stamp
        elif stamp-self.quiet_since >= self.config.feedback_timeout:
            self.rest_state='still'

    def receive_odometry(self, stamp, x, y, yaw, velocity):
        # Keep a diagnostic snapshot only. No callback may trip or renew CAN.
        if (len(velocity)==2 and all(type(v) in (int,float) and math.isfinite(v)
                for v in (stamp,x,y,yaw,*velocity)) and 0 < stamp <= self.now()
                and (self.odom is None or stamp > self.odom[0])):
            self.odom = stamp, self.steady(), (x,y,yaw,tuple(velocity))

    @staticmethod
    def fresh(entry, limit, now, mono):
        return (entry is not None and 0 <= now-entry[0] <= limit
                and 0 <= mono-entry[1] <= limit)

    def check_can(self, now, mono):
        if self.fault:
            raise RuntimeError(self.fault)
        if not self.fresh(self.system, self.config.system_feedback_timeout, now, mono):
            raise RuntimeError('TRACER_SYSTEM_UNAVAILABLE_OR_STALE')
        vehicle, mode, voltage, errors = self.system[2]
        if vehicle or errors:
            raise RuntimeError('TRACER_SYSTEM_FAULT:'+hex(errors))
        if not 18. <= voltage <= 30.:
            raise RuntimeError('TRACER_PROTOCOL_VOLTAGE_MISMATCH')
        if self.armed and mode != CAN_MODE:
            raise RuntimeError('TRACER_CAN_MODE_REQUIRED')
        if self.motion and (now < self.motion[0] or mono < self.motion[1]):
            raise RuntimeError('TRACER_MOTION_CLOCK_REGRESSION')
        return self.fresh(self.motion, self.config.feedback_timeout, now, mono)

    def arm(self):
        if not self.command_enabled:
            raise RuntimeError('TRACER_COMMANDS_DISABLED')
        self._poll()
        if not self.check_can(self.now(), self.steady()):
            raise RuntimeError('TRACER_MOTION_UNAVAILABLE_OR_STALE')
        if self.armed or self.arming or self.system[2][1] != STANDBY:
            raise RuntimeError('TRACER_ARM_REQUIRES_STANDBY')
        if not within_rest_limits(self.profile, self.motion[2]):
            raise RuntimeError('TRACER_ARM_REQUIRES_STATIONARY_FEEDBACK')
        self.arm_stamp, self.arm_deadline = self.now(), self.steady()+self.config.arm_timeout
        self.arming = True
        self._send(mode_frame(CAN_MODE))

    def transmit(self, speed, mono, *, axis_released=False):
        # Like a full stop, send a component stop on the current tick. Keep
        # the other axis in this same frame and pace further sends as usual.
        if not self.armed or (not axis_released and self.last_send is not None
                and mono-self.last_send < self.config.send_period-1e-9):
            return
        if any(abs(v)>self.profile.base_speed(k)+1e-12 for k,v in zip(('linear','angular'),speed)):
            raise RuntimeError('TRACER_TEST_SPEED_LIMIT')
        self._send(motion_frame(speed))
        self.last_send = mono

class Drive:
    def __init__(self, driver, clock=time.monotonic):
        self.d, self.cfg, self.clock = driver, driver.config, clock
        self.accel = tuple(driver.profile.base_acceleration(k) for k in ('linear','angular'))
        self.tol = tuple(driver.profile.feedback_tolerances['base_'+k+'_velocity'] for k in ('linear','angular'))
        self.phase = 'waiting'
        self.ack = -1.
        self.epoch = self.rejoin_epoch = None
        self.receipt_stop = None
        self.last = self.received = self.previous = -math.inf
        self.idle_until = self.wait_since = -math.inf
        self.rest_after = self.stop_at = None
        self.resume_after = -math.inf
        self.drive_input = False
        self.target = self.speed = ZERO
        self.closing = False
        self.brake_at=None
        self.brake_record={}
        self.reason = ''

    def halt(self, reason='', *, short_gap=False):
        self.receipt_stop = None
        if reason:
            self.reason = reason
        self.rejoin_epoch = self.epoch if short_gap else None
        self.epoch = None
        self.brake_at=None
        self.d.rest_state=None
        self.drive_input = False
        self.idle_until = self.wait_since = -math.inf
        self.target = self.speed = ZERO
        if self.phase in ('stopping','standby','fault'):
            return
        if self.d.armed or self.d.arming:
            self.phase = 'stopping'
            self.d.request_stop()
            self.stop_at = self.d.now()
            self.stop_by = self.stop_at+self.d.profile.stop_timeout
            self.stop_deadline = self.clock()+self.d.profile.stop_timeout

    def check_input(self, now, mono, pause=False):
        """Never extend a velocity. At confirmed rest keep only the existing V18 authority."""
        age=max(now-self.last,mono-self.received)
        if now<self.last or mono<self.received:
            self.halt('底盘时钟回退')
            return False
        if (not pause and now < self.last+self.cfg.command_timeout
                and mono < self.received+self.cfg.command_timeout
                and (not self.drive_input or mono < self.idle_until)
                and self.phase not in ('input_wait','drive_wait')):
            return True
        if (not self.d.armed or age>=GAP_LIMIT or mono>=self.idle_until or
                self.phase not in ('armed','input_wait','drive_wait')):
            self.halt(f'输入有效期结束 {age*1000:.0f} ms',
                      short_gap=age<GAP_LIMIT and (self.d.armed or self.d.arming))
            return False
        if self.phase=='armed':
            moving=any(self.target) or any(self.speed)
            if moving or (self.rest_after is None and not self.still(-math.inf)):
                self.brake(now,'input_gap')
            elif self.rest_after is None:
                self.d.request_stop()
            self.phase='drive_wait' if moving else 'input_wait'
            self.wait_since=now if pause or moving else self.last
        return True

    def check_rest(self, now):
        # Revoke a completed standstill on movement, never renew an
        # unfinished brake deadline. Keep ownership while braking.
        if (self.phase in ('armed','input_wait','drive_wait')
                and self.rest_after is None and not any(self.target) and not any(self.speed)
                and (not self.still(-math.inf) or self.d.rest_state=='braking')):
            self.brake(now,'recheck')

    def brake(self, now, reason):
        self.brake_at=self.clock()
        self.brake_record={'reason':reason}
        self.speed=self.target=ZERO
        self.d.request_stop()
        # Feedback acquired before transmission cannot acknowledge this stop.
        self.rest_after=self.d.observe_brake(max(now,self.d.now()))
        self.rest_deadline=self.clock()+self.d.profile.stop_timeout

    def observe_feedback(self, stamp, until, now, mono):
        # The receiver can be ahead of the last command accepted by CAN.
        # While stopped, use its RT feedback without accepting a direction
        # or changing the original operator deadline (also checked by age).
        current = stamp==self.last or (self.phase=='input_wait' and self.last<stamp<=now)
        if current and mono<self.idle_until and mono<until and math.isfinite(until):
            self.idle_until=min(self.received+GAP_LIMIT,until)

    def packet(self, op, epoch, stamp, x, w, token=None, idle_until=0.):
        if token is not None and op in ('arm','stop','receipt_stop'):
            self.ack = token
        if op=='receipt_stop':
            # A stop always wins. Only a healthy driver actually relinquishing
            # this epoch can return a one-shot receipt for the request.
            eligible = (epoch is not None and self.epoch == epoch and not self.closing
                        and self.phase=='armed' and self.d.armed and not self.d.fault
                        and self.clock() < self.idle_until and not x and not w)
            self.halt('上身回执超时')
            if eligible and self.phase=='stopping':
                self.receipt_stop = token
            return
        if op in ('stop','close'):
            self.closing |= op=='close'
            self.halt()
            return
        if op in ('watch','pause','park'):
            if self.epoch is None or self.closing:
                return
            if epoch!=self.epoch or x or w:
                self.halt('底盘等待会话无效')
                return
            now,mono=self.d.now(),self.clock()
            if not self.check_input(now,mono,op!='watch'):
                return
            if op=='park':
                # Park packets carry no direction and cannot resume driving.
                self.drive_input=False
                self.wait_since=now
                if (self.last<stamp<=now and now<stamp+self.cfg.command_timeout
                        and math.isfinite(idle_until) and mono<idle_until):
                    self.last,self.received=stamp,mono
            if op!='pause':
                self.observe_feedback(stamp,idle_until,now,mono)
            return
        if self.closing or op not in ('arm','frame','body'):
            return
        now = self.d.now()
        if not (math.isfinite(stamp) and 0 <= stamp <= now and abs(x)<=1 and abs(w)<=1
                and (op!='body' or not (x or w))):
            self.halt('指令失效')
            return
        if op!='arm' and self.phase=='input_wait' and epoch==self.epoch and not (x or w):
            self.observe_feedback(stamp,idle_until,now,self.clock())
        if now >= stamp+self.cfg.command_timeout:
            # Expired commands never advance the accepted input or move.
            # No CAN mode request was issued. A subsequent fresh neutral may join.
            if op=='arm' and self.phase=='ready':
                self.rejoin_epoch=epoch
            if op!='arm' and self.epoch is not None and epoch!=self.epoch:
                self.halt('会话已切换')
            return
        if op=='arm':
            if self.phase!='ready' or epoch is None or x or w:
                return
            self.rejoin_epoch=None
            self.receipt_stop=None
            try:
                self.d.arm()
            except (RuntimeError,ValueError,OSError) as exc:
                self.reason = str(exc)
                print('底盘使能拒绝',exc,flush=True)
                self.phase='waiting'
                return
            self.epoch, self.last, self.received = epoch, stamp, self.clock()
            self.reason = ''
            self.drive_input=False
            self.resume_after=-math.inf
            self.phase = 'arming'
            return
        if self.epoch is None:
            return
        if epoch!=self.epoch:
            self.halt('会话已切换')
            return
        mono=self.clock()
        if not self.check_input(now,mono):
            return
        if stamp<=self.last:
            return
        live=math.isfinite(idle_until) and mono<idle_until
        if (x or w) and not live:
            self.halt('驾驶输入无效')
            return
        if self.phase in ('input_wait','drive_wait'):
            if not live:
                self.halt('驾驶输入失效')
                return
            if (self.rest_after is not None or op!='frame'
                    or stamp<=max(self.wait_since,self.resume_after) or not self.still(-math.inf)):
                self.last,self.received=stamp,mono
                self.idle_until=min(idle_until,mono+GAP_LIMIT)
                return
            self.phase='armed'
        self.last, self.received = stamp, mono
        self.idle_until=min(idle_until,mono+GAP_LIMIT) if live else -math.inf
        self.drive_input=bool(live and (x or w))
        # The arm packet came from an unmasked neutral sample. After CAN
        # acknowledgement use only a fresh command and fresh standstill.
        if self.phase=='neutral' and live and stamp>self.resume_after and self.still(self.resume_after):
            self.phase='armed'
        if self.phase!='armed':
            return
        # Ordinary braking keeps the lease, but never queues a direction.
        self.check_rest(now)
        if self.rest_after is not None or stamp <= self.resume_after:
            return
        v, yaw = self.speed
        # A zero command on one axis does not prove physical standstill.
        # Preserve the reversal brake if fresh feedback still shows motion.
        if ((not v and x) or (not yaw and w)) and self.d.fresh(
                self.d.motion,self.cfg.feedback_timeout,now,mono):
            measured_v, measured_yaw = self.d.motion[2]
            if not v and x and abs(measured_v)>self.tol[0]:
                v = measured_v
            if not yaw and w and abs(measured_yaw)>self.tol[1]:
                yaw = measured_yaw
        reverse = x*v < 0 or (not x and not v and w*yaw < 0)
        if reverse or (not x and not w):
            if any(self.target) or any(self.speed):
                self.brake(now,'reverse' if reverse else 'center')
            self.speed = self.target = ZERO
        else:
            if self.brake_at is not None:
                self.brake_record['next_target_ms']=round((mono-self.brake_at)*1000,2)
                self.brake_at=None
                self.d.rest_state=None
            cap = self.d.profile.base_speed
            self.target = (math.copysign(.02+(cap('linear')-.02)*abs(x),x) if x else 0.,
                           w*cap('angular'))

    def still(self, after):
        d = self.d
        return (d.motion is not None and d.motion[0]>after
                and d.fresh(d.motion,self.cfg.feedback_timeout,d.now(),self.clock())
                and within_rest_limits(d.profile, d.motion[2]))

    def tick(self, packets=()):
        d = self.d
        try:
            # Packet processing can also query standstill, including on resume.
            d._poll()
            for packet in packets:
                self.packet(*packet)
            mono, now = self.clock(), d.now()
            dt, self.previous = mono-self.previous, mono
            if d.arming and mono >= d.arm_deadline:
                raise RuntimeError('TRACER_MODE_ACK_TIMEOUT')
            if self.epoch is not None:
                if dt < 0:
                    self.halt('底盘时钟回退')
                else:
                    self.check_input(now,mono)
            if d.armed:
                fresh = d.check_can(now,mono)
                if not fresh:
                    if self.phase in ('armed','drive_wait','input_wait'):
                        if self.rest_after is None:
                            self.brake(now,'motion_gap')
                        if self.drive_input:
                            self.phase='drive_wait'
                            self.wait_since=now
                    self.speed = self.target = ZERO
                self.check_rest(now)
                axis_released = False
                if self.phase=='armed' and any(self.target):
                    # A late scheduler tick must not integrate missed motion.
                    step = d.profile.control_period if dt>d.profile.max_tick_gap else max(dt,0.)
                    # Centre each component independently. Only a nonzero
                    # requested component follows the acceleration ramp.
                    axis_released = any(v and not g for v,g in zip(self.speed,self.target))
                    self.speed = tuple(0. if not g else v+max(-a*step,min(a*step,g-v))
                                       for v,g,a in zip(self.speed,self.target,self.accel))
                d.transmit(self.speed,mono,axis_released=axis_released)
        except (RuntimeError, ValueError, OSError) as exc:
            if not d.fault:
                d._trip(str(exc))
        if d.fault:
            self.target=self.speed=ZERO
            self.phase,self.reason,self.epoch = 'fault', d.fault, None
            return
        if self.phase=='arming' and d.armed:
            self.phase='neutral'
            self.resume_after=now
        if self.phase in ('waiting','ready'):
            try:
                if not d.check_can(now,mono):
                    raise RuntimeError('TRACER_MOTION_UNAVAILABLE_OR_STALE')
                if d.system[2][1]!=0:
                    raise RuntimeError('未处于待机模式')
                self.phase, self.reason = 'ready',''
            except RuntimeError as exc:
                self.phase,self.reason='waiting',str(exc)
        elif self.phase in ('armed','drive_wait','input_wait'):
            if self.rest_after is not None:
                if mono>=self.rest_deadline or now-self.rest_after>=d.profile.stop_timeout:
                    self.halt('停车未确认')
                elif self.still(self.rest_after) and d.rest_state=='still':
                    self.brake_record.setdefault('confirmed_ms',round((mono-self.brake_at)*1000,2))
                    self.rest_after=None
                    self.resume_after=now
        elif self.phase in ('stopping','standby'):
            if mono>=self.stop_deadline or now>=self.stop_by:
                d._trip('TRACER_STOP_UNCONFIRMED')
                self.phase,self.reason='fault',d.fault
            elif self.phase=='stopping' and d.armed and self.still(self.stop_at):
                d._send(mode_frame(STANDBY))
                d.armed=False
                d.last_service=None
                self.stop_at=d.now()
                self.phase='standby'
            elif self.phase=='standby' and d.system[0]>self.stop_at and d.system[2][1]==0:
                try:
                    confirmed = d.check_can(now,mono) and self.still(self.stop_at)
                except RuntimeError as exc:
                    d._trip(str(exc))
                    self.phase,self.reason='fault',d.fault
                    return
                if confirmed:
                    self.phase='ready'
                    self.reason=''
                    self.rest_after=None
                    print('底盘已确认静止并回到待机',flush=True)

    def report(self):
        d=self.d
        return dict(at=self.clock(),ack=self.ack,phase=self.phase,epoch=self.epoch,fault=self.reason,
                    receipt_stop=self.receipt_stop if self.phase=='ready' else None,
                    rejoin_epoch=self.rejoin_epoch if self.phase=='ready' else None,
                    last_brake=self.brake_record.copy(),
                    still=bool(not d.fault and d.motion and not any(self.target) and not any(self.speed)
                               and self.rest_after is None and self.still(-math.inf)),
                    motion=d.motion and d.motion[2],motion_stamp=d.motion and d.motion[0],
                    odom=d.odom and d.odom[2],system=d.system and d.system[2],
                    tx=d.tx_count,armed=d.armed)

def serve(link,drive,spin,exiting):
    link.setblocking(False)
    last_report = -math.inf
    previous = None
    connected = True
    period = drive.d.profile.control_period
    while True:
        start=time.monotonic()
        if exiting():
            drive.packet('close',None,0.,0.,0.)
        packets=[]
        if connected:
            try:
                for _ in range(32):
                    data=link.recv(512)
                    if not data:
                        raise ConnectionResetError()
                    packets.append(json.loads(data))
            except BlockingIOError:
                pass
            except OSError:
                connected=False
                drive.packet('close',None,0.,0.,0.)
        drive.tick(packets)
        if connected and (start-last_report>=.05 or previous!=drive.phase):
            previous=drive.phase
            last_report=start
            try:
                link.send(json.dumps(drive.report(),allow_nan=False).encode())
            except BlockingIOError:
                pass
            except OSError:
                connected=False
                drive.packet('close',None,0.,0.,0.)
        if drive.closing and drive.phase not in ('stopping','standby'):
            if drive.phase=='fault':
                raise RuntimeError('底盘停止未确认 '+drive.reason)
            return
        spin(start+period)

def main(link):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from v18_tracer import TracerConfig
    from v18_can import SocketCanTransport
    from tracer_wait import chassis_interface
    ending=False
    def finish(*_):
        nonlocal ending
        ending=True
    for sig in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):
        signal.signal(sig,finish)
    path=Path('base18/tracer_v102.json')
    cfg=replace(TracerConfig.load(path),interface=chassis_interface())
    profile=cfg.load_profile(path)
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('v18_base_io')
    node.now=time.time
    odom=transport=driver=None
    try:
        # Recording/localization may consume odometry independently of driving.
        try:
            if not node.count_publishers(cfg.odom_topic) and subprocess.run(
                    ['pgrep','-f','[/]tracer_readonly_odom.py( |$)'],stdout=subprocess.DEVNULL).returncode!=0:
                odom=subprocess.Popen([sys.executable,str(Path('tracer_readonly_odom.py').resolve()),'--interface',cfg.interface],
                                      stdin=subprocess.DEVNULL)
        except OSError as exc:
            print('里程计未启动',exc,flush=True)
        transport=SocketCanTransport(cfg,command_enabled=True)
        if ending or cfg.interface!=chassis_interface():
            return

        driver=V18Driver(cfg,profile,transport,time.time,command_enabled=True)
        def spin(until):
            nonlocal odom
            if odom and odom.poll() is not None:
                print('里程计已退出，手动驾驶使用直接 CAN 反馈',flush=True)
                odom=None
            while time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=max(0.,until-time.monotonic()))
        serve(link,Drive(driver),spin,lambda:ending)
    finally:
        try:
            if driver:driver.close()
            elif transport:transport.close()
        finally:
            if odom and odom.poll() is None:
                odom.terminate()
                try:odom.wait(timeout=2.)
                except subprocess.TimeoutExpired:odom.kill();odom.wait()
            node.destroy_node()
            rclpy.shutdown()

if __name__=='__main__':
    with socket.socket(fileno=int(sys.argv[1])) as link:
        main(link)

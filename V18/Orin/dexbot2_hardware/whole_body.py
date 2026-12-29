"""V18 owns input, authority and state. The CAN worker only executes this epoch."""
import json
import os
from pathlib import Path
import socket
import subprocess
import time
from dataclasses import dataclass


@dataclass
class ReceiptRecovery:
    epoch: int
    identity: tuple
    token: float
    last_rt: int
    last_accepted: int
    last_stamp: int
    count: int = 0
    prompt: float = 0.
    confirmed_at: float = 0.

    def observe(self, sample, now, fresh):
        if sample.identity != self.identity or sample.rt_ns < self.last_rt:
            return False
        if not fresh:
            self.count = 0
            self.prompt = self.confirmed_at = 0.
        if self.count < 3 and now >= self.token + .6:
            return False
        if sample.rt_ns == self.last_rt:
            return True
        if sample.status.accepted < self.last_accepted or sample.accepted_stamp_ns < self.last_stamp:
            return False
        if fresh and sample.status.accepted > self.last_accepted and sample.accepted_stamp_ns > self.last_stamp:
            self.count = min(3, self.count + 1)
        self.last_rt, self.last_accepted, self.last_stamp = sample.rt_ns, sample.status.accepted, sample.accepted_stamp_ns
        return True


class BasePort:
    def __init__(self, node):
        self.node = node
        self.root = Path(os.environ['V18_ROOT'])
        self.cli = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.cli.setblocking(False)
        self.cli.bind(os.environ['V18_OPERATOR'])
        self.child = self.link = None
        self.owner = None
        self.joined_epoch = None
        self.closing = False
        self.state = {}
        self.input_stamp = None
        self.watched_until = 0.
        self.paused = False
        self.stop_state = None
        self.recovery = None
        self.request_at = None
        self.start()
        node.create_timer(.02, self.poll)

    def start(self):
        self.state = dict(phase='starting')
        self.request_at = None
        self.owner = None
        self.link, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.link.setblocking(False)
        try:
            self.child = subprocess.Popen(['bash', str(self.root/'base_io'), str(peer.fileno())],
                                          pass_fds=(peer.fileno(),), stdin=subprocess.DEVNULL)
        except OSError as exc:
            self.disconnect(str(exc))
        finally:
            peer.close()

    def disconnect(self, reason):
        self.recovery = None
        self.closing = True
        if self.link is not None:
            self.link.close()
            self.link = None
        self.owner = None
        if self.stop_state=='stopping' or self.request_at is not None:
            self.stop_state='unconfirmed'
        self.state = dict(phase='offline', fault=reason)
        self.node.get_logger().error('底盘离线，停车未确认，请检查底盘并重新启动整机控制。'+reason)

    def send(self, op, stamp=0., velocity=(0.,0.), idle_until=0.):
        if self.link is None:
            return
        try:
            if op in ('arm','stop','receipt_stop'):
                self.request_at=time.monotonic()
            self.link.send(json.dumps((op,self.owner,stamp,*velocity,self.request_at,idle_until),allow_nan=False).encode())
        except (OSError, ValueError) as exc:
            self.disconnect(str(exc))

    def poll(self):
        if self.link is not None:
            try:
                for _ in range(8):
                    data = self.link.recv(4096)
                    if not data:
                        self.disconnect('驱动通道退出')
                        break
                    state = json.loads(data)
                    if state['phase'] != self.state.get('phase'):
                        label = {'ready':'已就绪','waiting':'等待新鲜反馈',
                                 'armed':'已使能','arming':'等待使能回执','neutral':'等待使能后的新输入和静止反馈',
                                 'drive_wait':'指令间断，正在停车，等停稳及新指令',
                                 'input_wait':'保持零速，等待有效输入',
                                 'fault':'故障','standby':'确认待机','stopping':'正在停车'}
                        if (self.joined_epoch is not None and self.joined_epoch==self.node.control_epoch
                                and state.get('rejoin_epoch')!=self.joined_epoch):
                            label['ready']='已停稳，核对上身回执' if self.recovery else '已停用，请检查停车原因'
                        if state.get('last_brake',{}).get('reason')=='motion_gap':
                            label['drive_wait']='CAN 速度反馈间断，已请求停车，等待停稳和新指令'
                        if self.state.get('phase')=='drive_wait' and state['phase']=='armed':
                            label['armed']='已确认静止，恢复接收新指令'
                        if self.state.get('phase')=='input_wait' and state['phase']=='armed':
                            label['armed']='输入已恢复'
                        self.node.get_logger().info('底盘 '+label.get(state['phase'],state['phase'])+' '+state.get('fault',''))
                    if state['phase']=='fault' and self.state.get('phase')!='fault':
                        self.recovery=None
                        self.closing=True
                    self.state = state
                    if self.request_at is not None and state['at'] >= self.request_at:
                        if state['phase']=='fault':
                            self.stop_state='unconfirmed'
                            self.owner=None
                        elif state['phase']=='ready' and state['ack']>=self.request_at:
                            # A brief input expiry can relinquish CAN while V18
                            # stays active. Only its confirmed stop permits a new join.
                            if self.recovery is None and state.get('rejoin_epoch') is not None and state['rejoin_epoch']==self.joined_epoch:
                                self.joined_epoch=None
                            self.owner=self.request_at=None
                            self.stop_state='confirmed'
                        elif state['phase'] in ('stopping','standby'):
                            self.owner=None
                            self.stop_state='stopping'
            except BlockingIOError:
                pass
            except (OSError, ValueError, KeyError) as exc:
                self.disconnect(str(exc))
        if (self.owner is not None or self.stop_state=='stopping') and self.link is not None and not self.linked:
            self.disconnect('反馈中断')
        try:
            for _ in range(8):
                line = self.cli.recv(128)
                if line == b'shutdown':
                    self.closing=True
                    self.stop()
                elif line.startswith(b'base ') and line[5:].isdigit() and self.recovery:
                    r = self.recovery
                    sent = int(line[5:]) / 1e9
                    if r.prompt and r.prompt < sent <= time.monotonic() < sent + .5:
                        r.confirmed_at = self.node._now()
        except BlockingIOError:
            pass

    @property
    def linked(self):
        return self.link is not None and 0 <= time.monotonic()-self.state.get('at',-1.) < .20

    def receipt_timeout(self, sample, epoch):
        if self.owner != epoch or self.closing or not self.linked:
            self.stop()
            return
        self.input_stamp = None
        self.stop_state = 'stopping'
        self.send('receipt_stop')
        self.owner = None
        if self.link is not None:
            self.recovery = ReceiptRecovery(epoch, sample.identity, self.request_at, sample.rt_ns,
                                            sample.status.accepted, sample.accepted_stamp_ns)
            self.node.get_logger().warning('底盘 上身回执超时，正在停车并等待恢复')

    def check_recovery(self, epoch, sample, fresh, neutral, stamp):
        r = self.recovery
        if r is None:
            return
        now = time.monotonic()
        if (epoch != r.epoch or self.closing or not self.linked or self.stop_state == 'unconfirmed'
                or not r.observe(sample, now, fresh)):
            self.recovery = None
            self.node.get_logger().warning('底盘 恢复条件失效，需要重新接管')
            return
        if self.stop_state != 'confirmed' or r.count < 3:
            return
        if (self.state.get('receipt_stop') != r.token or self.state.get('ack') != r.token
                or self.state.get('phase') != 'ready' or not self.state.get('still')):
            self.recovery = None
            self.node.get_logger().warning('底盘 停车回执或静止证据不匹配，需要重新接管')
            return
        if stamp is None:
            return
        if not neutral:
            r.prompt = r.confirmed_at = 0.
        elif not r.prompt:
            r.prompt = now
            self.node.get_logger().info('底盘 已停稳且回执正常。保持摇杆回中，输入 base 回车确认恢复')
        elif r.confirmed_at and stamp > r.confirmed_at:
            if 0 <= self.node._now() - r.confirmed_at < .5:
                self.joined_epoch = None
                self.recovery = None
                self.node.get_logger().info('底盘 收到新的回中输入，重新核对驾驶模式')
            else:
                r.prompt = r.confirmed_at = 0.

    def pause_input(self):
        self.input_stamp=None
        if self.owner is not None and not self.paused:
            self.send('pause')
            self.paused=True

    def watch_input(self, until):
        # Fresh RT observations can keep a stopped session alive only up
        # to the ORIGINAL controller deadline. They never count as VR input.
        if (self.owner is not None and self.input_stamp is not None
                and until>self.watched_until):
            self.watched_until=until
            self.send('watch',self.input_stamp,idle_until=until)

    def park(self, cmd, until):
        # Home cannot acknowledge neutral or queue a turn.
        if self.owner is None:
            return
        if cmd and cmd[1] is None:
            self.stop()
        elif cmd:
            self.input_stamp,self.watched_until=cmd[0],until
            self.send('park',self.input_stamp,idle_until=until)
        elif not self.paused:
            self.input_stamp=None
            self.send('park')
        else:
            # A feedback update can follow an accepted pair independently.
            # A watch never advances the last operator timestamp in Drive.
            self.watch_input(until)
        self.paused=True

    def submit(self, stamp, velocity, epoch, idle_until=0., *, body_only=False):
        if self.closing or self.recovery is not None:
            return
        if velocity is None:
            self.pause_input()
            return
        if self.owner is None:
            # Join once on a valid centred operator sample. A confirmed
            # brief input gap is the only same-epoch rejoin.
            if (epoch is None or self.joined_epoch == epoch
                    or self.stop_state not in (None, 'confirmed')
                    or any(velocity) or body_only or not time.monotonic() < idle_until
                    or not self.linked or self.state.get('phase') != 'ready'
                    or not self.state.get('still')):
                return
            self.stop_state = None
            self.owner = self.joined_epoch = epoch
            self.send('arm', stamp)
        if self.owner == epoch and self.owner is not None:
            eligible = idle_until > time.monotonic()
            self.input_stamp=stamp if eligible else None
            self.watched_until=idle_until if eligible else 0.
            self.paused=False
            self.send('body' if body_only else 'frame',stamp,velocity,
                      idle_until if eligible else 0.)

    def stop(self):
        self.recovery = None
        self.input_stamp=None
        if self.owner is not None:
            self.stop_state='stopping'
            self.send('stop')
        self.owner = None

    def close(self):
        self.stop()
        self.send('close')
        self.cli.close()
        if self.link is not None:
            self.link.close()
            self.link = None
        if self.child is not None:
            try:
                self.child.wait(timeout=4.)
            except subprocess.TimeoutExpired:
                self.child.terminate()
                self.child.wait(timeout=2.)

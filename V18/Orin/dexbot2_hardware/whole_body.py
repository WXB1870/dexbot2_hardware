"""V18 owns input, authority and state. The CAN worker only executes this epoch."""
import json
import os
from pathlib import Path
import socket
import subprocess
import time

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
        self.rejoin_after = None
        self.closing = False
        self.state = {}
        self.input_stamp = None
        self.watched_until = 0.
        self.paused = False
        self.stop_state = None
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
            if op in ('arm','stop'):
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
                    if state.get('need_center') and not self.state.get('need_center'):
                        self.node.get_logger().info('底盘输入中断，停稳后请回中摇杆，再重新推动。')
                    if state['phase'] != self.state.get('phase'):
                        label = {'ready':'已就绪','waiting':'等待新鲜反馈',
                                 'armed':'已使能','arming':'等待使能回执','neutral':'等待使能后的新输入和静止反馈',
                                 'drive_wait':'指令间断，正在停车，等停稳及新指令',
                                 'input_wait':'保持零速，等待有效输入',
                                 'fault':'故障','standby':'确认待机','stopping':'正在停车'}
                        if (self.joined_epoch is not None and self.joined_epoch==self.node.control_epoch
                                and state.get('rejoin_epoch')!=self.joined_epoch):
                            label['ready']='已停用，请检查停车原因'
                        if state.get('last_brake',{}).get('reason')=='motion_gap':
                            label['drive_wait']='CAN 速度反馈间断，已请求停车，等待停稳和新指令'
                        if self.state.get('phase')=='drive_wait' and state['phase']=='armed':
                            label['armed']='已确认静止，恢复接收新指令'
                        if self.state.get('phase')=='input_wait' and state['phase']=='armed':
                            label['armed']='输入已恢复'
                        self.node.get_logger().info('底盘 '+label.get(state['phase'],state['phase'])+' '+state.get('fault',''))
                    if state['phase']=='fault' and self.state.get('phase')!='fault':
                        self.closing=True
                    self.state = state
                    if self.request_at is not None and state['at'] >= self.request_at:
                        if state['phase']=='fault':
                            self.stop_state='unconfirmed'
                            self.owner=None
                        elif state['phase']=='ready' and state['ack']>=self.request_at:
                            # A brief input expiry can relinquish CAN while V18
                            # stays active. Only its confirmed stop permits a new join.
                            if state.get('rejoin_epoch') is not None and state['rejoin_epoch']==self.joined_epoch:
                                self.joined_epoch=None
                                self.rejoin_after=time.time()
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
                # The console only signals whole-session shutdown.
                if line == b'shutdown':
                    self.closing=True
                    self.stop()
        except BlockingIOError:
            pass

    @property
    def linked(self):
        return self.link is not None and 0 <= time.monotonic()-self.state.get('at',-1.) < .20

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
        if self.closing:
            return
        if velocity is None:
            self.pause_input()
            return
        if self.owner is None:
            # Never use a neutral queued before the driver confirmed standby.
            if getattr(self,'rejoin_after',None) is not None and stamp <= self.rejoin_after:
                return
            if (epoch is None or self.joined_epoch == epoch
                    or self.stop_state not in (None, 'confirmed')
                    or any(velocity) or body_only or not time.monotonic() < idle_until
                    or not self.linked or self.state.get('phase') != 'ready'
                    or not self.state.get('still')):
                return
            self.rejoin_after = None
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

"""Explicit Linux SocketCAN transport; no sends on open, receive, or close."""
import json
import socket
import struct
import subprocess
import sys
import time

from bindu_hardware.tracer_clock import ClockAlignment

from bindu_hardware.tracer import SYSTEM_ID,MOTION_ID,COMMAND_ID,MODE_ID


class SocketCanTransport:
    def __init__(self, config, *, command_enabled=False):
        if sys.platform != 'linux':
            raise RuntimeError('TRACER_SOCKETCAN_REQUIRES_LINUX')
        self.sock = self.lock = None
        self.command_enabled = command_enabled
        self.discard_stale = True  # No motion ownership during construction.
        self.tx_count = 0
        self.clock = ClockAlignment() if config.rx_timestamp_mode == 'gs_usb_hardware' else None
        self.pending = None
        try:
            info = json.loads(subprocess.check_output(
                ['ip','-details','-json','link','show',config.interface],text=True,timeout=3))[0]
            link = info['linkinfo']
            if (link['info_kind'] != 'can' or link['info_data']['bittiming']['bitrate'] != config.bitrate
                    or 'UP' not in info['flags']):
                raise RuntimeError('TRACER_CAN_INTERFACE_CONFIG')
            if command_enabled:
                self.lock = socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
                self.lock.bind('\0bindu-tracer-writer-'+config.interface)
            self.sock = socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
            # CAN_ERR_FLAG in a receive mask selects the error-frame path;
            # ordinary SFF filters must only constrain EFF/RTR and the 11-bit ID.
            filters = b''.join(struct.pack('=II',i,0xC00007FF) for i in (SYSTEM_ID,MOTION_ID,COMMAND_ID,MODE_ID))
            self.sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FILTER,filters)
            self.sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_RECV_OWN_MSGS,0)
            self.sock.setsockopt(socket.SOL_CAN_RAW,2,struct.pack('=I',0x1FFFFFFF))  # CAN_RAW_ERR_FILTER
            if self.clock is not None:
                # This Jetson's gs_usb compat driver corrupts skb->tstamp.
                # Reuse the existing odometer's RAW_HARDWARE clock path.
                self.sock.setsockopt(socket.SOL_SOCKET,37,4|8|16|64)
            else:
                self.sock.setsockopt(socket.SOL_SOCKET,35,1)
            self.sock.setsockopt(socket.SOL_SOCKET,40,1)  # SO_RXQ_OVFL
            self.sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,262144)
            self.sock.bind((config.interface,))
            self.sock.setblocking(False)
            if self.clock is not None:
                end=time.monotonic()+15.
                while self.clock.offset is None and time.monotonic()<end:
                    frame=self.receive()
                    if frame is not None:
                        self.pending=frame
                    time.sleep(.001)
                if self.clock.offset is None:
                    raise RuntimeError('TRACER_RX_CLOCK_CALIBRATION_TIMEOUT')
        except Exception:
            self.close()
            raise

    def set_receive_active(self, active):
        self.discard_stale = not (self.command_enabled and active)

    def receive(self):
        if self.pending is not None:
            age = time.time() - self.pending[2]
            if age < 0:
                return None
            frame,self.pending=self.pending,None
            if not self.discard_stale or self.clock is None or age <= .1:
                return frame
        for _ in range(64):
            try:
                raw,ancillary,flags,address = self.sock.recvmsg(16,256)
            except BlockingIOError:
                return None
            if len(raw)!=16 or flags & (socket.MSG_TRUNC|socket.MSG_CTRUNC):
                raise RuntimeError('TRACER_CAN_TRUNCATED')
            stamp = None
            for level,kind,data in ancillary:
                if level!=socket.SOL_SOCKET:
                    continue
                if kind==40 and struct.unpack('=I',data[:4])[0]:
                    raise RuntimeError('TRACER_CAN_RX_QUEUE_DROPPED')
                if self.clock is not None and kind==37:
                    values=struct.unpack('@6l',data[:48])
                    stamp=values[4]+values[5]*1e-9
                elif self.clock is None and kind==35:
                    sec,nsec=struct.unpack('=qq',data[:16]);stamp=sec+nsec*1e-9
            if stamp is None:
                raise RuntimeError('TRACER_SOURCE_RX_TIMESTAMP_REQUIRED')
            identifier,size,payload = struct.unpack('=IB3x8s',raw)
            if size>8:
                raise RuntimeError('TRACER_CAN_DLC')
            if self.clock is not None:
                # V18 has a command owner and separate speed/status deadlines.
                # Map buffered timestamps unchanged. The decoder owns freshness.
                stamp = self.clock.observe(stamp, time.time(), time.monotonic(),
                                           allow_buffered=self.command_enabled,
                                           discard_stale=self.discard_stale)
                if stamp is None:
                    continue
            frame=identifier,payload[:size],stamp
            # Preserve a mapped timestamp a few milliseconds in the future;
            # wait for it instead of stamping the point at reception time.
            if stamp>time.time():
                self.pending=frame
                return None
            return frame
        return None

    def send(self, identifier, data):
        if not self.command_enabled:
            raise RuntimeError('TRACER_TRANSPORT_READ_ONLY')
        if identifier not in (COMMAND_ID,MODE_ID) or len(data) not in (1,8):
            raise ValueError('TRACER_TX_FRAME')
        raw = struct.pack('=IB3x8s',identifier,len(data),data)
        if self.sock.send(raw)!=len(raw):
            raise OSError('TRACER_PARTIAL_CAN_WRITE')
        self.tx_count += 1

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None
        if self.lock is not None:
            self.lock.close()
            self.lock = None

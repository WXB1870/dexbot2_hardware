"""Observe an existing diagnostics topic. No control subscription or publisher."""
import json
import math
import os
from pathlib import Path
import sys
import time


def number(obj, key):
    value = obj.get(key)
    if type(value) in (int, float) and math.isfinite(value):
        return value


def ms(obj, key):
    val = number(obj, key)
    return round(val * 1000, 2) if val is not None else None


class GapLog:
    """Use source intervals. No subtraction between browser and Orin clocks."""
    def __init__(self, run, sink):
        self.run, self.sink = run, sink
        self.last = self.seq = None
        self.source = None
        self.missed = 0
        self.reported = None

    def idle(self):
        # A session may never deliver a recovery sample. This is a log
        # timestamp only, independent of all input and actuator deadlines.
        now = time.time()
        if self.last != self.reported and now - self.last >= .5:
            self.sink(dict(t=now,event='no_new_timing',last_handler=self.last,
                           seq=self.seq,observer_missed=self.missed))
            self.reported = self.last

    def observe(self, data):
        if not isinstance(data, dict) or data.get('run_id') != self.run:
            return
        stage, stamp = data.get('stage'), number(data,'stamp')
        if stamp is None:
            return
        seq = number(data,'seq')
        row = dict(t=stamp, event=stage, seq=seq,
                   poll_ms=ms(data,'ros_poll_interval_max_s'),
                   health_queue_ms=ms(data,'health_sink_queue_age_s'),
                   health_overflows=number(data,'health_queue_overflows'),
                   health_drops=number(data,'health_delivery_dropped'))
        if stage == 'controller_timing':
            first = self.source != data.get('source_id') or self.last is None
            if not first and self.seq is not None and seq is not None:
                self.missed += max(0, seq-self.seq-1)
            self.last, self.seq, self.source = stamp, seq, data.get('source_id')
            if not first and (number(data,'server_controller_interval_s') or 0) <= .1:
                return
            client = data.get('client') or {}
            row.update(event='first' if first else 'gap',
                       server_ms=ms(data,'server_controller_interval_s'),
                       client_ms=ms(data,'client_controller_interval_s'),
                       excess_ms=ms(data,'transport_interval_excess_s'),
                       buffered=number(client,'buffered_bytes'),xr_ms=number(client,'xr_max_ms'),
                       browser_loop_ms=number(client,'loop_max_ms'))
            for key in ('page_visibility','xr_visibility'):
                if client.get(key) in ('visible','visible-blurred','hidden','prerender'):
                    row[key] = client[key]
        elif stage == 'websocket_handler':
            sock = data.get('socket') or {}
            row.update(last_handler=number(data,'last_event_stamp'),
                       event_loop_ms=ms(data,'event_loop_delay_max_s'),
                       clients=number(data,'websocket_clients'),rtt_ms=ms(sock,'rtt_s'),
                       retransmissions=number(sock,'total_retransmissions'),
                       tx_bytes=number(sock,'bytes_sent'),rx_bytes=number(sock,'bytes_received'),
                       tx_pending=number(sock,'notsent_bytes'),
                       rx_out_of_order=number(sock,'received_out_of_order_packets'),
                       rx_age_ms=ms(sock,'last_data_received_age_s'))
        elif stage == 'ros_input_publish':
            row.update(input_interval_ms=ms(data,'event_interval_s'),
                       skipped=number(data,'skipped_events'),
                       to_ros_ms=ms(data,'receiver_to_ros_age_s'))
        elif stage == 'ros_input_publish_duration':
            row.update(publish_ms=ms(data,'publish_wall_s'))
        else:
            return
        row['observer_missed'] = self.missed
        self.sink({k:v for k,v in row.items() if v is not None})

    def message(self, msg):
        try:
            self.observe(json.loads(msg.data))
        except (ValueError, TypeError, OverflowError, AttributeError):
            return


def main(run, namespace=''):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    os.nice(5)
    rclpy.init(args=[])
    node = rclpy.create_node('v18_input_gaps', namespace=namespace or '/',
                             enable_rosout=False, start_parameter_services=False)
    folder = Path.home()/'.ros'/'log'
    folder.mkdir(exist_ok=True,parents=True)
    name = folder / f'v18-input-{time.time_ns()}.jsonl'
    try:
        with os.fdopen(os.open(name, os.O_EXCL|os.O_WRONLY|os.O_CREAT, 0o600),'w',1) as out:
            def write(row):
                print(json.dumps(row,allow_nan=False,separators=(',',':')),file=out)
            gaps = GapLog(run,write)
            node.create_subscription(String,'teleop/vr/health',gaps.message,
                QoSProfile(depth=128,reliability=ReliabilityPolicy.BEST_EFFORT))
            node.create_timer(.5, gaps.idle)
            write(dict(event='ready',t=time.time()))
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main(*sys.argv[1:])

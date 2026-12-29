"""Asynchronous local timing trace. The motion loop never waits for file I/O."""
import atexit
import json
import os
from pathlib import Path
from queue import Queue, Full
from threading import Thread
import time

_enabled = os.getenv('DEXBOT2_TIMING_TRACE') == '1'
_queue = Queue(maxsize=16384) if _enabled else None
_thread = None
_dropped = 0

def _write():
    path = Path.home() / 'dexbot2-runs' / ('timing-%d-%d.jsonl' % (int(time.time()), os.getpid()))
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', buffering=1) as out:
        while True:
            row = _queue.get()
            if row is None:
                return
            out.write(json.dumps(row, separators=(',', ':')) + '\n')

def _finish():
    try:
        _queue.put_nowait(None)
    except Full:
        return
    _thread.join(timeout=1)

def mark(stage, stamp=0., **details):
    global _thread, _dropped
    if not _enabled:
        return
    if _thread is None:
        _thread = Thread(target=_write, daemon=True)
        _thread.start()
        atexit.register(_finish)
    try:
        _queue.put_nowait(dict(stage=stage, stamp=stamp, mono_ns=time.monotonic_ns(),
                               wall_ns=time.time_ns(), dropped=_dropped, **details))
    except Full:
        _dropped += 1

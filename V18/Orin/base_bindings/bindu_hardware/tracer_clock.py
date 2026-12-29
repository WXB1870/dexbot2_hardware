"""Causal gs_usb hardware-clock mapping reused from readonly odometry 9b3fc5d6048a.
Source SHA256: 23ae8558f4ab762a16f6b00ebb3a9661ba6e8ede5b046fe9f8c88897a2c306e8.
Absolute sensor/USB delay remains uncalibrated; no receive-time restamping.
"""
from collections import deque
import math
import statistics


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

    def observe(self, source, wall, mono, *, allow_buffered=False, discard_stale=False):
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
        if self.last_stamp is not None and stamp <= self.last_stamp:
            raise ValueError('Mapped source time regressed; restart required')
        if discard_stale and age > max_age:
            # A receive-only reader can drain an old frame without updating
            # the accepted timestamp or training the clock on scheduler delay.
            return None
        if not -0.01 <= age <= max_age:
            raise ValueError('Stale/future hardware observation; not restamped '
                             '(age_ms=%.3f, host_seconds_per_hw_second=%.9f, limit_ms=%.0f)' %
                             (age*1000, self.scale, max_age*1000))
        self.last_stamp = stamp
        # Guard the current frame BEFORE updating the mapping. Frames older
        # than 30 ms may be published if still valid, but never train the clock.
        if age <= .03:
            self.track(source, mono)
            self.history.append((source, wall, mono))
        while self.history and mono-self.history[0][2] > 30.:
            self.history.popleft()
        return stamp

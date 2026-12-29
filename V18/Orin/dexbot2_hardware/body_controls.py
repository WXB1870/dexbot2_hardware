"""V18 body targets and operator controls."""
import math

class BodyControls:
    DEADZONE = .12
    MIN_RATE = math.radians(2)
    MAX_RATE = math.radians(14)
    TRACKING_LIMIT = math.radians(5.)
    # Planning budget is separate from the tracking threshold.
    PLAN_LEAD = math.radians(8.)
    EASE_TIME = .15
    # Only lower body and torso retract pending targets on stick release.
    RELEASE_TAPER = {'datui_joint': .30, 'qugan_joint': .16}
    STOP_RESERVE = math.radians(.25)
    # RT lead clamp. Allow one feedback count.
    SATURATED = TRACKING_LIMIT - math.radians(360 / 262144)

    @classmethod
    def stick_rate(cls, u):
        """Signed rad/s per axis. The minimum applies only outside the dead zone."""
        if not math.isfinite(u) or abs(u) > 1:
            raise ValueError('BODY_STICK_RANGE')
        if abs(u) <= cls.DEADZONE:
            return 0.
        proportion = (abs(u) - cls.DEADZONE) / (1. - cls.DEADZONE)
        return math.copysign(cls.MIN_RATE + (cls.MAX_RATE-cls.MIN_RATE)*proportion, u)

    def __init__(self, profile, posture):
        self.profile = profile
        self.names = tuple(profile.groups['waist']) + tuple(profile.groups['head'])
        self.home = {**posture, **dict.fromkeys(self.names, 0.)}
        self.reset()

    def reset(self):
        self.neutral = False
        self.selector = 0
        self.armed = False
        self.since = None
        self.suppress = False
        self.last = None
        self.homing = False
        self.axes = {}
        self.reset_ramp()

    @property
    def mode(self):
        return self.selector, self.homing, self.suppress

    @staticmethod
    def input_error(f):
        if not f.valid:
            return 'VR_TRACKING_INVALID:' + f.side
        if f.mapping != 'whole_body_v1' or f.stop or f.init or (f.side == 'right' and f.buttons & 2):
            return 'BODY_INPUT_INVALID_OR_STOP'
        if f.side == 'right' and (len(f.stick) != 2 or not all(abs(x) <= 1 for x in f.stick)):
            return 'VR_STICK_INVALID:right'

    @classmethod
    def centered(cls, right):
        return len(right.stick) == 2 and all(abs(v) <= cls.DEADZONE for v in right.stick)

    @classmethod
    def released(cls, frame):
        return (not frame.buttons and 0 <= frame.grip < .3 and 0 <= frame.trigger <= .02
                and cls.centered(frame))

    @classmethod
    def operator_input(cls, left, right):
        """Only for pairs already accepted by the V18 stream."""
        stick = left.stick
        velocity = None
        if len(stick) == 2 and all(math.isfinite(x) and abs(x) <= 1 for x in stick):
            def axis(v):
                return math.copysign(max(0., abs(v)-cls.DEADZONE)/(1.-cls.DEADZONE), v)
            velocity = -axis(stick[1]), -axis(stick[0])
        if right.buttons == 16 and velocity is not None:
            velocity=(0.,0.)
        hand = None
        if (not right.buttons and cls.centered(right)
                and all(type(f.trigger) in (float,int) and 0 <= f.trigger <= 1 for f in (left,right))):
            hand = (left.trigger, right.trigger)
        return min(left.stamp, right.stamp), velocity, hand

    def apply(self, left, right):
        """Consume the validated pair, with motion masked if held."""
        if self.last is not None and (right.stamp < self.last or right.stamp - self.last > .25):
            self.reset()
        self.last = right.stamp
        self.axes = {}
        centered = self.centered(right)
        released = max(left.grip, right.grip) < .3
        selector = left.buttons & 3
        if right.buttons & (4|8|16):
            self.neutral=False
            self.armed=False
            self.since=None
            self.homing=False
            return
        if right.buttons & 1:
            self.suppress = True
            self.neutral = False
            if not released or selector or not centered:
                self.armed = False
            if self.armed and self.since is None:
                self.since = right.stamp
            self.homing = self.armed and right.stamp - self.since >= .5
            return
        self.since = None
        self.homing = False
        self.armed = released and not selector and centered
        if self.suppress and self.armed:
            self.suppress = False
        if self.selector != selector:
            self.neutral = False
            self.selector = selector
        if centered:
            self.neutral = True
        if self.suppress or not self.neutral or selector == 3:
            return
        x,y = right.stick
        if selector:
            self.axes['datui_joint' if selector == 1 else 'qugan_joint'] = y
        else:
            self.axes = {'bozi_joint': -x, 'toubu_joint': y}

    def reset_ramp(self):
        self.committed_at = None
        self.ramp = {}
        self.moving = {}

    def plan_stick(self, now, source_dt, *, reference=None, feedback=None):
        # Integrate once per new observation. Never repay time lost in a stall.
        elapsed = source_dt if self.committed_at is None else now - self.committed_at
        dt = min(.05, elapsed)
        if dt <= 0:
            raise ValueError('BODY_CLOCK')
        plan = {}
        for n, u in self.axes.items():
            request = self.stick_rate(u)
            if not request:
                continue
            old, accel = self.ramp.get(n, (0., 0.))
            if old * request <= 0 or elapsed > .1:
                old = accel = 0.
            limits = self.profile.joint_dynamics[n]
            accel = min(limits['acceleration'], accel + limits['jerk'] * dt)
            # Ease into motion. Immediately drop excess speed on stick reduction.
            speed = min(abs(request), abs(old) + accel * dt)
            plan[n] = (math.copysign(speed, request), accel if speed < abs(request) else 0.)
        if feedback is not None and elapsed <= .1:
            # Only retract a previously admitted joystick increment. Never follow
            # disturbances from rest, nor carry a braking request across a gap.
            for n, sign in self.moving.items():
                if n in plan:
                    continue
                pos = (feedback.positions or {}).get(n, math.nan)
                if (reference[n] - pos) * sign > self.STOP_RESERVE + math.radians(.005):
                    plan[n] = (0., 0.)
        return dt, plan

    def commit_stick(self, now, dt, plan, reference, candidate):
        self.committed_at = now
        self.ramp = {}
        previous, self.moving = self.moving, {}
        for n, (rate, accel) in plan.items():
            accepted = (candidate[n] - reference[n]) / dt
            if rate == 0.:
                if accepted * previous.get(n, 0.) < -1e-8:
                    self.moving[n] = previous[n]
            elif accepted * rate > 0:
                if n in self.RELEASE_TAPER:
                    self.moving[n] = math.copysign(1., rate)
                self.ramp[n] = (accepted, accel if abs(accepted-rate) < 1.e-8 else 0.)
            elif n in previous and rate * previous[n] > 0:
                self.moving[n] = previous[n]

    def _stick_step(self, n, goal, rate, dt, feedback):
        lo, hi = self.profile.limits[n]
        cap = min(self.MAX_RATE, self.profile.speed(n), self.profile.max_speed)
        actual = feedback.positions[n]
        if rate == 0.:
            # On release only shorten the remaining path. Leave room for braking
            # and never command past the measured position in the other direction.
            sign = self.moving[n]
            excess = (goal - actual) * sign - self.STOP_RESERVE
            taper = self.RELEASE_TAPER[n]
            return -sign * min(cap * dt, max(0., excess) * min(1., dt / taper))

        sign = math.copysign(1., rate)
        # Count both pending travel and RT lag. An operator reversal is free to
        # reduce either error. Approach each position limit along the same ramp.
        ahead = max((goal - actual) * sign, (feedback.reference[n] - actual) * sign)
        room = hi - goal if sign > 0 else goal - lo
        budget = max(0., min(room, self.PLAN_LEAD - ahead))
        return sign * min(abs(rate), cap, budget / self.EASE_TIME) * dt

    def targets(self, reference, arm_goal, dt, *, feedback=None, plan=None):
        if not 0 < dt <= .1 or reference.keys() != self.home.keys():
            raise ValueError('BODY_LAYOUT_OR_TIME')
        result = dict(reference)
        saturated = {}
        if feedback is not None:
            for n in self.names:
                csp = (feedback.reference or {}).get(n, math.nan)
                actual = (feedback.positions or {}).get(n, math.nan)
                if not all(map(math.isfinite, (reference[n], csp, actual))):
                    raise ValueError('DEXBOT2_INVALID_BODY_FEEDBACK:' + n)
                lag = csp - actual
                if abs(lag) >= self.SATURATED:
                    saturated[n] = (csp, lag)
                    # Drop queued travel in the blocked direction before integrating
                    # so stick release and reversal do not have to undo it first.
                    if (result[n] - csp) * lag > 0:
                        result[n] = csp
        if self.homing:
            delta = {n: q-result[n] for n,q in self.home.items()}
            scale = min([1.] + [dt * min(self.profile.speed(n), self.profile.max_speed,
                                             math.radians(10 if n in self.names else 20))
                                 / abs(d) for n,d in delta.items() if d])
            for n,d in delta.items():
                result[n] += scale*d
        elif not self.suppress:
            result.update(arm_goal)
            if plan is not None and feedback is not None:
                for n, (rate, _) in plan.items():
                    step = self._stick_step(n, result[n], rate, dt, feedback)
                    lo, hi = self.profile.limits[n]
                    result[n] = min(hi, max(lo, result[n] + step))
            else:
                for n,u in self.axes.items():
                    rate = self.stick_rate(u) if plan is None else plan.get(n, (0.,))[0]
                    cap = min(self.profile.speed(n), self.profile.max_speed)
                    lo,hi = self.profile.limits[n]
                    result[n] = min(hi,max(lo,result[n]+dt*max(-cap, min(cap, rate))))
        for n,(csp,lag) in saturated.items():
            if (result[n] - csp) * lag > 0:
                result[n] = csp
            lo,hi = self.profile.limits[n]
            result[n] = min(hi, max(lo, result[n]))
        return result

"""Position-only arm targets, in model radians. No estimate of controller velocity."""
import math


def close_position_loop(groups, limits, speed, previous, planned, reference, measured, dt, tracking_limit,
                        *, arm_profile=None):
    """Shorten outward steps when the motor lags RT, independently per arm.

    Scale the entire arm increment, retaining the QP direction. There is no
    integral state and no extrapolation past the QP solution. The caller only
    commits a corrected point after checking the combined full-body path.
    """
    if not (0. < dt <= .1 and math.isfinite(tracking_limit) and tracking_limit > 0.):
        raise ValueError('DEXBOT2_POSITION_INTERVAL')
    output = dict(planned)
    if arm_profile is not None:
        rt_speed, rt_accel = arm_profile
        if (not math.isfinite(rt_speed) or not math.isfinite(rt_accel) or rt_speed < 0. or rt_accel < 0.
                or (rt_speed == 0.) != (rt_accel == 0.)):
            raise ValueError('DEXBOT2_RT_PROFILE_INVALID')
        # RT uses a/v as its proportional gain. Budget one time constant
        # of travel, never more than the existing per-arm tracking bound.
        horizon = min(.5, rt_speed / rt_accel) if rt_speed else 0.
    for names in groups:
        factor = 1.
        for n in names:
            start, goal = previous[n], planned[n]
            rt = (reference or {}).get(n, math.nan)
            real = (measured or {}).get(n, math.nan)
            lo, hi = limits[n]
            if (not all(map(math.isfinite, (start, goal, rt, real, speed[n])))
                    or not all(lo-1.e-8 <= a <= hi+1.e-8 for a in (start, goal, rt, real))
                    or speed[n] <= 0.):
                raise ValueError('DEXBOT2_POSITION_FEEDBACK:' + n)
            gap = rt - real
            delta = goal - start
            if delta:
                cap = speed[n] if arm_profile is None else min(speed[n], rt_speed)
                factor = min(factor, cap * dt / abs(delta))
            # Only reduce an increment pushing farther ahead of the drive.
            # Leave approaches to RT, reversals and stationary holds alone.
            if delta * gap > 0. and (goal - rt) * gap > 0.:
                # During confirmation the previous formula would turn negative.
                # Do not turn a blocked outward step into a reverse command.
                factor = min(factor, 1. - min(1., abs(gap) / tracking_limit) ** 4)
        for n in names:
            output[n] = previous[n] + factor * (planned[n] - previous[n])
        if arm_profile is not None:
            # Also bound an existing queued target on a downshift or zero
            # speed request. Project from the actual RT reference, never from
            # a guessed measured velocity. The guard checks this new point.
            fraction = 1.
            for n in names:
                ahead = abs(output[n] - reference[n])
                budget = min(tracking_limit, min(rt_speed, speed[n]) * horizon)
                if ahead > budget:
                    fraction = min(fraction, budget / ahead)
            if fraction < 1.:
                for n in names:
                    output[n] = reference[n] + fraction * (output[n] - reference[n])
    return output

#pragma once

#include <algorithm>
#include <cmath>

namespace robot_ipc {

/* Online point-to-point setpoint generator. Velocity is continuous across
 * ordinary target edits, with bounded acceleration and braking distance.
 * The caller still owns position/feedback limits and must reset on a clamp. */
struct AccelLimitedProfile {
    double velocity = 0.0;

    void reset() noexcept { velocity = 0.0; }

    double advance(double position, double goal, double max_speed,
                   double max_accel, double dt) noexcept {
        if (max_speed == 0.0) {
            reset();
            return position;
        }
        const double error = goal - position;
        if (std::abs(error) <= 1e-8 && std::abs(velocity) <= max_accel * dt) {
            velocity = 0.0;
            return goal;
        }
        /* Proportional braking makes velocity taper before the endpoint,
         * avoiding the abrupt velocity reset of a bang-bang profile. */
        const double desired_speed = std::clamp((max_accel / max_speed) * error,
                                                -max_speed, max_speed);
        velocity += std::clamp(desired_speed - velocity, -max_accel * dt, max_accel * dt);
        return position + velocity * dt;
    }
};

} // namespace robot_ipc

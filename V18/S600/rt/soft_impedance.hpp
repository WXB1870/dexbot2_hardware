#pragma once
#include "velocity_feedback.hpp"
#include "accel_limited_profile.hpp"
#include <limits>
namespace robot_ipc {
// Software torque overlay, not firmware 0x60FB gains. Bounded conservative
// commissioning values; not a certified collaborative/safety-rated controller.
struct SoftImpedance {
    std::array<double, ARM_N> reference{}, kp{}, kd{}, tau{};
#ifdef ARM_CSP_ALL_SWITCH_PROBE
    std::array<AccelLimitedProfile, ARM_N> motion{};
    // Drive-CSP candidate profile limits (rad/s, rad/s^2); set by the RT owner.
    double csp_speed = 2.0 * RAD, csp_accel = 4.0 * RAD;
    std::array<double, ARM_N> brake_speed{}, brake_accel{};
#endif
    bool initialized = false;
    uint64_t previous_mode = 0;
    bool step(const Command& c, const std::array<double, N>& actual,
              const std::array<double, ARM_N>& velocity_rad_s, const Limits& limits) noexcept {
        if (!gains_valid(c)) return false;
#ifdef ARM_CSP_ALL_SWITCH_PROBE
        const bool continuing = initialized && c.arm_mode != 0 && previous_mode == c.arm_mode;
        if (c.arm_mode != 0 && (!(csp_speed >= 0 && csp_speed <= ARM_CSP_MAX_DEG_S * RAD) ||
                !std::isfinite(csp_accel) || csp_accel < 0 || (csp_speed > 0 && csp_accel == 0))) return false;
#endif
        for (std::size_t j = 0; j < ARM_N; ++j) {
            double speed_limit = ARM_SPEED_MARGIN_RAD_S;
#ifdef ARM_CSP_ALL_SWITCH_PROBE
            if (c.arm_mode != 0) {
                // Profile (0.01 deg/s) and PDO (0.001 deg/s) round differently at equality.
                constexpr double rounding = 4 * std::numeric_limits<double>::epsilon();
                const double cap = continuing ? std::max(csp_speed, brake_speed[j]) : csp_speed;
                speed_limit = std::min(ARM_CSP_MAX_DEG_S * RAD, cap + ARM_SPEED_MARGIN_RAD_S + rounding);
            }
#endif
            if (!std::isfinite(actual[j]) || !std::isfinite(velocity_rad_s[j]) ||
                actual[j] < limits.low[j] - RAD || actual[j] > limits.high[j] + RAD ||
                std::abs(velocity_rad_s[j]) > speed_limit) return false;
        }
        for (std::size_t j = 0; j < ARM_N; ++j) {
            if (!initialized || c.arm_mode == 0 || previous_mode != c.arm_mode) {
                reference[j] = actual[j];
#ifdef ARM_CSP_ALL_SWITCH_PROBE
                motion[j].reset();
#endif
            }
            if (c.arm_mode != 0) {
#ifdef ARM_CSP_ALL_SWITCH_PROBE
                // A downshift must not stretch 30 -> 2 deg/s braking from 94 ms to 7 s.
                // Only excess speed uses the previous ramp. Zero still holds immediately.
                const bool slowing = continuing && brake_speed[j] > csp_speed;
                const double accel = slowing && std::abs(motion[j].velocity) > csp_speed
                    ? std::max(brake_accel[j], csp_accel) : csp_accel;
                reference[j] = motion[j].advance(reference[j], c.position[j],
                                                  csp_speed, accel, .001);
                const double before_clamp = reference[j];
#else
                reference[j] += std::clamp(c.position[j] - reference[j], -0.5 * RAD * .001, 0.5 * RAD * .001);
#endif
                reference[j] = std::clamp(reference[j], actual[j] - 5 * RAD, actual[j] + 5 * RAD);
                reference[j] = std::clamp(reference[j], limits.low[j], limits.high[j]);
#ifdef ARM_CSP_ALL_SWITCH_PROBE
                if (reference[j] != before_clamp) motion[j].reset();
                if (slowing) {
                    // Feedback cannot extend the decay or grant headroom to another axis.
                    brake_speed[j] = std::max(csp_speed, brake_speed[j] - brake_accel[j] * .001);
                } else {
                    brake_speed[j] = std::min(csp_speed, std::max(std::abs(motion[j].velocity),
                                                                  std::abs(velocity_rad_s[j])));
                    brake_accel[j] = csp_accel;
                }
#endif
            }
            const double want_kp = c.arm_mode == 1 ? c.arm_kp[j] : 0;
            const double want_kd = c.arm_mode == 1 ? c.arm_kd[j] : 0;
            kp[j] += std::clamp(want_kp - kp[j], -5.0 * .001, 5.0 * .001);
            kd[j] += std::clamp(want_kd - kd[j], -1.0 * .001, 1.0 * .001);
            const double want_tau = c.arm_mode == 1 ?
                std::clamp(kp[j] * (reference[j] - actual[j]) - kd[j] * velocity_rad_s[j], -tau_max(j), tau_max(j)) : 0;
            const double slew = (j % 7 < 4 ? 1.0 : 0.5) * .001;
            tau[j] += std::clamp(want_tau - tau[j], -slew, slew);
        }
        previous_mode = c.arm_mode; initialized = true;
        return true;
    }
    bool overlay_zero() const noexcept {
        for (double v : tau) if (std::abs(v) > 1e-9) return false;
        return true;
    }
};
} // namespace robot_ipc

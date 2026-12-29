#pragma once
#include "ipc_protocol.hpp"

namespace robot_ipc {
// 0x606C units are device-specific. Neither is a position PDO scale.
constexpr double ARM_606C_PER_DEG_S = 1000.;
constexpr double ARM_CSP_MAX_DEG_S = 80.;
constexpr double ARM_SPEED_MARGIN_RAD_S = 10. * RAD;
inline double arm_feedback_rad_s(int32_t raw, double sign) noexcept {
    if (sign != 1 && sign != -1) return NAN;
    return sign * double(raw) / ARM_606C_PER_DEG_S * RAD;
}

inline double tihu_output_deg_s(int32_t raw, int32_t ratio) noexcept {
    return ratio > 0 ? double(raw) * 360. / (65536. * ratio) : NAN;
}

inline double tihu_feedback_rad_s(int32_t raw, int32_t ratio, int mode, int sign) noexcept {
    if (mode != 0 || (sign != 1 && sign != -1)) return NAN;
    return sign * tihu_output_deg_s(raw, ratio) * RAD;
}

// RT-owned diagnostic. Count cycles, not joints. No action on a shadow crossing.
struct ArmSpeedStats {
    uint64_t cycles{}, above_ten{}, first_ns{};
    std::size_t peak_joint{};
    double peak_rad_s{};
    void observe(const Feedback& fb, uint64_t now) noexcept {
        constexpr uint64_t arms = (uint64_t{1} << ARM_N) - 1;
        if ((fb.velocity_mask & arms) != arms) return;
        ++cycles;
        double peak = 0;
        for (std::size_t j = 0; j < ARM_N; ++j) {
            const double v = std::abs(fb.velocity[j]);
            if (v > peak_rad_s) { peak_rad_s = v; peak_joint = j; }
            peak = std::max(peak, v);
        }
        if (peak > ARM_SPEED_MARGIN_RAD_S && ++above_ten == 1) first_ns = now;
    }
};
} // namespace robot_ipc

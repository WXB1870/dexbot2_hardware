#include <cstdio>
#include "velocity_feedback.hpp"
// Preserve V18's single-argument presets after rounding, including 30/300.
// A 30/60 ramp with a 3-degree target budget would only track about 6 deg/s.
static bool parse_arm_profile(const char* line, uint64_t& result) {
    double v = 0., a = 0.;
    char extra;
    int consumed = 0;
    if (std::sscanf(line, " %lf%n", &v, &consumed) != 1 ||
        !std::isfinite(v) || v < 0. || v > robot_ipc::ARM_CSP_MAX_DEG_S) return false;
    if (line[consumed] && !std::strchr(" \t\r\n", line[consumed])) return false;
    consumed += std::strspn(line + consumed, " \t\r\n");
    const long speed = std::lround(100.*v);
    if (v > 0. && speed == 0) return false;
    long accel = speed == 3000 ? 30000 : 2*speed;
    if (line[consumed]) {
        if (std::sscanf(line + consumed, "%lf %c", &a, &extra) != 1 ||
            !std::isfinite(a) || a < 0. || a > 300. || a > 10.*v) return false;
        accel = std::lround(100.*a);
    }
    // Never stretch the commissioning ramp beyond 0.5 s or apply the
    // faster lab ramp outside the 30 deg/s evaluation envelope.
    if (accel < 2*speed || accel > 10*speed || (speed > 3000 && accel > 2*speed)) return false;
    result = robot_ipc::arm_profile(speed, accel);
    return true;
}

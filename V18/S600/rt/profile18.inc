#include <cstdio>
// Parse a single atomic pair. A speed-only edit uses the conservative 2*v
// commissioning ramp at every speed. The 30/300 lab pair must be explicit.
static bool parse_arm_profile(const char* line, uint64_t& result) {
    double v = 0., a = 0.;
    char extra;
    int consumed = 0;
    if (std::sscanf(line, " %lf%n", &v, &consumed) != 1 ||
        !std::isfinite(v) || v < 0. || v > 80.) return false;
    if (line[consumed] && !std::strchr(" \t\r\n", line[consumed])) return false;
    consumed += std::strspn(line + consumed, " \t\r\n");
    if (line[consumed]) {
        if (std::sscanf(line + consumed, "%lf %c", &a, &extra) != 1 ||
            !std::isfinite(a) || a < 0. || a > 300. || a > 10.*v) return false;
    } else a = 2.*v;
    const auto speed = std::lround(100.*v), accel = std::lround(100.*a);
    // Never stretch the commissioning ramp beyond 0.5 s or apply the
    // faster lab ramp outside the 30 deg/s evaluation envelope.
    if (accel < 2*speed || accel > 10*speed || (speed > 3000 && accel > 2*speed)
        || (v > 0. && speed == 0)) return false;
    result = robot_ipc::arm_profile(speed, accel);
    return true;
}

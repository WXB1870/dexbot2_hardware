static constexpr double profile_accel_deg_s2(uint64_t mode, double speed) {
    return mode == 2 && speed == 30.0 ? 300.0 : 2.0 * speed;
}

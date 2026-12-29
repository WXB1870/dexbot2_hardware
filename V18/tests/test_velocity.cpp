#include "../S600/rt/velocity_feedback.hpp"
#include "../S600/rt/soft_impedance.hpp"
#include <cassert>
#include <cstdio>

int main() {
    using namespace robot_ipc;
    const double speed = arm_feedback_rad_s(33110, 1);
    assert(std::abs(speed/RAD - 33.11) < 1e-10);
    assert(std::abs(speed/(33110./65536.*RAD) - 65.536) < 1e-10);
    assert(arm_feedback_rad_s(33110, -1) == -speed);
    assert(arm_feedback_rad_s(-33110, -1) == speed);
    assert(std::isnan(arm_feedback_rad_s(0, 0)));
    assert(std::isnan(arm_feedback_rad_s(1, 1.5)));
    assert(std::abs(tihu_output_deg_s(65536, 100) - 3.6) < 1e-10);
    assert(std::isnan(tihu_output_deg_s(0, 0)));
    for (int sign : {-1, 1}) {
        const double arm_diff = sign * (32768. / 65536.) * RAD / .020;
        assert(std::abs(arm_feedback_rad_s(25000, sign) - arm_diff) < 1e-12);
        TihuVelocity t;
        assert(std::isnan(t.rad_s));
        const double count = 360 * RAD / 262144.;
        t.observe(0, .001, sign);
        t.observe(count / .001, .001, sign);
        assert(sign * t.rad_s > 0 && std::abs(t.rad_s) < .005);
        // Sustained motion still appears even if the motor PDO reports zero.
        for (int i=0; i<200; ++i) t.observe(i%3 ? 0 : count / .001, .001, sign);
        assert(sign * t.rad_s > .005);
        t.observe(NAN, .001, sign);
        assert(std::isnan(t.rad_s));
        t.observe(128 * count / .025, .025, sign);
        assert(std::abs(t.rad_s - sign * 7.03125 * RAD) < 1e-12);
        t.observe(0, 0, sign);
        assert(std::isnan(t.rad_s));
        t.observe(0, .001, 0);
        assert(std::isnan(t.rad_s));
    }
    ArmSpeedStats stats;
    Feedback fb{};
    fb.velocity[10] = speed;
    stats.observe(fb, 1);
    assert(stats.cycles == 0);
    fb.velocity_mask = (1u << ARM_N) - 1;
    fb.velocity[10] = arm_feedback_rad_s(-10000, 1);
    stats.observe(fb, 2);
    fb.velocity[10] = speed;
    fb.velocity[0] = -speed/2;
    stats.observe(fb, 3);
    stats.observe(fb, 4);
    assert(stats.cycles == 3 && stats.above_ten == 2 && stats.first_ns == 3);
    assert(stats.peak_joint == 10 && stats.peak_rad_s == speed);
    SoftImpedance soft;
    std::array<double, ARM_N> v{};
    v[10] = arm_feedback_rad_s(10000, 1);
    assert(soft.step({}, {}, v, {}));
    v[10] = arm_feedback_rad_s(10001, -1);
    assert(!soft.step({}, {}, v, {}));
    Command compliant{};
    compliant.arm_mode = 1;
    compliant.arm_kd[10] = 1.;
    v[10] = arm_feedback_rad_s(5000, -1);
    for (int i = 0; i < 1100; ++i) assert(soft.step(compliant, {}, v, {}));
    assert(std::abs(soft.tau[10] - 5.*RAD) < 1e-12);
#ifdef ARM_CSP_ALL_SWITCH_PROBE
    Command position{};
    position.arm_mode = 2;
    position.arm_kp.fill(300.);
    SoftImpedance drive;
    drive.csp_speed = 30 * RAD;
    drive.csp_accel = 300 * RAD;
    v[10] = speed;
    assert(drive.step(position, {}, v, {}) && drive.overlay_zero());
    assert(drive.step(compliant, {}, v, {}));
    assert(!drive.step({}, {}, v, {}));
    for (int centideg = 0; centideg <= 8000; ++centideg) {
        drive.csp_speed = profile_speed(arm_profile(centideg, 2 * centideg)) * RAD;
        const int raw_limit = std::min(80000, centideg * 10 + 10000);
        for (int sign : {-1, 1}) {
            v[10] = arm_feedback_rad_s(raw_limit, sign);
            assert(drive.step(position, {}, v, {}));
            v[10] = arm_feedback_rad_s(raw_limit + 1, sign);
            assert(!drive.step(position, {}, v, {}));
        }
    }
    v[10] = arm_feedback_rad_s(1, 0);
    assert(!drive.step(position, {}, v, {}));
    v[10] = 0;
    drive.csp_speed = NAN;
    assert(!drive.step(position, {}, v, {}));
    for (int sign : {-1, 1}) {
        SoftImpedance moving;
        moving.csp_speed = 30 * RAD;
        moving.csp_accel = 300 * RAD;
        position.position[3] = sign * RAD * 20;
        std::array<double, N> q{};
        v.fill(0.);
        for (int i = 0; i < 110; ++i) {
            assert(moving.step(position, q, v, {}));
            q[3] = moving.reference[3];
        }
        v[3] = arm_feedback_rad_s(36939, sign);  // 13:43:05 L4 peak
        assert(moving.step(position, q, v, {}));
        auto stopped = moving;
        stopped.csp_speed = stopped.csp_accel = 0;
        assert(stopped.step(position, q, v, {}) && stopped.reference == moving.reference);
        moving.csp_speed = 2 * RAD;
        moving.csp_accel = 4 * RAD;
        v[4] = arm_feedback_rad_s(12001, sign);
        assert(!moving.step(position, q, v, {}));  // idle axis gets no allowance
        v[4] = 0.;
        assert(!moving.step({}, q, v, {}));  // zero-force has its own threshold
        auto stuck = moving;
        int cycles = 0;
        while (cycles < 100 && stuck.step(position, q, v, {})) ++cycles;
        assert(cycles == 11);
        const double start = moving.reference[3];
        for (int i = 0; i < 94; ++i) {
            v[3] = arm_feedback_rad_s(36939 - i * 300, sign);
            assert(moving.step(position, q, v, {}));
            assert(stopped.step(position, q, v, {}) && stopped.reference[3] == start);
            q[3] = moving.reference[3];
        }
        assert(std::abs(moving.motion[3].velocity) <= 2 * RAD);
        assert(std::abs(q[3] - start) < 1.5 * RAD);
        v[3] = arm_feedback_rad_s(12001, sign);
        assert(!moving.step(position, q, v, {}));
        v[3] = arm_feedback_rad_s(12000, sign);
        assert(moving.step(position, q, v, {}));
        for (int i = 0; i < 6; ++i) {
            v[3] = 0;
            assert(stopped.step(position, q, v, {}));
        }
        v[3] = arm_feedback_rad_s(10001, sign);
        assert(!stopped.step(position, q, v, {}));
    }
#else
    v[10] = arm_feedback_rad_s(10001, 1);
    assert(!soft.step(compliant, {}, v, {}));
#endif
    std::printf("0x606C arm %.2f deg/s, ratio %.3f, shadow crossings %llu/%llu\n",
        speed/RAD, speed/(33110./65536.*RAD), (unsigned long long)stats.above_ten,
        (unsigned long long)stats.cycles);
}

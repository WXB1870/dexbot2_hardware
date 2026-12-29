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
    assert(std::abs(tihu_feedback_rad_s(65536, 100, 0, -1) / RAD + 3.6) < 1e-10);
    assert(std::abs(tihu_feedback_rad_s(-65536, 50, 0, -1) / RAD - 7.2) < 1e-10);
    assert(std::isnan(tihu_feedback_rad_s(0, 0, 0, 1)));
    assert(std::isnan(tihu_feedback_rad_s(0, 100, 1, 1)));
    assert(std::isnan(tihu_feedback_rad_s(0, 100, 0, 0)));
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
    v[10] = 10*RAD;
    assert(soft.step({}, {}, v, {}));
    v[10] = speed;
    assert(!soft.step({}, {}, v, {}));
    std::printf("0x606C arm %.2f deg/s, ratio %.3f, shadow crossings %llu/%llu\n",
        speed/RAD, speed/(33110./65536.*RAD), (unsigned long long)stats.above_ten,
        (unsigned long long)stats.cycles);
}

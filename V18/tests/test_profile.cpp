#include "../S600/rt/ipc_protocol.hpp"
#include "../S600/rt/profile18.inc"
#include "../S600/rt/accel_limited_profile.hpp"
#include <cassert>

int main() {
    using namespace robot_ipc;
    Region r{};
    advertise_drive_csp_feedback(r);
    assert(drive_csp_feedback_available(r) && !has_arm_profile(drive_profile(r)));
    uint64_t p{};
    assert(parse_arm_profile(" 2\n", p) && p == arm_profile(200,400));
    assert(parse_arm_profile(" 30 300", p) && p == arm_profile(3000,30000));
    __atomic_store_n(&r.reserved[2],p,__ATOMIC_RELEASE);
    assert(has_arm_profile(drive_profile(r)) && drive_csp_feedback_available(r));
    assert(profile_speed(p)==30 && profile_accel(p)==300);
    for (auto bad : {"-1","nan","inf","81","0 1","30 0","1 .001","30 nan","30+300","30 301","30 300 x",
                     "30 20", "45 300"})
        assert(!parse_arm_profile(bad,p));
    assert(parse_arm_profile("30", p) && p == arm_profile(3000,30000));
    assert(parse_arm_profile("30 60", p) && p == arm_profile(3000,6000));
    assert(parse_arm_profile("12.346", p) && p == arm_profile(1235,2470));
    for (auto speed : {"29.99","30.01","31","45","60","80"}) {
        assert(parse_arm_profile(speed,p));
        assert(profile_accel(p) == 2 * profile_speed(p));
    }
    // A fresh target every 20 ms, no more than 3 degrees ahead. Exercise
    // the V18 preset with the same 1 ms reference generator as the RT.
    assert(parse_arm_profile("30", p));
    AccelLimitedProfile ramp;
    double q = 0., goal = 0., before = 0.;
    for (int frame=0; frame<125; ++frame) {
        if (frame==75) before=q;
        goal = std::min(goal+.6, q+3.);
        for (int i=0; i<20; ++i)
            q = ramp.advance(q,goal,profile_speed(p),profile_accel(p),.001);
    }
    assert(q-before > 26. && q-before <= 30.);
    assert(parse_arm_profile("0",p) && !profile_speed(p) && !profile_accel(p));
    // Pure reference motion only. These are offline loads, not drive settings.
    for (double speed : {2.,30.,45.,60.,90.}) {
        const double accel = speed==2 ? 4 : 300;
        AccelLimitedProfile motion;
        double q=0, peak=0, past_reversal=0, turning=0;
        for (int i=0; i<1400; ++i) {
            auto v=motion.velocity;
            if (i==700) turning=q;
            q=motion.advance(q,i<700 ? 100 : -100,speed,accel,.001);
            assert(std::abs(motion.velocity-v) <= .001*accel+1.e-10);
            peak = std::max(peak,std::abs(motion.velocity));
            if (i>=700) past_reversal=std::max(past_reversal,q-turning);
        }
        assert(peak <= speed && motion.velocity < 0);
        std::printf("demand %.0f deg/s, accel %.0f, peak %.2f, reference travel after reversal %.4f deg\n",
                    speed,accel,peak,past_reversal);
        assert(q==motion.advance(q,1.,0.,0.,.001) && motion.velocity==0.);
    }
}

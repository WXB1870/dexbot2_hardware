#pragma once
#include "ipc_protocol.hpp"

namespace robot_ipc {
// Not an angle low-pass filter. Only a literal 32-byte, single-finger zero
// block may borrow the previous measured position, after a real mode handshake.
struct HandFingerSample {
    std::array<uint8_t, 32> raw{};
    std::array<double, 3> position{};
    uint16_t mode{};
    bool fault{}; // caller applies the existing, narrow vendor-warning exception
    bool zero_block() const noexcept {
        for (auto byte : raw) if (byte) return false;
        return true;
    }
};
enum class HandReject : uint64_t {
    None, RealFault, MultipleZero, NoHistory, FrameSequence, TimeBudget,
    BurstLength, RepeatedBurst, ModeLoss, FrequentBursts
};
inline const char* hand_reject_name(HandReject reason) noexcept {
    switch (reason) {
    case HandReject::None: return "none";
    case HandReject::RealFault: return "raw-fault";
    case HandReject::MultipleZero: return "multiple-zero-fingers";
    case HandReject::NoHistory: return "no-stable-history";
    case HandReject::FrameSequence: return "frame-sequence";
    case HandReject::TimeBudget: return "feedback-age-over-hold-budget";
    case HandReject::BurstLength: return "zero-burst-over-3-frames";
    case HandReject::RepeatedBurst: return "zero-recurred-before-20-good-frames";
    case HandReject::ModeLoss: return "nonzero-block-mode-loss";
    case HandReject::FrequentBursts: return "over-3-zero-bursts-in-1s";
    }
    return "unknown";
}
// Process-local diagnostic Slot only: no shared-memory ABI extension.
struct HandFeedbackStats {
    uint64_t held_mask{}, bursts{}, held_frames{}, recovered{}, rejected{};
    uint64_t last_finger = 10; // 0..4 left, 5..9 right; 10 = none
    uint64_t max_burst_frames{}, reason{};
    // Per finger (0..4 left, 5..9 right): zero-block frames and zero bursts seen.
    std::array<uint64_t, 10> zero_frames{}, zero_bursts{};
};
class HandFeedbackGuard {
    std::array<std::array<double, 3>, 10> previous_{};
    std::array<uint64_t, 10> measured_at_{};
    std::array<uint16_t, 2> frames_{};
    std::array<uint64_t, 3> burst_times_{}; // rolling one-second budget, oldest first
    uint64_t observed_at_{};
    unsigned good_frames_{}, burst_frames_{};
    int burst_finger_ = -1;
    bool have_frames_{};
    uint64_t hold_budget_ns_ = MAX_HOLD_NS;
    unsigned max_zero_frames_ = MAX_ZERO_FRAMES, rearm_good_frames_ = REARM_GOOD_FRAMES;
    bool limit_burst_rate_ = true, allow_finger_handover_ = false, tolerate_frame_gaps_ = false;
    bool reject(HandReject reason) noexcept {
        stats.rejected = 1; stats.reason = uint64_t(reason); return false;
    }
public:
    static constexpr unsigned MAX_ZERO_FRAMES = 3, REARM_GOOD_FRAMES = 20;
    static constexpr uint64_t MAX_HOLD_NS = 5000000;
    static constexpr uint64_t TEST_HOLD_NS = 20000000;
    static constexpr uint64_t BURST_WINDOW_NS = 1000000000;
    // Arm-debug candidate only: the hands hold fixed targets while the arms
    // are tuned, so a longer single-finger freeze is tolerated. The hand's
    // frame counter was seen to stall with the zero block, so a frame gap
    // during a hold is bounded by the hold time instead of rejected. Real
    // faults, several zero fingers at once, mode loss on a live block, a
    // never-measured finger and any hold beyond the budget still reject.
    static constexpr uint64_t ARM_DEBUG_HOLD_NS = 100000000;
    static constexpr unsigned ARM_DEBUG_ZERO_FRAMES = 80;
    HandFeedbackStats stats{};
    void use_test_hold_budget(bool enabled) noexcept {
        hold_budget_ns_ = enabled ? TEST_HOLD_NS : MAX_HOLD_NS;
    }
    void use_arm_debug_tolerance() noexcept {
        hold_budget_ns_ = ARM_DEBUG_HOLD_NS;
        max_zero_frames_ = ARM_DEBUG_ZERO_FRAMES;
        rearm_good_frames_ = 0;
        limit_burst_rate_ = false;
        allow_finger_handover_ = true;
        tolerate_frame_gaps_ = true;
    }
    bool arm_debug_tolerance() const noexcept { return allow_finger_handover_; }
    uint64_t hold_budget_ns() const noexcept { return hold_budget_ns_; }
    const std::array<double, 3>& previous(std::size_t finger) const noexcept { return previous_[finger]; }
    bool held(std::size_t finger) const noexcept { return (stats.held_mask & (1ULL << finger)) != 0; }

    bool observe(uint64_t now, bool active, bool established, uint16_t expected_mode,
                 const std::array<HandFingerSample, 10>& sample,
                 const std::array<uint16_t, 2>& frames) noexcept {
        stats.held_mask = 0;
        if (stats.rejected) return false; // a real rejection never auto-recovers
        if (!active) {
            good_frames_ = burst_frames_ = 0; burst_finger_ = -1;
            have_frames_ = false; measured_at_.fill(0);
            return true; // reset/standby never substitute cached data
        }
        const bool consecutive = have_frames_ && now > observed_at_ &&
            uint16_t(frames[0] - frames_[0]) == 1 &&
            uint16_t(frames[1] - frames_[1]) == 1;
        frames_ = frames; observed_at_ = now; have_frames_ = true;
        unsigned zeros = 0;
        int zero_finger = -1;
        bool all_expected_mode = true;
        for (std::size_t i = 0; i < sample.size(); ++i) {
            if (sample[i].fault) return reject(HandReject::RealFault);
            if (sample[i].zero_block()) {
                ++zeros; zero_finger = int(i);
                if (established) ++stats.zero_frames[i];
            }
            all_expected_mode &= sample[i].mode == expected_mode;
        }
        if (established && zeros) {
            if (zeros != 1) return reject(HandReject::MultipleZero);
            stats.last_finger = uint64_t(zero_finger);
            for (std::size_t i = 0; i < sample.size(); ++i)
                if (int(i) != zero_finger && sample[i].mode != expected_mode)
                    return reject(HandReject::ModeLoss);
            if (!consecutive && !tolerate_frame_gaps_) return reject(HandReject::FrameSequence);
            const auto last = measured_at_[zero_finger];
            if (!last) return reject(HandReject::NoHistory);
            if (now < last || now - last > hold_budget_ns_) return reject(HandReject::TimeBudget);
            if (burst_finger_ >= 0 && burst_finger_ != zero_finger) {
                if (!allow_finger_handover_) return reject(HandReject::RepeatedBurst);
                // The previous finger reports a live block again this frame.
                ++stats.recovered; burst_finger_ = -1; burst_frames_ = 0;
            }
            if (burst_finger_ < 0) {
                if (good_frames_ < rearm_good_frames_)
                    return reject(stats.bursts ? HandReject::RepeatedBurst : HandReject::NoHistory);
                if (limit_burst_rate_ && burst_times_[0] && now - burst_times_[0] < BURST_WINDOW_NS)
                    return reject(HandReject::FrequentBursts);
                burst_times_[0] = burst_times_[1]; burst_times_[1] = burst_times_[2];
                burst_times_[2] = now;
                burst_finger_ = zero_finger; burst_frames_ = 0; ++stats.bursts;
                ++stats.zero_bursts[zero_finger];
            }
            if (burst_frames_ >= max_zero_frames_) return reject(HandReject::BurstLength);
            ++burst_frames_; ++stats.held_frames;
            stats.max_burst_frames = std::max(stats.max_burst_frames, uint64_t(burst_frames_));
            stats.held_mask = 1ULL << zero_finger;
            good_frames_ = 0;
        } else {
            if (established && !all_expected_mode) return reject(HandReject::ModeLoss);
            if (burst_finger_ >= 0) {
                if (!consecutive && !tolerate_frame_gaps_) return reject(HandReject::FrameSequence);
                const auto last = measured_at_[burst_finger_];
                if (now < last || now - last > hold_budget_ns_) return reject(HandReject::TimeBudget);
                ++stats.recovered; burst_finger_ = -1; burst_frames_ = 0;
            }
            // Mode-0 or stale frames cannot create eligibility. Twenty real,
            // consecutive expected-mode echoes are also needed after EVERY recovered burst.
            good_frames_ = all_expected_mode && consecutive ?
                std::min(good_frames_ + 1, REARM_GOOD_FRAMES) : 0;
        }
        for (std::size_t i = 0; i < sample.size(); ++i) {
            if (!held(i) && sample[i].mode == expected_mode && consecutive) {
                previous_[i] = sample[i].position;
                measured_at_[i] = now;
            }
        }
        return true;
    }
};
} // namespace robot_ipc

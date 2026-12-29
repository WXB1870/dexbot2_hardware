#pragma once
#include "ipc_protocol.hpp"

namespace robot_ipc {
// RT may temporarily retain one finger's last valid angle INTERNALLY. Those
// three public positions are NaN, not fabricated fresh measurements. Preserve
// raw states/modes and ABI v2; the bridge keeps its lease/command stream alive.
inline uint64_t hand_feedback_held_mask(const Feedback& f) noexcept {
    if (f.state != uint64_t(State::Active)) return 0;
    uint64_t mask = 0;
    for (std::size_t finger = 0; finger < 10; ++finger) {
        bool held = true;
        for (std::size_t a = 0; a < 3; ++a) {
            const auto i = 18 + finger * 3 + a;
            held &= std::isnan(f.position[i]) && f.mode[i] == 0 && f.status[i] == 0;
        }
        if (held) mask |= 1ULL << finger;
    }
    return mask;
}
inline bool feedback_positions_measured(const Feedback& f) noexcept {
    for (double q : f.position) if (!std::isfinite(q)) return false;
    return true;
}
// Non-RT bridge cache. A seqlock collision is not a new feedback sample and
// must neither renew the lease nor immediately invalidate a still-fresh one.
// A coherent bad snapshot replaces (invalidates) the old snapshot immediately.
struct FeedbackLease {
    Feedback last{};
    bool observe(const Feedback* coherent, uint64_t now, uint64_t session) noexcept {
        if (coherent) last = *coherent;
        return last.session == session && last.timestamp_ns && last.timestamp_ns <= now &&
            now - last.timestamp_ns <= TIMEOUT_NS &&
            last.state != uint64_t(State::Fault) && last.state != uint64_t(State::Stopped);
    }
};
} // namespace robot_ipc

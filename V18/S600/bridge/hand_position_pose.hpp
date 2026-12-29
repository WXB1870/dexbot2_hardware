#pragma once
#include "ipc_protocol.hpp"

namespace robot_ipc {
constexpr uint64_t HAND_POSE_TAG = 0x48414e44504f5345ULL;
inline void advertise_hand_poses(Region& r) noexcept { r.reserved[1] = HAND_POSE_TAG; }
inline bool hand_poses_available(const Region& r) noexcept { return r.reserved[1] == HAND_POSE_TAG; }
enum class HandPhase : uint64_t { Idle, Arming, Moving, Stopping, Done };
enum class HandResult : uint64_t { None, Reached, StoppedShort, Timeout };

// One finite position action, matching dual_dexhand_vendor_cycle's pose path:
// fixed 0x22 target, latched duration, 20 fresh mode echoes, stable 600 ms after
// the requested plan duration, hard 4000 ms motion limit, then standby acknowledgement.
// Unlike that CLI, completion also distinguishes stopped-short from reached.
// No allocation, hardware I/O, sleeps, retries, or fault masking in the RT loop.
class HandPositionPose {
    int selected_ = -1;
    uint64_t phase_at_{}, moved_at_{};
    std::array<uint64_t, 2> fresh_at_{};
    std::array<uint16_t, 2> frame_{}, ack_frame_{};
    unsigned acks_{};
    std::array<double, 15> anchor_{};
    std::array<double, 30> low_{}, high_{};
public:
    const char *reason = nullptr;
    int axis = 18;
    bool whole_hand = false;
    Error reject(const char *why, int index, Error code=Error::Feedback, bool hand_level=false) noexcept {
        reason=why; axis=index; whole_hand=hand_level; return code;
    }
    static constexpr uint16_t MODE = 0x22, PLAN_MS = 2500;
    std::array<uint64_t, 2> action{};
    std::array<HandPhase, 2> phase{};
    std::array<HandResult, 2> result{};
    std::array<std::array<double, 15>, 2> target{};
    uint16_t plan_ms = PLAN_MS;
    bool busy() const noexcept { return selected_ >= 0; }
    bool enabled(int h) const noexcept {
        return phase[h] == HandPhase::Arming || phase[h] == HandPhase::Moving;
    }
    Error step(uint64_t now, const Command& c, const std::array<double, N>& actual,
               const std::array<uint16_t, 10>& modes,
               const std::array<uint16_t, 2>& frames) noexcept {
        int request = -1;
        for (int h = 0; h < 2; ++h) {
            if (c.hand_action[h] < action[h]) return Error::Invalid;
            if (c.hand_action[h] > action[h]) {
                if (request >= 0 || busy()) return Error::Invalid;
                request = h;
            } else if (action[h]) {
                for (int a = 0; a < 15; ++a)
                    if (c.position[18 + h * 15 + a] != target[h][a]) return Error::Invalid;
            }
        }
        if (request >= 0) {
            // A new action must start from standby on both hands. Fixed targets
            // are latched once; periodic ROS/PDO repeats cannot extend its life.
            for (int i=0;i<10;i++) if (modes[i] != 0) return reject("动作开始前手指未待机",18+3*i);
            selected_ = request;
            const int h = selected_;
            action[h] = c.hand_action[h]; phase[h] = HandPhase::Arming;
            result[h] = HandResult::None;
            for (int a = 0; a < 15; ++a) {
                target[h][a] = c.position[18 + h * 15 + a];
                anchor_[a] = actual[18 + h * 15 + a];
            }
            // Use the existing hand homing duration only for bounded left steps.
            plan_ms = PLAN_MS;
            if (h == 0) {
                bool small = true;
                for (int a=0; a<15; ++a)
                    small &= std::abs(target[h][a]-anchor_[a]) <= 3*RAD;
                if (small) plan_ms = 1200;
            }
            // Standalone pose window: measured-to-target interval, +/-5 deg
            // plus 1 deg observation tolerance. Idle hand drift is bounded too.
            for (int a = 0; a < 30; ++a) {
                const double q = actual[18 + a];
                const double goal = a / 15 == h ? target[h][a % 15] : q;
                low_[a] = std::min(q, goal) - 6 * RAD;
                high_[a] = std::max(q, goal) + 6 * RAD;
            }
            phase_at_ = moved_at_ = now; fresh_at_.fill(now);
            frame_ = ack_frame_ = frames; acks_ = 0;
        }
        // Idle hand(s) must really remain disabled; unexpected modes are faults.
        for (int h = 0; h < 2; ++h) if (h != selected_)
            for (int f = 0; f < 5; ++f) if (modes[h * 5 + f] != 0) return reject("闲置手指模式异常",18+15*h+3*f);
        if (!busy()) return Error::None;
        const int h = selected_;
        const bool fresh = frames[h] != frame_[h];
        for (int hand = 0; hand < 2; ++hand) {
            if (frames[hand] != frame_[hand]) { frame_[hand] = frames[hand]; fresh_at_[hand] = now; }
            if (now < fresh_at_[hand] || now - fresh_at_[hand] > 100000000ULL) return reject("整手反馈帧计数超时或时钟回退",18+15*hand,Error::Feedback,true);
        }
        for (int a = 0; a < 30; ++a)
            if (!std::isfinite(actual[18 + a]) || actual[18 + a] < low_[a] || actual[18 + a] > high_[a])
                return reject("手指角度超出动作窗口",18+a);
        bool all_position = true, all_standby = true;
        for (int f = 0; f < 5; ++f) {
            const auto mode = modes[h * 5 + f];
            if (mode != 0 && mode != MODE) return reject("手指模式异常",18+15*h+3*f);
            all_position &= mode == MODE; all_standby &= mode == 0;
        }
        if (phase[h] == HandPhase::Arming) {
            if (now - phase_at_ > 1500000000ULL) return reject("整手位置模式确认超时",18+15*h,Error::ModeTimeout,true);
            if (!all_position) acks_ = 0;
            else if (frames[0] != ack_frame_[0] && frames[1] != ack_frame_[1]) {
                ++acks_; ack_frame_ = frames;
            }
            if (acks_ >= 20) {
                phase[h] = HandPhase::Moving; phase_at_ = moved_at_ = now;
                for (int a = 0; a < 15; ++a) anchor_[a] = actual[18 + h * 15 + a];
            }
        } else if (phase[h] == HandPhase::Moving) {
            // Strict mode: no zero-block substitution and no ignored raw faults.
            if (!all_position) {
                int f=0;
                while (f<4 && modes[h*5+f]==MODE) ++f;
                return reject("运动中手指退出位置模式",18+15*h+3*f);
            }
            bool stable = false;
            if (fresh) {
                bool changed = false;
                for (int a = 0; a < 15; ++a)
                    changed |= std::abs(actual[18 + h * 15 + a] - anchor_[a]) > 0.3 * RAD;
                if (changed) {
                    moved_at_ = now;
                    for (int a = 0; a < 15; ++a) anchor_[a] = actual[18 + h * 15 + a];
                }
                // Never declare stable before the plan sent to the device ends.
                stable = now - phase_at_ >= plan_ms * 1000000ULL &&
                         now - moved_at_ >= 600000000ULL;
            }
            // The hard motion deadline does not depend on a new PDO echo.
            const bool timeout = now - phase_at_ >= 4000000000ULL;
            if (stable || timeout) {
                bool reached = fresh;
                for (int a = 0; a < 15; ++a)
                    reached &= std::abs(actual[18 + h * 15 + a] - target[h][a]) <= 4.0 * RAD;
                result[h] = reached ? HandResult::Reached :
                    timeout ? HandResult::Timeout : HandResult::StoppedShort;
                phase[h] = HandPhase::Stopping; phase_at_ = now;
            }
        } else if (phase[h] == HandPhase::Stopping) {
            if (now - phase_at_ > 500000000ULL) return reject("整手待机确认超时",18+15*h,Error::ModeTimeout,true);
            if (fresh && all_standby) { phase[h] = HandPhase::Done; selected_ = -1; }
        }
        return Error::None;
    }
    void publish(Feedback& f) const noexcept {
        f.hand_action = action;
        for (int h = 0; h < 2; ++h) {
            f.hand_phase[h] = uint64_t(phase[h]); f.hand_result[h] = uint64_t(result[h]);
        }
    }
};
} // namespace robot_ipc

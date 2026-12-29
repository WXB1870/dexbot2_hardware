#pragma once
// Linux x86-64, GCC/Clang: fixed-width shared ABI, no pointers/STL/mutex in mmap.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <time.h>

namespace robot_ipc {
constexpr std::size_t N = 48, ARM_N = 14, BODY_BEGIN = 14, HAND_BEGIN = 18;
constexpr double RAD = 0.017453292519943295;
constexpr uint64_t MAGIC = 0x534f454d524f5332ULL, VERSION = 5;
constexpr uint64_t TIMEOUT_NS = 200000000, ARM_WAIT_NS = 500000000;
constexpr const char *DEFAULT_SHM = "/soem_robot48_v2";
inline uint64_t monotonic_ns() noexcept {
    timespec t{};
    if (clock_gettime(CLOCK_MONOTONIC, &t) != 0) return 0;
    return uint64_t(t.tv_sec) * 1000000000ULL + uint64_t(t.tv_nsec);
}
inline constexpr std::array<const char *, N> NAMES = {{
    "arm_l_joint_1", "arm_l_joint_2", "arm_l_joint_3", "arm_l_joint_4",
    "arm_l_joint_5", "arm_l_joint_6", "arm_l_joint_7",
    "arm_r_joint_1", "arm_r_joint_2", "arm_r_joint_3", "arm_r_joint_4",
    "arm_r_joint_5", "arm_r_joint_6", "arm_r_joint_7",
    "tihu_t1", "tihu_t2", "tihu_t3", "tihu_t4",
    "left_thumb_tip", "left_thumb_pitch", "left_thumb_yaw",
    "left_index_tip", "left_index_pitch", "left_index_yaw",
    "left_middle_tip", "left_middle_pitch", "left_middle_yaw",
    "left_ring_tip", "left_ring_pitch", "left_ring_yaw",
    "left_little_tip", "left_little_pitch", "left_little_yaw",
    "right_thumb_tip", "right_thumb_pitch", "right_thumb_yaw",
    "right_index_tip", "right_index_pitch", "right_index_yaw",
    "right_middle_tip", "right_middle_pitch", "right_middle_yaw",
    "right_ring_tip", "right_ring_pitch", "right_ring_yaw",
    "right_little_tip", "right_little_pitch", "right_little_yaw"
}};
struct Limits {
    std::array<double, N> low{}, high{};
    Limits() {
        for (std::size_t i = 0; i < N; ++i) {
            if (i < 14) { low[i] = -120 * RAD; high[i] = 120 * RAD; }
            /* 躯干/颈部应用包络，按实机机械限位逐轴给定（T1 只能前倾 0..-70，
             * T2 正负 60，T3/T4 颈部沿用原有 ±30）。统一的 ±30/±40 都挡不住实际
             * 停在 -42.8 度的 T2：接管要拿实测角当初始目标，超出包络就拒绝启动。
             * T1 正向留 1 度余量，避免实测在 0 附近抖动时被判越界；驱动器自身
             * 0x607D 也留了 +1.26 度。这只是最外层的应用限制——实时侧仍逐轴按
             * 驱动软限位（带余量）和 TIHU_MAX_OFFSET_DEG(61) 钳位。 */
            else if (i < 18) {
                static constexpr double TORSO_LOW[4] = {-70, -60, -30, -30};
                static constexpr double TORSO_HIGH[4] = {1, 60, 30, 30};
                low[i] = TORSO_LOW[i - 14] * RAD;
                high[i] = TORSO_HIGH[i - 14] * RAD;
            }
            else {
                const auto a = (i - 18) % 3;
                low[i] = (a == 2 ? -15 : 0) * RAD;
                high[i] = (a == 0 ? 60 : a == 1 ? 75 : 15) * RAD;
            }
        }
    }
    bool valid(const std::array<double, N>& q) const noexcept {
        for (std::size_t i = 0; i < N; ++i)
            if (!std::isfinite(q[i]) || q[i] < low[i] || q[i] > high[i]) return false;
        return true;
    }
};
struct Command {
    uint64_t session{}, writer{}, sample{}, received_ns{}, published_ns{}, enable{};
    uint64_t valid_until_ns{};  // Immutable S600 monotonic cutoff for this sample.
    std::array<double, N> position{}; // absolute calibrated/protocol angles, radians
    uint64_t arm_mode{}; // 0=zero-force; 1=software impedance; 2=opt-in drive CSP candidate
    // Mode 1: software Nm/rad and Nm*s/rad. Mode 2: integer raw drive CSP
    // 0x60FB:01 Kp in arm_kp, arm_kd must be zero. Same wire fields, distinct modes.
    std::array<double, ARM_N> arm_kp{}, arm_kd{};
    // Per-session, monotonically increasing one-shot IDs, left/right. Zero
    // means no position-pose request. Only an explicitly capable RT accepts IDs.
    std::array<uint64_t, 2> hand_action{};
};
// Translate once at reception. Re-publication of the same sample cannot buy more time.
inline uint64_t command_deadline(uint64_t stamp, uint64_t source_deadline, uint64_t wall_now,
                                 uint64_t mono_now) noexcept {
    const uint64_t watchdog_end = stamp + TIMEOUT_NS + 1;  // The legacy watchdog accepts age == TIMEOUT_NS.
    const uint64_t cutoff = source_deadline ? std::min(source_deadline, watchdog_end) : watchdog_end;
    const uint64_t start = std::max(stamp, wall_now);
    return cutoff > start ? mono_now + (cutoff - start) : 0;
}
inline double kp_max(std::size_t j) { return j % 7 < 4 ? 30.0 : 10.0; }
inline double kd_max(std::size_t j) { return j % 7 < 4 ? 3.0 : 1.0; }
inline double tau_max(std::size_t j) { return j % 7 < 4 ? 2.0 : 0.5; }
inline bool gains_valid(const Command& c) noexcept {
    if (c.arm_mode > 2) return false;
    for (std::size_t j = 0; j < ARM_N; ++j) {
        if (!std::isfinite(c.arm_kp[j]) || !std::isfinite(c.arm_kd[j])) return false;
        if (c.arm_mode == 2) {
            if (c.arm_kp[j] < 1 || c.arm_kp[j] > 300 ||
                std::trunc(c.arm_kp[j]) != c.arm_kp[j] || c.arm_kd[j] != 0) return false;
        } else if (c.arm_kp[j] < 0 || c.arm_kp[j] > kp_max(j) ||
                   c.arm_kd[j] < 0 || c.arm_kd[j] > kd_max(j)) return false;
        if (c.arm_mode == 0 && (c.arm_kp[j] != 0 || c.arm_kd[j] != 0)) return false;
    }
    return true;
}
enum class State : uint64_t { Startup, Disarmed, Waiting, Active, Fault, Stopped };
enum class Error : uint64_t {
    None, NotReady, Timeout, Invalid, Session, WriterChanged, FirstJump, Feedback,
    Wkc, LocalStop, ModeTimeout
};
struct Feedback {
    uint64_t session{}, timestamp_ns{}, accepted_sample{}, state{}, error{}, ready{};
    uint64_t hand_reset_ready{}, wkc{}, expected_wkc{}, cycle_count{}, max_period_ns{},
             max_work_ns{}, overrun_count{}, work_overrun_count{};
    std::array<double, N> position{}, command{};
    std::array<double, HAND_BEGIN> velocity{};  // rad/s in position coordinates
    uint64_t velocity_mask{};
    std::array<uint64_t, N> status{}, mode{}; // raw states, never mask warnings
    uint64_t arm_mode{};
    std::array<double, ARM_N> arm_kp{}, arm_kd{}, impedance_tau{};
    std::array<uint64_t, 2> hand_action{}, hand_phase{}, hand_result{};
};

// In DRIVE_CSP, a receiver advertising this capability reports verified raw
// drive Kp in Feedback::arm_kp on the axes where it issued the CSP reference
// this cycle. Zero means the axis did not issue the reference. Other modes
// keep the original software gain semantics.

// All shared words are accessed atomically, including payload: a plain memcpy
// seqlock payload would have C++ data races. SC makes the coherence proof simple.
// Single writer per Slot, enforced by Mapping role locks. RT attempts only once.
static_assert(__atomic_always_lock_free(8, nullptr), "64-bit atomics must be lock free");
template<class T> struct alignas(64) Slot {
    static_assert(std::is_trivially_copyable<T>::value && sizeof(T) % 8 == 0);
    uint64_t seq{};
    std::array<uint64_t, sizeof(T) / 8> words{};
    void write(const T& value) noexcept {
        std::array<uint64_t, sizeof(T) / 8> local{};
        std::memcpy(local.data(), &value, sizeof(T));
        auto s = __atomic_load_n(&seq, __ATOMIC_SEQ_CST);
        if (s & 1) ++s; // a newly locked writer may replace a crashed odd publish
        __atomic_store_n(&seq, s + 1, __ATOMIC_SEQ_CST);
        for (std::size_t i = 0; i < local.size(); ++i)
            __atomic_store_n(&words[i], local[i], __ATOMIC_SEQ_CST);
        __atomic_store_n(&seq, s + 2, __ATOMIC_SEQ_CST);
    }
    bool read(T& value) const noexcept {
        auto s = __atomic_load_n(&seq, __ATOMIC_SEQ_CST);
        if (!s || (s & 1)) return false;
        std::array<uint64_t, sizeof(T) / 8> local{};
        for (std::size_t i = 0; i < local.size(); ++i)
            local[i] = __atomic_load_n(&words[i], __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&seq, __ATOMIC_SEQ_CST) != s) return false;
        std::memcpy(static_cast<void *>(&value), local.data(), sizeof(T));
        return true;
    }
};
struct alignas(64) Region {
    uint64_t magic{}, version{}, bytes{}, joints{}, session{}, reserved[3]{};
    Slot<Command> command;
    Slot<Feedback> feedback;
};

constexpr uint64_t DRIVE_CSP_FEEDBACK_TAG = 0x44584353504b5031ULL;
// ABI 5 extension of the drive CSP capability word. The low two uint16s
// advertise the active reference limits in centidegrees/s and /s^2.
// No change to Slot layout, raw drive gains, hand or release capabilities.
constexpr uint64_t DRIVE_PROFILE_TAG = 0x4458503200000000ULL;
inline constexpr uint64_t arm_profile(unsigned speed, unsigned accel) noexcept {
    return DRIVE_PROFILE_TAG | (uint64_t(speed) << 16) | accel;
}
inline constexpr bool has_arm_profile(uint64_t word) noexcept {
    return (word >> 32) == (DRIVE_PROFILE_TAG >> 32);
}
inline constexpr double profile_speed(uint64_t word) noexcept { return ((word >> 16) & 65535) * .01; }
inline constexpr double profile_accel(uint64_t word) noexcept { return (word & 65535) * .01; }
inline uint64_t drive_profile(const Region& r) noexcept {
    return __atomic_load_n(&r.reserved[2], __ATOMIC_ACQUIRE);
}
inline void advertise_drive_csp_feedback(Region& r) noexcept {
    __atomic_store_n(&r.reserved[2], DRIVE_CSP_FEEDBACK_TAG, __ATOMIC_RELEASE);
}
inline bool drive_csp_feedback_available(const Region& r) noexcept {
    const auto word = drive_profile(r);
    return word == DRIVE_CSP_FEEDBACK_TAG || has_arm_profile(word);
}

// Pure, bounded RT-side authorization/watchdog. Invalid packets latch a fault
// after local arming; stale commands cannot restart motion automatically.
class Gate {
public:
    State state = State::Disarmed;
    Error error = Error::None;
    Command accepted{};
    uint64_t armed_at{}, writer{};
    // How long Waiting may last before the arm attempt faults. The default is
    // the proven 500 ms; a commissioning RT may widen it so the operator can
    // arm BEFORE starting the bridge and GUI. Every other Waiting check
    // (first-sample jump limit, session, writer, received_ns >= armed_at) is
    // unchanged, so a wider window only lengthens the wait for that first
    // valid packet.
    uint64_t arm_wait_ns = ARM_WAIT_NS;
    bool arm(uint64_t now, bool ready) noexcept {
        if (state != State::Disarmed || !ready) { error = Error::NotReady; return false; }
        armed_at = now; writer = 0; accepted = {}; error = Error::None;
        state = State::Waiting; return true;
    }
    bool running() const noexcept { return state == State::Waiting || state == State::Active; }
    void fail(Error e) noexcept { error = e; state = State::Fault; }
    void tick(uint64_t now, uint64_t session, const Command *packet,
              const std::array<double, N>& actual, const Limits& limits,
              bool allow_drive_csp = false) noexcept {
        if (!running()) return;
        if (state == State::Waiting && now - armed_at > arm_wait_ns) { fail(Error::Timeout); return; }
        if (packet) {
            const auto& c = *packet;
            if (c.session != session) { fail(Error::Session); return; }
            // Cached samples predating explicit arm cannot acquire authority.
            if (state == State::Waiting && c.received_ns < armed_at) return;
            if (!c.enable || c.enable != 1 || !c.writer || !c.sample || !c.received_ns || !c.valid_until_ns ||
                c.published_ns > now || c.published_ns < c.received_ns ||
                c.valid_until_ns <= c.received_ns || c.valid_until_ns - c.received_ns > TIMEOUT_NS + 1 ||
                !limits.valid(c.position) || !gains_valid(c) ||
                (c.arm_mode == 2 && !allow_drive_csp)) { fail(Error::Invalid); return; }
            if (writer && c.writer != writer) { fail(Error::WriterChanged); return; }
            if (now >= c.valid_until_ns) { fail(Error::Timeout); return; }
            if (accepted.sample && (c.sample < accepted.sample ||
                c.received_ns < accepted.received_ns)) { fail(Error::Invalid); return; }
            if (c.sample == accepted.sample && accepted.sample &&
                (c.received_ns != accepted.received_ns || c.valid_until_ns != accepted.valid_until_ns ||
                 c.position != accepted.position ||
                 c.arm_mode != accepted.arm_mode || c.arm_kp != accepted.arm_kp || c.arm_kd != accepted.arm_kd ||
                 c.hand_action != accepted.hand_action)) {
                fail(Error::Invalid); return;
            }
            if (state == State::Waiting) {
                if (c.hand_action[0] || c.hand_action[1]) { fail(Error::Invalid); return; }
                for (std::size_t i = 0; i < N; ++i) {
                    const double max_jump = (i < HAND_BEGIN ? 1.0 : 5.0) * RAD;
                    if (!std::isfinite(actual[i]) || std::abs(c.position[i] - actual[i]) > max_jump) {
                        fail(Error::FirstJump); return;
                    }
                }
                writer = c.writer; state = State::Active;
            }
            accepted = c;
        } else if (state == State::Active && now >= accepted.valid_until_ns) {
            fail(Error::Timeout);
        }
    }
};
} // namespace robot_ipc

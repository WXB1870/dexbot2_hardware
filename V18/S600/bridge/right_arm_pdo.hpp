#pragma once
#include "ipc_mapping.hpp"

namespace robot_ipc {
constexpr std::size_t RIGHT_ARM_N = ARM_N / 2;
constexpr std::size_t BODY_N = HAND_BEGIN - BODY_BEGIN;
constexpr std::size_t HAND_N = (N - HAND_BEGIN) / 2;
constexpr const char *RIGHT_ARM_PDO_SUFFIX = "_right_arm_pdo";
struct RightArmPdo {
    uint64_t session{}, timestamp_ns{}, cycle{}, accepted_sample{};
    uint32_t wkc{}, expected_wkc{};
    uint16_t valid_mask{};
    std::array<uint16_t, RIGHT_ARM_N> statusword{};
    std::array<int16_t, RIGHT_ARM_N> torque_raw{};
    std::array<double, RIGHT_ARM_N> position_rad{}, velocity_rad_s{};
    std::array<double, RIGHT_ARM_N> left_arm_position_rad{};
    std::array<double, BODY_N> body_position_rad{};
    std::array<double, HAND_N> right_hand_position_rad{};

    void copy_context(const std::array<double, N>& position, bool valid) noexcept {
        if (!valid) {
            left_arm_position_rad.fill(NAN);
            body_position_rad.fill(NAN);
            right_hand_position_rad.fill(NAN);
            return;
        }
        std::copy_n(position.begin(), RIGHT_ARM_N, left_arm_position_rad.begin());
        std::copy_n(position.begin() + BODY_BEGIN, BODY_N, body_position_rad.begin());
        std::copy_n(position.begin() + HAND_BEGIN + HAND_N, HAND_N, right_hand_position_rad.begin());
    }
};
struct alignas(64) RightArmPdoRegion {
    uint64_t magic{}, version{}, bytes{}, joints{}, session{};
    Slot<RightArmPdo> feedback;
};
using RightArmPdoMapping = SharedMapping<RightArmPdoRegion, 0x445850444f415232ULL, RIGHT_ARM_N>;
} // namespace robot_ipc

#pragma once
#include "ipc_protocol.hpp"

namespace robot_ipc {
// Optional simulator-only extension in the existing reserved header word.
// Real RT leaves it zero and its unmodified Gate rejects enable=2.
constexpr uint64_t SIM_RESTART_TAG = 0x53494d5041555345ULL;
constexpr uint64_t SIM_PAUSE_ENABLE = 2;
inline bool simulation_restart_available(const Region& region) noexcept {
    return __atomic_load_n(&region.reserved[0], __ATOMIC_ACQUIRE) == SIM_RESTART_TAG;
}
inline void advertise_simulation_restart(Region& region) noexcept {
    __atomic_store_n(&region.reserved[0], SIM_RESTART_TAG, __ATOMIC_RELEASE);
}

// Never clear Fault/Stopped. Only a NEW, fresh, valid request from the current
// owner can finish an ACTIVE/Waiting simulation session. enable=0 still faults.
inline bool pause_simulation(Gate& gate, const Command& request, uint64_t now,
                             uint64_t session, const std::array<double, N>& actual,
                             const Limits& limits) noexcept {
    if (request.enable != SIM_PAUSE_ENABLE || !gate.running()) return false;
    if (request.sample <= gate.accepted.sample || request.arm_mode != 0 ||
        !gains_valid(request)) { gate.fail(Error::Invalid); return false; }
    Gate checked = gate;
    Command normal = request; normal.enable = 1;
    checked.tick(now, session, &normal, actual, limits);
    if (checked.state != State::Active) {
        gate.fail(checked.error == Error::None ? Error::Invalid : checked.error); return false;
    }
    gate = Gate{};
    return true;
}
} // namespace robot_ipc

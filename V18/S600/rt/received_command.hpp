#pragma once
#include "ipc_protocol.hpp"
#include <cstdio>

namespace robot_ipc {
// Process-local diagnostic snapshot, NOT an addition to the shared ABI.
// One control-thread writer; readers use Slot atomics, never the live Gate.
struct ReceivedCommand {
    Command command{};
    uint64_t accepted_ns{};
};
class ReceivedTrace {
    Slot<ReceivedCommand> latest_;
    uint64_t last_sample_{}; // writer only
public:
    void record(const Command& accepted, uint64_t now) noexcept {
        if (!accepted.sample || accepted.sample == last_sample_) return;
        latest_.write(ReceivedCommand{accepted, now});
        last_sample_ = accepted.sample;
    }
    bool read(ReceivedCommand& out) const noexcept { return latest_.read(out); }
};

// Call ONLY outside the control loop. Values are received references, not PDO
// outputs/applied ramped gains or proof of physical motion. One coherent sample.
inline void print_received(const ReceivedCommand& rx, uint64_t state, uint64_t error,
                           uint64_t now, FILE *out = stdout) {
    const auto& c = rx.command;
    const double age_ms = now >= rx.accepted_ns ? (now - rx.accepted_ns) / 1e6 : -1;
    const double bridge_ms = rx.accepted_ns >= c.received_ns ?
        (rx.accepted_ns - c.received_ns) / 1e6 : -1;
    fprintf(out, "RX accepted_sample=%llu live_state=%llu error=%llu enable=%llu arm_mode=%llu snapshot_age_ms=%.3f bridge_to_accept_ms=%.3f\n",
        (unsigned long long)c.sample, (unsigned long long)state, (unsigned long long)error,
        (unsigned long long)c.enable, (unsigned long long)c.arm_mode, age_ms, bridge_ms);
    constexpr std::size_t begin[] = {0, 7, 14, 18, 33}, count[] = {7, 7, 4, 15, 15};
    constexpr const char *labels[] = {"L1..7", "R1..7", "T1..4", "LH", "RH"};
    for (int group = 0; group < 5; ++group) {
        fprintf(out, "  %-6s q_des_deg:", labels[group]);
        for (std::size_t j = 0; j < count[group]; ++j) {
            if (group >= 3 && j && j % 3 == 0) fprintf(out, " | ");
            fprintf(out, " %+.3f", c.position[begin[group] + j] / RAD);
        }
        fprintf(out, "\n");
    }
    fprintf(out, c.arm_mode == 2 ? "  drive_CSP_Kp_raw L1..7,R1..7:" :
            "  software_Kp_Nm_per_rad L1..7,R1..7:");
    for (double v : c.arm_kp) fprintf(out, " %.3f", v);
    fprintf(out, "\n  Kd L1..7,R1..7:");
    for (double v : c.arm_kd) fprintf(out, " %.3f", v);
    fprintf(out, "\n");
    fflush(out);
}
} // namespace robot_ipc

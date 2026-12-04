// Offline-only S600 peer. Build against the pinned controller IPC headers.
#include "ipc_mapping.hpp"
#include "hand_position_pose.hpp"
#include "simulation_restart.hpp"
#include <chrono>
#include <csignal>
#include <thread>

using namespace robot_ipc;
namespace {
volatile std::sig_atomic_t running = 1, arm = 0, load = 0, break_stream = 0;

void signal_handler(int sig) {
    if (sig == SIGUSR1) arm = 1;
    else if (sig == SIGUSR2) load = 1;
    else if (sig == SIGWINCH) break_stream = 1;
    else running = 0;
}
}

int main(int argc, char **argv) try {
    if (argc != 2 || std::string(argv[1]).find("/dexbot2_test_") != 0) return 2;
    for (int sig : {SIGUSR1, SIGUSR2, SIGWINCH, SIGTERM, SIGINT})
        std::signal(sig, signal_handler);
    Mapping mapping;
    mapping.open(argv[1], true);
    auto &shm = *mapping.get();
    advertise_hand_poses(shm);
    advertise_simulation_restart(shm);
    advertise_drive_csp_feedback(shm);
    Feedback fb{};
    fb.session = shm.session;
    fb.ready = fb.hand_reset_ready = 1;
    fb.velocity_mask = (uint64_t{1} << HAND_BEGIN) - 1;
    fb.wkc = fb.expected_wkc = 60;
    fb.position[14] = -.2;
    fb.command = fb.position;
    fb.mode.fill(8);
    fb.status.fill(0x27);
    Gate gate;
    Limits limits;
    uint64_t gain_since = 0;
    double bias = 0., drift = 0.;
    auto next = std::chrono::steady_clock::now();
    while (running) {
        Command packet{};
        const bool coherent = shm.command.read(packet);
        const auto now = monotonic_ns();
        if (arm) {
            arm = 0;
            break_stream = load = 0;
            bias = drift = 0.;
            gate.arm(now, true);
        }
        if (gate.state == State::Active && !break_stream && coherent && !packet.enable)
            gate = Gate{};
        const auto previous_position = fb.position;
        gate.tick(now, fb.session, coherent && !break_stream ? &packet : nullptr, fb.position, limits, true);
        if (gate.state == State::Fault && gate.error == Error::Timeout) {
            std::printf("WATCHDOG_TIMEOUT received_age_ns=%llu\n",
                        static_cast<unsigned long long>(now - gate.accepted.received_ns));
            std::fflush(stdout);
            drift = .045;
            gate = Gate{};
        }
        if (gate.state == State::Active && gate.accepted.arm_mode == 2) {
            if (!gain_since) gain_since = now;
            if (now - gain_since >= 600000000ULL) {
                fb.arm_kp.fill(300.);
                if (load) bias = std::min(.018, bias + .00025);
                for (std::size_t i = 0; i < ARM_N; ++i) {
                    // Span several bridge samples so the recorder sees moving feedback.
                    fb.command[i] += std::clamp(gate.accepted.position[i] - fb.command[i], -.00005, .00005);
                    fb.position[i] = fb.command[i] - ((i == 0 || i == 7) ? bias : 0.);
                }
            }
        } else {
            gain_since = 0;
            const double step = std::min(.0005, drift);
            drift -= step;
            fb.position[0] += step;
            fb.position[7] += step;
            fb.command = fb.position;
            fb.arm_kp.fill(0.);
        }
        fb.accepted_sample = gate.accepted.sample;
        fb.arm_mode = gate.accepted.arm_mode;
        fb.state = uint64_t(gate.state);
        fb.error = uint64_t(gate.error);
        fb.timestamp_ns = now;
        ++fb.cycle_count;
        for (std::size_t i = 0; i < HAND_BEGIN; ++i)
            fb.velocity[i] = (fb.position[i] - previous_position[i]) * 1000.;
        shm.feedback.write(fb);
        next += std::chrono::milliseconds(1);
        std::this_thread::sleep_until(next);
    }
    return 0;
} catch (const std::exception &error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
}

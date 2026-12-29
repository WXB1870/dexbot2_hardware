// Included by the independent recovery-source snapshot after its helpers.
// This adapter runs only in the PDO owner thread, except the atomic CLI request
// and startup Mapping initialization. ROS never touches SOEM or drive state.
#include "received_command.hpp"
#include "hand_feedback_guard.hpp"
#include "simulation_restart.hpp"
#include "hand_stream.hpp"
#include "right_arm_pdo.hpp"
#include "velocity_feedback.hpp"
static robot_ipc::HandDriver ipc_hand_pose;
// Static strings only. Report transitions on the existing console thread.
static std::atomic<const char*> ipc_hand_notice[2]{};
static robot_ipc::Mapping ipc_mapping;
static robot_ipc::RightArmPdoMapping ipc_right_arm_pdo;
static robot_ipc::ReceivedTrace ipc_received_trace;
static robot_ipc::Limits ipc_limits;
static robot_ipc::Gate ipc_gate;
static robot_ipc::Feedback ipc_feedback;
static robot_ipc::ArmSpeedStats ipc_speed_stats;
static std::atomic<int> ipc_arm_request{0};
static std::atomic<int> ipc_cli_armed{0};
static robot_ipc::SoftImpedance ipc_soft;
static std::array<double, robot_ipc::N> ipc_actual{}, ipc_hand_target{};
static uint64_t ipc_last_period_ns = 0, ipc_begin_ns = 0, ipc_hand_begin_ns = 0;
static uint64_t ipc_next_hand_update_ns = 0;
static int ipc_hand_acks = 0;
static uint16_t ipc_ack_frames[2]{};
static bool ipc_hand_started = false;
/* Graceful release (--no-shm-release turns it off): the publisher may hand the
 * authority back with one explicit enable=2 packet instead of simply going
 * quiet. Going quiet still trips the watchdog and stops the robot; a release
 * only ends the session, so the RT keeps running, the drives keep the gains and
 * targets they already hold, and a later `shm arm` can take over again. */
static bool ipc_allow_release = true;
static std::atomic<int> ipc_release_count{0};
/* Losing the publisher (GUI closed, host powered off, cable pulled) ends the
 * session the same way an explicit release does, instead of stopping the whole
 * robot: every axis freezes where it is and the RT stays up for the next
 * takeover. `--stop-on-command-loss` restores the original coordinated stop.
 * Hardware faults, hand faults and feedback loss still stop unconditionally. */
static bool ipc_keep_alive_on_command_loss = true;
static std::atomic<int> ipc_command_loss_count{0};
static dexhand_command_snapshot_t ipc_hand_snapshot{};
static robot_ipc::HandFeedbackGuard ipc_hand_guard;
static robot_ipc::Slot<robot_ipc::HandFeedbackStats> ipc_hand_guard_report;

// Separate CLI-only snapshot: keep the shared-memory ABI and control output
// unchanged while making the arm torque path observable after both clamps.
namespace robot_ipc {
struct ArmActuationTrace {
    uint64_t timestamp_ns{}, accepted_sample{}, arm_mode{}, applied_mask{};
    std::array<double, ARM_N> target_deg{}, reference_deg{}, actual_deg{};
    std::array<double, ARM_N> kp{}, kd{}, tau_nm{};
    std::array<double, ARM_N> raw_requested{}, raw_limited{}, raw_added{};
    std::array<double, ARM_N> output_6071{}, feedback_6077{};
#if defined(ARM_CSP_L1_SWITCH_PROBE) || defined(ARM_CSP_ALL_SWITCH_PROBE)
    std::array<double, ARM_N> output_607a_deg{};
#endif
};
} // namespace robot_ipc
static robot_ipc::Slot<robot_ipc::ArmActuationTrace> ipc_arm_trace;
static uint64_t ipc_arm_trace_last_ns = 0;
static std::array<double, robot_ipc::ARM_N> ipc_arm_raw_requested{}, ipc_arm_raw_limited{}, ipc_arm_raw_added{};
static uint64_t ipc_arm_applied_mask = 0;
#ifdef ARM_CSP_ALL_SWITCH_PROBE
static std::array<double, robot_ipc::ARM_N> ipc_drive_csp_kp{};
#endif

/* Ends a session without touching the robot: the arms already fall back to the
 * drag path (target follows measurement) and the hands return to standby, so
 * only the torso/neck needs its last commanded target replaced by where it
 * actually is — otherwise it would keep travelling to a target nobody owns. */
static void ipc_freeze_body(void)
{
    float offsets[NUM_TIHU_JOINTS];
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        const auto *in = (const tihu_inputs_t *)ec_slave[TIHU_SLAVES[j]].inputs;
        if (!in) return;   // no feedback: leave the last accepted target alone
        const double actual_rad = double(in->position) / TIHU_ENCODER_COUNTS_PER_RAD;
        const double offset_deg =
            (actual_rad - double(g_tihu_zero_rad[j].load(std::memory_order_relaxed))) /
            robot_ipc::RAD;
        if (!std::isfinite(offset_deg) || std::abs(offset_deg) > TIHU_MAX_OFFSET_DEG[j]) return;
        offsets[j] = float(offset_deg);
    }
    publish_tihu_command(offsets, 1);
}

static void ipc_end_session(const char *why)
{
    ipc_freeze_body();
    ipc_gate = robot_ipc::Gate{};
    ipc_hand_started = false;
    ipc_hand_pose = {};
    ipc_hand_snapshot = {};
    ipc_cli_armed.store(0);
    printf("\n%s：各轴保持当前位置，RT 继续运行；可再次 shm arm 接管。\n", why);
}

#include "rt_stop_record.hpp"
static robot_ipc::StopRecord ipc_first_stop;
static void ipc_stop(robot_ipc::Error e, const char *where = "IPC")
{
    ipc_gate.fail(e);
    inhibit_dexhand_motion();
    g_tihu_quick_stop.store(1);
    stop_requested.store(1);
    ipc_first_stop.capture(where,e,ipc_feedback,ipc_actual,ipc_hand_pose,ipc_gate.accepted.sample);
}
static bool ipc_configure_limits()
{
    // Pinocchio is already initialized, before ec_init/SDO/servo enable.
    if (!g_pin_ready) return false;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        const int i = g_pin_qidx[j];
        const double sign = PIN_Q_SIGN[j];
        if (std::abs(sign) != 1.0) return false;
        const double a = g_pin_model.lowerPositionLimit[i] / sign;
        const double b = g_pin_model.upperPositionLimit[i] / sign;
        ipc_limits.low[j] = std::max(ipc_limits.low[j], std::min(a, b));
        ipc_limits.high[j] = std::min(ipc_limits.high[j], std::max(a, b));
        if (!std::isfinite(a) || !std::isfinite(b) || ipc_limits.low[j] >= ipc_limits.high[j]) return false;
    }
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        if (!g_tihu_mech_zero_valid[j].load() || std::abs(g_tihu_mech_sign[j].load()) != 1) {
            printf("SHM preflight: T%d mechanical zero missing; no EtherCAT start.\n", j + 1);
            return false;
        }
    }
    return true;
}
#ifdef ARM_CSP_ALL_SWITCH_PROBE
#include "profile18.inc"
#endif
// Preserve the existing controller input for its rejection boundary and Kd.
// Switching either to the corrected 0x606C scale requires separate commissioning.
static double ipc_legacy_soft_input(std::size_t joint, const inputs_t& in)
{
    return RVIZ_SIGN[joint] * double(in.velocity) / DEG_SCALE * robot_ipc::RAD;
}
static bool ipc_read_actual(uint64_t now, unsigned& hand_faults)
{
    bool ok = true;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        const auto *in = (const inputs_t *)ec_slave[JOINT_SLAVES[j]].inputs;
        if (!in) return false;
        ipc_actual[j] = raw_to_rviz_deg(j, in->position) * robot_ipc::RAD;
        ipc_feedback.status[j] = in->statusword;
        ipc_feedback.mode[j] = uint8_t(in->mode_display);
        ok &= cia402_is_operation_enabled(in->statusword) && in->mode_display == MODE_CSP;
    }
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        const auto *in = (const tihu_inputs_t *)ec_slave[TIHU_SLAVES[j]].inputs;
        if (!in) return false;
        ipc_actual[14 + j] = tihu_raw_to_mech_deg(j, in->position) * robot_ipc::RAD;
        ipc_feedback.status[14 + j] = in->statusword;
        ipc_feedback.mode[14 + j] = uint8_t(in->mode_display);
        ok &= cia402_is_operation_enabled(in->statusword) && in->mode_display == MODE_TIHU_CSP;
    }
    // The shared reset/arming gate remains strict. Only an established
    // CSP stream with distinct hand outputs may contain a raw finger fault.
    const bool local_hands = g_dexhand_position_poses && hand_profiles.impedance.valid &&
        ipc_gate.state==robot_ipc::State::Active && ipc_gate.accepted.arm_mode==2 &&
        !g_dexhand_reset_request.load() && !g_dexhand_cycle_request.load();
    std::array<robot_ipc::HandFingerSample, 10> hand_samples{};
    std::array<uint16_t, 2> hand_frames{};
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
        if (!in) return false;
        hand_frames[h] = in->txpdo_frame_count;
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            auto& sample = hand_samples[h * 5 + f];
            static_assert(sizeof(in->finger[f]) == 32, "guard requires the full 32-byte wire slice");
            std::memcpy(sample.raw.data(), &in->finger[f], sample.raw.size());
            sample.mode = in->finger[f].run_mode;
            sample.fault = dexhand_state_has_fault(h, f, in->finger[f].state);
            if(sample.fault){
                if(local_hands) hand_faults |= 1u<<h;
                else {
                    ok=false;
                    if(ipc_gate.running())
                        dexhand_note_stop_cause(h,f,in->finger[f].state,in->finger[f].run_mode);
                }
            }
            for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
                const int i = 18 + h * 15 + f * 3 + a;
                ipc_actual[i] = dexhand_actual_axis(in->finger[f], a) * 0.01 * robot_ipc::RAD;
                sample.position[a] = ipc_actual[i];
                ipc_feedback.status[i] = in->finger[f].state;
                ipc_feedback.mode[i] = in->finger[f].run_mode;
            }
        }
    }
    // Pose streams use HandDriver for individual mode and frame checks.
    ok &= ipc_hand_guard.observe(now, !g_dexhand_position_poses && ipc_gate.state == robot_ipc::State::Active,
                                 ipc_hand_acks >= 20, g_dexhand_shm_control_mode,
                                 hand_samples, hand_frames);
    for (std::size_t f = 0; f < 10; ++f) if (ipc_hand_guard.held(f))
        for (std::size_t a = 0; a < 3; ++a) ipc_actual[18 + f * 3 + a] = ipc_hand_guard.previous(f)[a];
    for (std::size_t i = 0; i < robot_ipc::N; ++i) ok &= std::isfinite(ipc_actual[i]);
    return ok;
}
static uint64_t ipc_poll_gate(bool full_feedback)
{
    robot_ipc::Command c{};
    const bool coherent = ipc_mapping.get()->command.read(c);
    // A bridge publish may finish between cycle start and the snapshot.
    // Compare against the read completion, keeping cycle timing unchanged.
    const uint64_t command_now = robot_ipc::monotonic_ns();
    // A release packet stays in shared memory after the publisher quits, so only
    // one produced during THIS session may end it; an older copy falls through to
    // the gate, which ignores pre-arm samples while Waiting.
    if (ipc_allow_release && coherent && c.received_ns >= ipc_gate.armed_at &&
        robot_ipc::pause_simulation(ipc_gate, c, command_now, ipc_mapping.get()->session,
                                    ipc_actual, ipc_limits)) {
        ipc_release_count.fetch_add(1, std::memory_order_relaxed);
        ipc_end_session("SHM 已被发布端正常释放");
        return command_now;
    }
    if (ipc_keep_alive_on_command_loss && ipc_gate.state == robot_ipc::State::Active &&
        coherent && c.enable == 0 && c.session == ipc_mapping.get()->session) {
        ipc_command_loss_count.fetch_add(1, std::memory_order_relaxed);
        ipc_end_session("指令流已结束（发布端关闭）");
        return command_now;
    }
    // Withdrawal and the original watchdog stay live during a PDO gap.
    // No command may acquire or renew authority using an incomplete sample.
    const auto *packet = coherent && (full_feedback || c.enable != 1) ? &c : nullptr;
    ipc_gate.tick(command_now, ipc_mapping.get()->session, packet, ipc_actual, ipc_limits,
#ifdef ARM_CSP_ALL_SWITCH_PROBE
                  true
#else
                  false
#endif
                  );
    if (ipc_gate.state == robot_ipc::State::Fault &&
        ipc_keep_alive_on_command_loss && ipc_gate.error == robot_ipc::Error::Timeout) {
        // Only the command watchdog is downgraded; every other fault still stops.
        ipc_command_loss_count.fetch_add(1, std::memory_order_relaxed);
        ipc_end_session("指令流超时（发布端无响应）");
        return command_now;
    }
    if (ipc_gate.state == robot_ipc::State::Fault) ipc_stop(ipc_gate.error);
    return command_now;
}
static void ipc_prepare(uint64_t now)
{
    ipc_arm_applied_mask = 0; // a stale PDO application must never look current
#ifdef ARM_CSP_ALL_SWITCH_PROBE
    ipc_drive_csp_kp.fill(0.0);
    for (int j = 0; j < NUM_JOINTS; ++j) g_arm_csp_ref_vel_deg_s[j] = 0.0;
#endif
    unsigned hand_faults=0;
    const bool feedback_ok = ipc_read_actual(now, hand_faults);
    const bool ready = feedback_ok && g_all_enabled.load() &&
        g_tihu_all_enabled.load() && dexhand_all_feedback_valid() &&
        !stop_requested.load() && !g_tihu_quick_stop.load();
    ipc_feedback.ready = ready;
    if (ipc_arm_request.exchange(0)) {
        const bool reset_ok = g_dexhand_reset_ready.load() && !g_dexhand_output_inhibit.load() &&
            !g_dexhand_reset_request.load() && g_dexhand_cycle_phase.load() == 0;
        if (!ipc_gate.arm(now, ready && reset_ok && g_zero_force_torque_bias_valid && !g_zero_force_bias_collecting)) {
            ipc_cli_armed.store(0);
            printf("SHM arm rejected: require servos ready, torque bias calibrated, valid hand reset and idle hands.\n");
        }
        else printf("SHM armed: waiting <=%.1fs for a NEW 48-joint sample near actual pose.\n",
                    ipc_gate.arm_wait_ns / 1e9);
    }
    if (!ipc_gate.running()) return;
    if (!ready) { ipc_stop(robot_ipc::Error::Feedback, "设备反馈或使能状态异常"); return; }
    const uint64_t command_now = ipc_poll_gate(true);
    if (ipc_gate.state != robot_ipc::State::Active) return;
    if (!g_dexhand_position_poses &&
        (ipc_gate.accepted.hand_action[0] || ipc_gate.accepted.hand_action[1])) {
        ipc_stop(robot_ipc::Error::Invalid); return;
    }
    ipc_received_trace.record(ipc_gate.accepted, command_now); // bounded copy, no RT printing

    if (!ipc_hand_started) {
        ipc_hand_started = true; ipc_hand_begin_ns = now; ipc_hand_acks = 0;
        ipc_hand_pose = {};
        ipc_hand_snapshot = {};
        ipc_hand_snapshot.run_mode = g_dexhand_shm_control_mode;
        ipc_next_hand_update_ns = now;
        for (int h = 0; h < 2; ++h) {
            const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
            ipc_ack_frames[h] = in->txpdo_frame_count;
        }
        for (std::size_t i = 18; i < robot_ipc::N; ++i) {
            ipc_hand_target[i] = std::clamp(ipc_actual[i], ipc_limits.low[i], ipc_limits.high[i]);
        }
    }
    if (g_dexhand_position_poses) {
        robot_ipc::Effort effort{};
        std::array<uint16_t, 10> modes{};
        std::array<uint16_t, 2> frames{};
        for (int h = 0; h < 2; ++h) {
            const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
            frames[h] = in->txpdo_frame_count;
            for (int f=0; f<5; ++f) {
                const auto& finger=in->finger[f];
                modes[h*5+f]=finger.run_mode;
                int j=h*15+f*3;
                effort[j]=finger.tip_force_raw;
                effort[j+1]=finger.joint_pitch_force_raw;
                effort[j+2]=finger.joint_yaw_force_raw;
            }
        }
        const auto& actions=ipc_gate.accepted.hand_action;
        const auto code=robot_ipc::requested_mode(actions);
        if(hand_profiles.mask && (actions[0] || actions[1]) && !(hand_profiles.mask & robot_ipc::mode_bit(code))){
            ipc_stop(robot_ipc::Error::Invalid,"手指模式未授权或标定缺失");return;
        }
        const auto fallback=hand_faults ? robot_ipc::IMP_HAND : ipc_hand_pose.run_mode();
        const auto& hold_profile=hand_profiles.get(code ? code : fallback);
        if(hand_faults && (!hold_profile.valid || hold_profile.mode!=robot_ipc::IMP_HAND ||
                           ipc_gate.accepted.arm_mode!=2)){
            ipc_stop(robot_ipc::Error::Feedback,"手部故障无法独立处置");return;
        }
        const unsigned previous_isolation=ipc_hand_pose.isolated_mask();
        const auto error = ipc_hand_pose.step(now, ipc_gate.accepted, ipc_actual, modes, frames, hold_profile, effort, hand_faults);
        if (error != robot_ipc::Error::None) { ipc_stop(error, "手指位置动作"); return; }
        const unsigned newly_isolated=ipc_hand_pose.isolated_mask() & ~previous_isolation;
        for(int h=0;h<2;++h) if(newly_isolated & (1u<<h))
            ipc_hand_notice[h].store(ipc_hand_pose.issue(h),std::memory_order_release);
        // Each pose has its own handshake. Body/arm feedback and gain checks
        // still apply; there is no simultaneous ten-finger streaming handshake.
        ipc_hand_acks = 20;
    } else {
    bool ack = true, fresh = true;
    for (int h = 0; h < 2; ++h) {
        const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
        fresh &= in->txpdo_frame_count != ipc_ack_frames[h];
        for (int f = 0; f < 5; ++f) {
            // Only a post-handshake, bounded zero-block hold can bypass a raw
            // mode-0 echo. Raw PDO memory and exported status/mode stay untouched.
            if (ipc_hand_guard.held(h * 5 + f)) continue;
            ack &= in->finger[f].run_mode == g_dexhand_shm_control_mode;
            if (in->finger[f].run_mode != DEXHAND_MODE_DISABLE &&
                in->finger[f].run_mode != g_dexhand_shm_control_mode) {
                ipc_stop(robot_ipc::Error::Feedback); return;
            }
        }
    }
    if (ipc_hand_acks >= 20 && !ack) { ipc_stop(robot_ipc::Error::Feedback); return; }
    if (ipc_hand_acks < 20) {
        if (!ack) ipc_hand_acks = 0;
        else if (fresh) {
            ++ipc_hand_acks;
            for (int h = 0; h < 2; ++h) ipc_ack_frames[h] =
                ((const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs)->txpdo_frame_count;
        }
        if (now - ipc_hand_begin_ns > 1500000000ULL) { ipc_stop(robot_ipc::Error::ModeTimeout); return; }
    }
    }
    // Existing TiHu ramps/lead limits remain authoritative, start only
    // after 20 fresh selected-mode hand echoes; never send startup all-zero poses.
    if (ipc_hand_acks >= 20) {
        float offsets[NUM_TIHU_JOINTS];
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            int32_t raw{};
            if (!tihu_mech_deg_to_raw(j, ipc_gate.accepted.position[14 + j] / robot_ipc::RAD, &raw)) {
                ipc_stop(robot_ipc::Error::Invalid); return;
            }
            offsets[j] = float((double(raw) / TIHU_ENCODER_COUNTS_PER_RAD - g_tihu_zero_rad[j].load()) / robot_ipc::RAD);
            if (!std::isfinite(offsets[j]) || std::abs(offsets[j]) > TIHU_MAX_OFFSET_DEG[j]) {
                ipc_stop(robot_ipc::Error::Invalid); return;
            }
        }
        publish_tihu_command(offsets, 1);
        std::array<double, robot_ipc::ARM_N> velocity{};
        for (int j = 0; j < NUM_JOINTS; ++j) {
            const auto *in = (const inputs_t *)ec_slave[JOINT_SLAVES[j]].inputs;
            velocity[j] = ipc_legacy_soft_input(j, *in);
        }
#ifdef ARM_CSP_ALL_SWITCH_PROBE
        {
            const auto profile = g_arm_csp_profile.load(std::memory_order_acquire);
            const double speed_deg_s = robot_ipc::profile_speed(profile);
            ipc_soft.csp_speed = speed_deg_s * robot_ipc::RAD;
            ipc_soft.csp_accel = (ipc_gate.accepted.arm_mode == 2 ? robot_ipc::profile_accel(profile)
                                                                : 2.*speed_deg_s) * robot_ipc::RAD;
            if (robot_ipc::drive_profile(*ipc_mapping.get()) != profile)
                __atomic_store_n(&ipc_mapping.get()->reserved[2], profile, __ATOMIC_RELEASE);
        }
#endif
        if (!ipc_soft.step(ipc_gate.accepted, ipc_actual, velocity, ipc_limits)) {
            ipc_stop(robot_ipc::Error::Feedback, "手臂控制"); return;
        }
#ifdef ARM_CSP_ALL_SWITCH_PROBE
        // Isolate drive CSP from the old software torque overlay on all 14
        // arms. The full position target remains held until every SDO write
        // has been verified, so a partial transition cannot start movement.
        ipc_soft.tau.fill(0.0);
        const bool drive_position_mode = ipc_gate.accepted.arm_mode == 1 ||
                                         ipc_gate.accepted.arm_mode == 2;
        if (drive_position_mode) {
            if (g_arm_csp_quiesce_cycles < 20) ++g_arm_csp_quiesce_cycles;
            if (g_arm_csp_quiesce_cycles >= 20)
                for (int j = 0; j < NUM_JOINTS; ++j)
                    g_arm_csp_kp_wanted[j].store(
#ifdef ARM_CSP_MBX_SLICED_PROBE
                        // Mode 1 is the adjustable compliant mode here: the GUI
                        // soft gains scale onto the drive's raw Kp. Mode 2 keeps
                        // the fixed tuned set with the smallest tracking error.
                        ipc_gate.accepted.arm_mode == 2 ? ARM_CSP_PROBE_KP :
                        arm_csp_scale_gui_gain(ipc_gate.accepted.arm_kp[j],
                                               robot_ipc::kp_max(j), ARM_CSP_PROBE_KP),
#else
                        ipc_gate.accepted.arm_mode == 2 ?
                        (int)ipc_gate.accepted.arm_kp[j] : ARM_CSP_PROBE_KP,
#endif
                        std::memory_order_release);
        } else {
            g_arm_csp_quiesce_cycles = 0;
            for (int j = 0; j < NUM_JOINTS; ++j)
                g_arm_csp_kp_wanted[j].store(0, std::memory_order_release);
        }
#ifdef ARM_CSP_MBX_SLICED_PROBE
        // Drive Kd applies only once drive position mode has quiesced;
        // otherwise every axis returns to its drag Kd. Console `csp kd` wins
        // everywhere; mode 1 then follows the GUI Kd, mode 2 the tuned value.
        arm_csp_kd_init_once();
        for (int j = 0; j < NUM_JOINTS; ++j) {
            const bool ready = drive_position_mode && g_arm_csp_quiesce_cycles >= 20;
            const bool console = g_arm_csp_kd_console[j].load(std::memory_order_acquire);
            const bool tuned = g_arm_csp_kd_custom[j].load(std::memory_order_acquire);
            int wanted = int(drag_kd_for_joint(j));
            if (ready && console)
                wanted = g_arm_csp_kd_request[j].load(std::memory_order_acquire);
            else if (ready && ipc_gate.accepted.arm_mode == 1)
                wanted = arm_csp_scale_gui_gain(ipc_gate.accepted.arm_kd[j],
                                                robot_ipc::kd_max(j), ARM_CSP_KD_MAX);
            else if (ready && tuned)
                wanted = g_arm_csp_kd_request[j].load(std::memory_order_acquire);
            g_arm_csp_kd_wanted[j].store(wanted, std::memory_order_release);
        }
#endif
        g_arm_csp_all_matched_rt = true;
        g_arm_csp_all_zero_rt = true;
        for (int j = 0; j < NUM_JOINTS; ++j) {
            const int applied = g_arm_csp_kp_applied[j].load(std::memory_order_acquire);
            g_arm_csp_all_matched_rt &= applied ==
                g_arm_csp_kp_wanted[j].load(std::memory_order_acquire);
            g_arm_csp_all_zero_rt &= applied == 0;
        }
        if (drive_position_mode &&
            (g_arm_csp_quiesce_cycles < 20 || !g_arm_csp_all_matched_rt)) {
            // A 14-SDO transition may take >100 ms. Do not let the software
            // reference accumulate an error and then release it all at once.
            for (int j = 0; j < NUM_JOINTS; ++j) {
                ipc_soft.reference[j] = ipc_actual[j];
                ipc_soft.motion[j].reset();
            }
        } else if (drive_position_mode) {
            // Same release condition as ipc_apply_arm's CSP target path.
            for (int j = 0; j < NUM_JOINTS; ++j)
                g_arm_csp_ref_vel_deg_s[j] = ipc_soft.motion[j].velocity / robot_ipc::RAD;
        }
        g_zero_force_enable = ipc_gate.accepted.arm_mode == 0 &&
            ipc_soft.overlay_zero() && g_arm_csp_all_zero_rt;
#elif defined(ARM_CSP_L1_SWITCH_PROBE)
        // The L1 candidate uses the drive's CSP position loop, not a second
        // software torque overlay. Hold measured 0x607A for 20 coherent
        // cycles before asking the non-RT CLI thread to write nonzero Kp.
        // Isolate the drive-CSP experiment: no software position torque on
        // any arm axis in this candidate, regardless of GUI gain fields.
        ipc_soft.tau.fill(0.0);
        if (ipc_gate.accepted.arm_mode == 1) {
            if (g_l1_csp_quiesce_cycles < 20) ++g_l1_csp_quiesce_cycles;
            if (g_l1_csp_quiesce_cycles >= 20)
                g_l1_csp_kp_wanted.store(L1_CSP_PROBE_KP, std::memory_order_release);
        } else {
            g_l1_csp_quiesce_cycles = 0;
            g_l1_csp_kp_wanted.store(0, std::memory_order_release);
        }
        const bool l1_drag_ready = g_l1_csp_kp_wanted.load(std::memory_order_acquire) == 0 &&
            g_l1_csp_kp_applied.load(std::memory_order_acquire) == 0;
        g_zero_force_enable = ipc_gate.accepted.arm_mode == 0 &&
            ipc_soft.overlay_zero() && l1_drag_ready;
#else
        // Zero-force estimator must never interpret our restoring torque as
        // human external torque. It resumes only after the overlay ramps to 0.
        g_zero_force_enable = ipc_gate.accepted.arm_mode == 0 && ipc_soft.overlay_zero();
#endif
        g_ee_admit_enable = 0;
    }
    for (std::size_t i = 18; i < robot_ipc::N; ++i) {
        // Protocol position bounds remain in force. In vendor-direct mode,
        // position error is telemetry, not an extra application-level stop.
        if (ipc_actual[i] < ipc_limits.low[i] - 5 * robot_ipc::RAD ||
            ipc_actual[i] > ipc_limits.high[i] + 5 * robot_ipc::RAD ||
            (!g_dexhand_vendor_direct && !g_dexhand_position_poses &&
             std::abs(ipc_actual[i] - ipc_hand_target[i]) >
                 DEXHAND_CMD_ERROR_STOP_DEG * robot_ipc::RAD)) {
            ipc_stop(robot_ipc::Error::Feedback, robot_ipc::NAMES[i]); return;
        }
    }
    if (g_dexhand_position_poses) {
        ipc_hand_snapshot = {};
        ipc_hand_snapshot.run_mode = ipc_hand_pose.run_mode();
        const auto& hold_profile=hand_profiles.get(ipc_hand_snapshot.run_mode);
        for (int h = 0; h < 2; ++h) for (int f = 0; f < 5; ++f) {
            if (!ipc_hand_pose.enabled(h) || (ipc_hand_pose.isolated_mask() & (1u<<h))) continue;
            ipc_hand_snapshot.enabled[h][f] = 1;
            ipc_hand_snapshot.plan_ms[h][f] = ipc_hand_pose.plan_ms;
            if(ipc_hand_snapshot.run_mode==robot_ipc::FORCE_HAND)
                ipc_hand_snapshot.stop_force[h][f]=hold_profile.cutoff[h*5+f];
            for (int a = 0; a < 3; ++a) {
                const double q = ipc_hand_pose.target[h][f * 3 + a];
                ipc_hand_target[18 + h * 15 + f * 3 + a] = q;
                ipc_hand_snapshot.target_cdeg[h][f][a] = int16_t(std::llround(q / robot_ipc::RAD * 100));
            }
        }
        return;
    }
    if (now >= ipc_next_hand_update_ns) {
        ipc_next_hand_update_ns = now + (g_dexhand_vendor_direct ? 1000000ULL : 20000000ULL);
        for (int h = 0; h < 2; ++h) for (int f = 0; f < 5; ++f) {
            // Hold the ENTIRE previous command, including plan time. No new
            // target, zero target, extrapolation or catch-up on invalid feedback.
            if (ipc_hand_guard.held(h * 5 + f)) continue;
            double travel_deg = 0;
            for (int a = 0; a < 3; ++a) {
                const int i = 18 + h * 15 + f * 3 + a;
                if (ipc_hand_acks >= 20) {
                    if (g_dexhand_vendor_direct) {
                        ipc_hand_target[i] = ipc_gate.accepted.position[i];
                    } else {
                        const double step = 5.0 * robot_ipc::RAD * 0.020;
                        const double max_lead = g_dexhand_cmd_lead_deg * robot_ipc::RAD;
                        ipc_hand_target[i] += std::clamp(ipc_gate.accepted.position[i] - ipc_hand_target[i], -step, step);
                        ipc_hand_target[i] = std::clamp(ipc_hand_target[i], ipc_actual[i] - max_lead,
                                                        ipc_actual[i] + max_lead);
                    }
                    ipc_hand_target[i] = std::clamp(ipc_hand_target[i], ipc_limits.low[i], ipc_limits.high[i]);
                }
                const auto cdeg = int16_t(std::llround(ipc_hand_target[i] / robot_ipc::RAD * 100));
                ipc_hand_snapshot.target_cdeg[h][f][a] = cdeg;
                travel_deg = std::max(travel_deg, std::abs(cdeg * 0.01 - ipc_actual[i] / robot_ipc::RAD));
            }
            ipc_hand_snapshot.enabled[h][f] = 1;
            ipc_hand_snapshot.plan_ms[h][f] =
                g_dexhand_shm_control_mode == DEXHAND_MODE_IMPEDANCE ? 0 :
                uint16_t(std::max(20.0, std::ceil(travel_deg / 5.0 * 1000.0)));
            ipc_hand_snapshot.stop_force[h][f] = 0;
        }
    }
}
static void ipc_override_hand(dexhand_command_snapshot_t *snapshot)
{
    if (ipc_gate.state != robot_ipc::State::Active) return;
    *snapshot = ipc_hand_snapshot;
    /* home_mode 豁免“未过复位门槛不得下发位置指令”，只能由 RT 自己的复位归零
     * 使用；接管路径无论如何都不得继承它。 */
    snapshot->home_mode = 0;
}
static void ipc_apply_arm(int j, const inputs_t *in, outputs_t *out)
{
    if (ipc_gate.state != robot_ipc::State::Active || ipc_hand_acks < 20 ||
        stop_requested.load() || !cia402_is_operation_enabled(in->statusword)) return;
#ifdef ARM_CSP_ALL_SWITCH_PROBE
    {
#ifdef ARM_CSP_MBX_SLICED_PROBE
        const double vff_want = g_arm_csp_vff_permille[j].load(std::memory_order_acquire) / 1000.0;
        g_arm_csp_vff_k[j] += std::clamp(vff_want - g_arm_csp_vff_k[j],
                                         -ARM_CSP_VFF_SLEW_PER_CYCLE, ARM_CSP_VFF_SLEW_PER_CYCLE);
#endif
        if (ipc_gate.accepted.arm_mode != 0 && g_arm_csp_all_matched_rt &&
            g_arm_csp_quiesce_cycles >= 20) {
            const double reference_deg = ipc_soft.reference[j] / robot_ipc::RAD;
            if (!std::isfinite(reference_deg)) { ipc_stop(robot_ipc::Error::Invalid); return; }
            out->position = rviz_deg_to_raw(j, reference_deg);
            if (ipc_gate.accepted.arm_mode == 2)
                ipc_drive_csp_kp[j] = g_arm_csp_kp_wanted[j].load(std::memory_order_acquire);
#ifdef ARM_CSP_MBX_SLICED_PROBE
            // g_arm_csp_ref_vel_deg_s is nonzero only on this released path.
            const double vff_raw = RVIZ_SIGN[j] * g_arm_csp_vff_k[j] *
                                   g_arm_csp_ref_vel_deg_s[j] * ARM_60FF_PER_DEG_S;
            out->velocity = std::clamp<int32_t>(int32_t(std::lround(vff_raw)),
                                                -ARM_CSP_VFF_MAX_RAW, ARM_CSP_VFF_MAX_RAW);
#endif
        } else if (ipc_gate.accepted.arm_mode != 0 || !g_arm_csp_all_zero_rt) {
            out->position = in->position;
        }
        g_cmd_counts[j] = out->position;
        g_target_counts[j] = out->position;
        g_cmd_pos_deg[j] = counts_to_deg(out->position);
        ipc_arm_raw_requested[j] = 0.0;
        ipc_arm_raw_limited[j] = 0.0;
        ipc_arm_raw_added[j] = 0.0;
        ipc_arm_applied_mask |= uint64_t(1) << j;
        return;
    }
#elif defined(ARM_CSP_L1_SWITCH_PROBE)
    if (j == 0) {
        const int applied = g_l1_csp_kp_applied.load(std::memory_order_acquire);
        if (ipc_gate.accepted.arm_mode == 1 &&
            g_l1_csp_kp_wanted.load(std::memory_order_acquire) == L1_CSP_PROBE_KP &&
            applied == L1_CSP_PROBE_KP) {
            const double reference_deg = ipc_soft.reference[0] / robot_ipc::RAD;
            if (!std::isfinite(reference_deg)) { ipc_stop(robot_ipc::Error::Invalid); return; }
            out->position = rviz_deg_to_raw(0, reference_deg);
            g_cmd_counts[0] = out->position;
            g_target_counts[0] = out->position;
            g_cmd_pos_deg[0] = counts_to_deg(out->position);
        } else if (ipc_gate.accepted.arm_mode == 1 || applied != 0) {
            // Both directions of the OP SDO transition remove position error
            // before a drive gain change can take effect.
            out->position = in->position;
            g_cmd_counts[0] = out->position;
            g_target_counts[0] = out->position;
            g_cmd_pos_deg[0] = counts_to_deg(out->position);
        }
        ipc_arm_raw_requested[0] = 0.0;
        ipc_arm_raw_limited[0] = 0.0;
        ipc_arm_raw_added[0] = 0.0;
        ipc_arm_applied_mask |= 1ULL;
        return;
    }
#endif
    // Use the existing calibrated torque-current slope and sign. Subtract its
    // intercept so a ZERO overlay is exactly zero even with an affine fit.
    const double raw_requested =
        torque_nm_to_raw(j, PIN_Q_SIGN[j] * ipc_soft.tau[j]) - torque_nm_to_raw(j, 0.0);
    if (!std::isfinite(raw_requested)) { ipc_stop(robot_ipc::Error::Invalid); return; }
    const double raw_limited = std::clamp(raw_requested, -200.0, 200.0); // existing limit
    const int16_t raw_before = out->torque;
    out->torque = clamp_i16_from_double(double(raw_before) + raw_limited, GRAVITY_FF_MAX_RAW_ABS);
    ipc_arm_raw_requested[j] = raw_requested;
    ipc_arm_raw_limited[j] = raw_limited;
    ipc_arm_raw_added[j] = double(out->torque) - double(raw_before);
    ipc_arm_applied_mask |= uint64_t(1) << j;
}
static void ipc_publish_right_arm_pdo(bool stopping)
{
    auto *region = ipc_right_arm_pdo.get();
    if (!region) return;
    robot_ipc::RightArmPdo sample{};
    sample.session = ipc_feedback.session;
    sample.timestamp_ns = ipc_feedback.timestamp_ns;
    sample.cycle = ipc_feedback.cycle_count;
    sample.accepted_sample = ipc_feedback.accepted_sample;
    sample.wkc = ipc_feedback.wkc;
    sample.expected_wkc = ipc_feedback.expected_wkc;
    const bool frame_valid = !stopping && sample.expected_wkc && sample.wkc >= sample.expected_wkc;
    sample.copy_context(ipc_feedback.position, frame_valid && ipc_feedback.ready);
    for (std::size_t i = 0; i < robot_ipc::RIGHT_ARM_N; ++i) {
        const auto joint = i + robot_ipc::RIGHT_ARM_N;
        const auto *in = (const inputs_t *)ec_slave[JOINT_SLAVES[joint]].inputs;
        sample.position_rad[i] = sample.velocity_rad_s[i] = NAN;
        if (!in) continue;
        sample.position_rad[i] = raw_to_rviz_deg(joint, in->position) * robot_ipc::RAD;
        if (ipc_feedback.velocity_mask & (uint64_t{1} << joint))
            sample.velocity_rad_s[i] = ipc_feedback.velocity[joint];
        sample.torque_raw[i] = in->torque;
        sample.statusword[i] = in->statusword;
        if (frame_valid && cia402_is_operation_enabled(in->statusword) && in->mode_display == MODE_CSP)
            sample.valid_mask |= uint16_t{1} << i;
    }
    region->feedback.write(sample);
}
static void ipc_publish(uint64_t now, bool stopping = false)
{
    if (!ipc_mapping.get()) return;
    // Ten-millisecond cadence keeps the CLI snapshot fresh without copying
    // another ~1 kB through atomic words on every 1 ms PDO cycle.
    if (stopping || !ipc_arm_trace_last_ns || now < ipc_arm_trace_last_ns ||
        now - ipc_arm_trace_last_ns >= 10000000ULL) {
        robot_ipc::ArmActuationTrace arm_trace{};
        arm_trace.timestamp_ns = now;
        arm_trace.accepted_sample = ipc_gate.accepted.sample;
        arm_trace.arm_mode = ipc_gate.accepted.arm_mode;
        arm_trace.applied_mask = stopping ? 0 : ipc_arm_applied_mask;
        for (std::size_t j = 0; j < robot_ipc::ARM_N; ++j) {
            const auto *in = (const inputs_t *)ec_slave[JOINT_SLAVES[j]].inputs;
            const auto *out = (const outputs_t *)ec_slave[JOINT_SLAVES[j]].outputs;
            arm_trace.target_deg[j] = ipc_gate.accepted.position[j] / robot_ipc::RAD;
            arm_trace.reference_deg[j] = ipc_soft.reference[j] / robot_ipc::RAD;
            arm_trace.actual_deg[j] = ipc_actual[j] / robot_ipc::RAD;
            arm_trace.kp[j] = ipc_soft.kp[j];
            arm_trace.kd[j] = ipc_soft.kd[j];
            arm_trace.tau_nm[j] = ipc_soft.tau[j];
            const bool applied = arm_trace.applied_mask & (uint64_t(1) << j);
            arm_trace.raw_requested[j] = applied ? ipc_arm_raw_requested[j] : NAN;
            arm_trace.raw_limited[j] = applied ? ipc_arm_raw_limited[j] : NAN;
            arm_trace.raw_added[j] = applied ? ipc_arm_raw_added[j] : NAN;
            arm_trace.output_6071[j] = out ? out->torque : NAN;
            arm_trace.feedback_6077[j] = in ? in->torque : NAN;
#if defined(ARM_CSP_L1_SWITCH_PROBE) || defined(ARM_CSP_ALL_SWITCH_PROBE)
            arm_trace.output_607a_deg[j] = out ? raw_to_rviz_deg(j, out->position) : NAN;
#endif
        }
        ipc_arm_trace.write(arm_trace);
        ipc_arm_trace_last_ns = now;
    }
    ipc_feedback.session = ipc_mapping.get()->session;
    ipc_feedback.timestamp_ns = now;
    ipc_feedback.position = ipc_actual;
    // The internal cached angle is NOT a new measurement: NaN marks just
    // these 3 unavailable axes, raw mode remains 0.
    // The bridge skips this JointState sample (but not the command stream).
    for (std::size_t f = 0; f < 10; ++f) if (ipc_hand_guard.held(f))
        for (std::size_t a = 0; a < 3; ++a) ipc_feedback.position[18 + f * 3 + a] = NAN;
    ipc_feedback.accepted_sample = ipc_gate.accepted.sample;
    ipc_feedback.state = uint64_t(stopping ? robot_ipc::State::Stopped : ipc_gate.state);
    ipc_feedback.error = uint64_t(ipc_gate.error);
    ipc_feedback.hand_reset_ready = g_dexhand_reset_ready.load();
    ipc_hand_pose.publish(ipc_feedback);
    ipc_feedback.arm_mode = ipc_gate.accepted.arm_mode;
    ipc_feedback.arm_kp = ipc_soft.kp; ipc_feedback.arm_kd = ipc_soft.kd;
#ifdef ARM_CSP_ALL_SWITCH_PROBE
    if (ipc_feedback.arm_mode == 2) {
        ipc_feedback.arm_kp.fill(0.0);
        if (!stopping && ipc_gate.state == robot_ipc::State::Active)
            ipc_feedback.arm_kp = ipc_drive_csp_kp;
    }
#endif
    ipc_feedback.impedance_tau = ipc_soft.tau;
    ipc_feedback.wkc = std::max(0, wkc.load()); ipc_feedback.expected_wkc = expectedWKC;
    ipc_feedback.velocity_mask = 0;
    if (!stopping && ipc_feedback.expected_wkc && ipc_feedback.wkc >= ipc_feedback.expected_wkc) {
        for (std::size_t j = 0; j < robot_ipc::ARM_N; ++j) {
            const auto *in = (const inputs_t *)ec_slave[JOINT_SLAVES[j]].inputs;
            if (!in) continue;
            ipc_feedback.velocity[j] = robot_ipc::arm_feedback_rad_s(in->velocity, RVIZ_SIGN[j]);
            if (!std::isfinite(ipc_feedback.velocity[j])) continue;
            ipc_feedback.velocity_mask |= uint64_t{1} << j;
        }
        if (ipc_gate.state == robot_ipc::State::Active) ipc_speed_stats.observe(ipc_feedback, now);
        for (std::size_t j = 0; j < NUM_TIHU_JOINTS; ++j) {
            const auto *in = (const tihu_inputs_t *)ec_slave[TIHU_SLAVES[j]].inputs;
            if (!in || !std::isfinite(ipc_feedback.position[robot_ipc::BODY_BEGIN + j])) continue;
            const auto axis = robot_ipc::BODY_BEGIN + j;
            ipc_feedback.velocity[axis] = tihu_velocity_in_mech_frame(j, *in);
            if (!std::isfinite(ipc_feedback.velocity[axis])) continue;
            ipc_feedback.velocity_mask |= uint64_t{1} << axis;
        }
    }
    for (int j = 0; j < 14; ++j)
        ipc_feedback.command[j] = raw_to_rviz_deg(j, g_cmd_counts[j]) * robot_ipc::RAD;
    for (int j = 0; j < 4; ++j) {
        const auto *out = (const tihu_outputs_t *)ec_slave[TIHU_SLAVES[j]].outputs;
        ipc_feedback.command[14 + j] = out ? tihu_raw_to_mech_deg(j, out->position) * robot_ipc::RAD : NAN;
    }
    for (int h = 0; h < 2; ++h) for (int f = 0; f < 5; ++f) for (int a = 0; a < 3; ++a)
        ipc_feedback.command[18 + h * 15 + f * 3 + a] =
            (ipc_gate.state == robot_ipc::State::Active ? ipc_hand_snapshot.target_cdeg[h][f][a] * .01 * robot_ipc::RAD : NAN);
    ipc_mapping.get()->feedback.write(ipc_feedback);
    ipc_publish_right_arm_pdo(stopping);
    ipc_hand_guard_report.write(ipc_hand_guard.stats);
}
// CLI/main thread only: no printing or locks in the 1 ms feedback guard.
static void ipc_print_hand_guard_summary()
{
    robot_ipc::HandFeedbackStats s{};
    if (!ipc_hand_guard_report.read(s)) return;
    printf("Hand feedback guard: hold_budget_ms=%.0f held_mask=0x%03llX bursts=%llu held_frames=%llu recovered=%llu max_burst=%llu rejected=%llu reason=%s last_finger=%s\n",
           ipc_hand_guard.hold_budget_ns() / 1000000.0,
           (unsigned long long)s.held_mask, (unsigned long long)s.bursts,
           (unsigned long long)s.held_frames, (unsigned long long)s.recovered,
           (unsigned long long)s.max_burst_frames, (unsigned long long)s.rejected,
           robot_ipc::hand_reject_name(robot_ipc::HandReject(s.reason)),
           s.last_finger < 10 ? robot_ipc::NAMES[18 + s.last_finger * 3] : "none");
    if (g_dexhand_stop_cause[0])
        printf("Hand stop cause: %s（本次运行首个手部停机原因）\n", g_dexhand_stop_cause);
    bool any = false;
    for (std::size_t f = 0; f < 10; ++f) any |= s.zero_frames[f] != 0;
    if (!any) return;
    printf("Hand zero blocks per finger (bursts/frames):");
    for (std::size_t f = 0; f < 10; ++f)
        if (s.zero_frames[f])
            printf(" %s %llu/%llu", robot_ipc::NAMES[18 + f * 3],
                   (unsigned long long)s.zero_bursts[f], (unsigned long long)s.zero_frames[f]);
    printf("\n");
}
static bool ipc_cli(char *line)
{
    if (command_is_exact(line, "shm arm diag")) {
        robot_ipc::ArmActuationTrace d{};
        if (!ipc_arm_trace.read(d)) printf("ARM DIAG: 快照尚未就绪，请重试。\n");
        else {
            const uint64_t now = robot_ipc::monotonic_ns();
            const double age_ms = now >= d.timestamp_ns ? double(now - d.timestamp_ns) / 1e6 : NAN;
            printf("ARM DIAG accepted_sample=%llu arm_mode=%llu age_ms=%.3f applied_mask=0x%04llX; 0x6071是待发送输出、0x6077是最新输入，均为原始单位；tau为软件计算Nm。\n",
                   (unsigned long long)d.accepted_sample, (unsigned long long)d.arm_mode, age_ms,
                   (unsigned long long)d.applied_mask);
            for (std::size_t j = 0; j < robot_ipc::ARM_N; ++j)
                printf(" %-19s goal=%+8.3f ref=%+8.3f q=%+8.3f deg Kp=%6.3f Kd=%5.3f tau=%+7.3fNm raw_request=%+8.1f raw_limit=%+7.1f raw_added=%+7.1f 0x6071=%+7.1f 0x6077=%+7.1f %s\n",
                       robot_ipc::NAMES[j], d.target_deg[j], d.reference_deg[j], d.actual_deg[j],
                       d.kp[j], d.kd[j], d.tau_nm[j], d.raw_requested[j], d.raw_limited[j],
                       d.raw_added[j], d.output_6071[j], d.feedback_6077[j],
                       (d.applied_mask & (uint64_t(1) << j)) ? "applied" : "not-applied");
#ifdef ARM_CSP_L1_SWITCH_PROBE
            printf(" L1 CSP drive Kp applied=%d requested=%d 0x607A=%+.3fdeg (software Kp/Kd above are not drive gains)\n",
                   g_l1_csp_kp_applied.load(std::memory_order_acquire),
                   g_l1_csp_kp_wanted.load(std::memory_order_acquire),
                   d.output_607a_deg[0]);
#endif
#ifdef ARM_CSP_ALL_SWITCH_PROBE
            printf("CSP drive Kp: software Kp/Kd/tau above are NOT drive gains.\n");
            for (int j = 0; j < NUM_JOINTS; ++j)
                printf(" %-19s requested_Kp=%d drive_Kp=%d 0x607A=%+.3fdeg\n",
                       robot_ipc::NAMES[j],
                       g_arm_csp_kp_wanted[j].load(std::memory_order_acquire),
                       g_arm_csp_kp_applied[j].load(std::memory_order_acquire),
                       d.output_607a_deg[j]);
#endif
        }
        return true;
    }
    if (command_is_exact(line, "shm rx")) {
        robot_ipc::ReceivedCommand rx{};
        robot_ipc::Feedback f{};
        if (!ipc_received_trace.read(rx))
            printf("RX: 尚无已接受的指令（或快照正在更新）。未 shm arm 时不接管；此命令不会使能。\n");
        else if (!ipc_mapping.get()->feedback.read(f))
            printf("RX: 状态正在更新，请重试。\n");
        else {
            printf("RX为接管后接受的目标，不是实际角/PDO输出；手指顺序拇/食/中/无名/小，每组tip/pitch/yaw。\n");
            robot_ipc::print_received(rx, f.state, f.error, robot_ipc::monotonic_ns());
        }
        return true;
    }
    if (command_is_exact(line, "shm arm")) {
        if (!ipc_cli_armed.exchange(1)) ipc_arm_request.store(1);
        else printf("SHM already armed/requested; no re-arm while active.\n");
        return true;
    }
    if (command_is_exact(line, "shm status") || command_is_exact(line, "p") ||
        command_is_exact(line, "shm detail")) {
        robot_ipc::Feedback f{};
        if (ipc_mapping.get()->feedback.read(f)) {
            printf("SHM state=%llu error=%llu ready=%llu reset=%llu accepted=%llu WKC=%llu/%llu max_period=%lluns max_work=%lluns overruns=%llu\n",
                (unsigned long long)f.state, (unsigned long long)f.error, (unsigned long long)f.ready,
                (unsigned long long)f.hand_reset_ready, (unsigned long long)f.accepted_sample,
                (unsigned long long)f.wkc, (unsigned long long)f.expected_wkc,
                (unsigned long long)f.max_period_ns, (unsigned long long)f.max_work_ns,
                (unsigned long long)f.overrun_count);
            printf("arm_mode=%llu cycles=%llu work_overruns=%llu; shm detail 查看角度/Kp/Kd。\n",
                   (unsigned long long)f.arm_mode, (unsigned long long)f.cycle_count,
                   (unsigned long long)f.work_overrun_count);
            ipc_print_hand_guard_summary();
            if (g_dexhand_position_poses) {
                printf("Hand poses: phase 0=idle 1=arming 2=moving 3=standby-wait 4=done; result 0=pending 1=reached 2=short 3=timeout\n");
                for (int h = 0; h < 2; ++h)
                    printf(" %s action=%llu phase=%llu result=%llu (phase=4 means standby acknowledged)\n",
                           h ? "right" : "left", (unsigned long long)f.hand_action[h],
                           (unsigned long long)f.hand_phase[h], (unsigned long long)f.hand_result[h]);
            }
            if (command_is_exact(line, "shm detail")) {
                for (std::size_t j = 0; j < robot_ipc::N; ++j) {
                    printf(" %-22s q=%+8.3f cmd=%+8.3f deg sw=0x%04llX mode=0x%04llX",
                           robot_ipc::NAMES[j], f.position[j] / robot_ipc::RAD,
                           f.command[j] / robot_ipc::RAD,
                           (unsigned long long)f.status[j], (unsigned long long)f.mode[j]);
                    if (j < robot_ipc::ARM_N)
                        printf(" Kp=%.3f Kd=%.3f tau=%+.3fNm", f.arm_kp[j], f.arm_kd[j], f.impedance_tau[j]);
                    printf("\n");
                }
            }
        } else printf("SHM反馈正在更新，请重试。\n");
        return true;
    }
    if (command_is_exact(line, "shm stop") || command_is_exact(line, "q") ||
        command_is_exact(line, "hand stop") || command_is_exact(line, "hand disable") ||
        command_is_exact(line, "hand cycle stop")) {
        // CLI does not touch shared Gate or PDO; existing stop flag wakes owner.
        stop_requested.store(1); return true;
    }
    /* 只读核对：躯干俯仰是否以正确的符号进入重力模型。
     * Kp=0 时驱动器实测力矩就是重力负载，两列同号且量级接近即为正确；
     * 若躯干明显弯曲而两列符号相反，说明 TIHU_PIN_Q_SIGN 接反了。
     * 不写任何输出、不改变任何状态。 */
    if (command_is_exact(line, "grav")) {
        printf("\n躯干实测：");
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            const auto *in = (const tihu_inputs_t *)ec_slave[TIHU_SLAVES[j]].inputs;
            printf(" %s=%+.2f", TIHU_LABELS[j],
                   in ? tihu_raw_to_mech_deg(j, in->position) : NAN);
        }
        printf("（负角向前；只有 T1/T2 进入重力模型）\n");
        printf(" %-6s %12s %12s %10s\n", "关节", "模型重力Nm", "实测力矩raw", "下发FFraw");
        for (int j = 0; j < NUM_JOINTS; ++j) {
            const auto *in = (const inputs_t *)ec_slave[JOINT_SLAVES[j]].inputs;
            printf(" %-6s %12.3f %12d %10d\n", JOINT_LABELS[j], g_gravity_tau_nm[j],
                   in ? (int)in->torque : 0, (int)g_torque_ff_raw[j]);
        }
        printf("判读：Kp=0 时实测力矩即重力负载。两列同号、量级相当 => 俯仰符号正确；"
               "躯干明显弯曲时若符号相反，则 TIHU_PIN_Q_SIGN 接反。\n");
        return true;
    }
#ifdef ARM_CSP_ALL_SWITCH_PROBE
    if (std::strncmp(line, "csp speed", 9) == 0 &&
        (line[9] == '\0' || line[9] == ' ' || line[9] == '\t' ||
         line[9] == '\r' || line[9] == '\n')) {
        uint64_t profile = 0;
        char extra = 0;
        const bool show = std::sscanf(line + 9, " %c", &extra) < 1;
        if (!show && !parse_arm_profile(line+9, profile)) {
            printf("速度或加速度无效。模式2单参数沿用 V18 档位，30 对应 300，其余为速度数值的两倍。\n");
            return true;
        }
        if (!show) g_arm_csp_profile.store(profile, std::memory_order_release);
        const auto now = g_arm_csp_profile.load(std::memory_order_acquire);
        printf("CSP双臂限速 %.2f deg/s，模式2加速度 %.2f deg/s^2\n",
               robot_ipc::profile_speed(now), robot_ipc::profile_accel(now));
        return true;
    }
    if (std::strncmp(line, "csp ff", 6) == 0 &&
        (line[6] == '\0' || line[6] == ' ' || line[6] == '\t' ||
         line[6] == '\r' || line[6] == '\n')) {
        char label[8] = {0};
        double frac = NAN;
        char extra = 0;
        int joint = -1; // -1: all joints
        const char *args = line + 6;
        bool ok = true, set = false;
        if (std::sscanf(args, " %7s %lf %c", label, &frac, &extra) == 2) {
            for (int j = 0; j < NUM_JOINTS; ++j)
                if (std::strcmp(label, JOINT_LABELS[j]) == 0) joint = j;
            ok = joint >= 0; set = true;
        } else if (std::sscanf(args, " %lf %c", &frac, &extra) == 1) {
            set = true;
        } else {
            ok = std::sscanf(args, " %c", &extra) < 1;
        }
        if (!ok || (set && !(frac >= 0.0 && frac <= 1.0))) {
            printf("用法: csp ff | csp ff <0..1> | csp ff L1..R7 <0..1>（bc比例，RT每秒最多变化1.0）\n");
            return true;
        }
        if (set) {
            for (int j = 0; j < NUM_JOINTS; ++j) {
                if (joint >= 0 && j != joint) continue;
                g_arm_csp_ref_ff_permille[j].store(int(std::lround(frac * 1000.0)),
                                                   std::memory_order_release);
                g_arm_csp_ref_ff_custom[j].store(true, std::memory_order_release);
            }
        }
        printf("CSP参考方向摩擦前馈（仅驱动位置模式；最终仍受最大补偿限幅）：\n");
        for (int j = 0; j < NUM_JOINTS; ++j) {
            const double f = arm_csp_ref_ff_target(j);
            printf(" %s ff=%.3f x bc %.0fmA = %.0fmA (max %.0fmA)%s\n", JOINT_LABELS[j], f,
                   DEADZONE_BC_OVERRIDE_MA_J[j],
                   std::min(f * DEADZONE_BC_OVERRIDE_MA_J[j], DEADZONE_MAX_COMP_MA_J[j]),
                   DEADZONE_MAX_COMP_MA_J[j],
                   g_arm_csp_ref_ff_custom[j].load(std::memory_order_acquire) ? "" : " [默认]");
        }
        return true;
    }
#endif
#ifdef ARM_CSP_MBX_SLICED_PROBE
    if (std::strncmp(line, "csp vff", 7) == 0 &&
        (line[7] == '\0' || line[7] == ' ' || line[7] == '\t' ||
         line[7] == '\r' || line[7] == '\n')) {
        char label[8] = {0};
        double frac = NAN;
        char extra = 0;
        int joint = -1; // -1: all joints
        const char *args = line + 7;
        bool ok = true, set = false;
        if (std::sscanf(args, " %7s %lf %c", label, &frac, &extra) == 2) {
            for (int j = 0; j < NUM_JOINTS; ++j)
                if (std::strcmp(label, JOINT_LABELS[j]) == 0) joint = j;
            ok = joint >= 0; set = true;
        } else if (std::sscanf(args, " %lf %c", &frac, &extra) == 1) {
            set = true;
        } else {
            ok = std::sscanf(args, " %c", &extra) < 1;
        }
        if (!ok || (set && !(frac >= 0.0 && frac <= 1.0))) {
            printf("用法: csp vff | csp vff <0..1> | csp vff L1..R7 <0..1>（参考速度写入0x60FF的比例，限幅±%d）\n",
                   ARM_CSP_VFF_MAX_RAW);
            return true;
        }
        for (int j = 0; set && j < NUM_JOINTS; ++j) {
            if (joint >= 0 && j != joint) continue;
            g_arm_csp_vff_permille[j].store(int(std::lround(frac * 1000.0)), std::memory_order_release);
        }
        printf("CSP速度前馈 0x60FF = k x 参考速度 x %.0f/(deg/s)，限幅±%d，RT每秒最多变化1.0：\n",
               ARM_60FF_PER_DEG_S, ARM_CSP_VFF_MAX_RAW);
        for (int j = 0; j < NUM_JOINTS; ++j)
            printf(" %s k=%.3f\n", JOINT_LABELS[j],
                   g_arm_csp_vff_permille[j].load(std::memory_order_acquire) / 1000.0);
        return true;
    }
    if (std::strncmp(line, "csp trace", 9) == 0 &&
        (line[9] == '\0' || line[9] == ' ' || line[9] == '\t' ||
         line[9] == '\r' || line[9] == '\n')) {
        char word[8] = {0};
        char extra = 0;
        const int n = std::sscanf(line + 9, " %7s %c", word, &extra);
        int joint = -2; // -2: invalid
        if (n == 1 && std::strcmp(word, "off") == 0) joint = -1;
        for (int j = 0; n == 1 && j < NUM_JOINTS; ++j)
            if (std::strcmp(word, JOINT_LABELS[j]) == 0) joint = j;
        for (int j = 0; n == 1 && j < NUM_TIHU_JOINTS; ++j)
            if (std::strcmp(word, TIHU_LABELS[j]) == 0) joint = NUM_JOINTS + j;
        if (n == 1 && joint == -2) {
            printf("用法: csp trace | csp trace L1..R7|T1..T4 | csp trace off（只读逐周期记录，每段运动结束写 /tmp/arm_csp_trace_*.csv）\n");
            return true;
        }
        if (n == 1) g_arm_csp_mt_joint.store(joint, std::memory_order_release);
        const int now = g_arm_csp_mt_joint.load(std::memory_order_acquire);
        printf("CSP trace: %s\n", now < 0 ? "off" :
               now < NUM_JOINTS ? JOINT_LABELS[now] : TIHU_LABELS[now - NUM_JOINTS]);
        return true;
    }
    if (std::strncmp(line, "csp tlead", 9) == 0 &&
        (line[9] == '\0' || line[9] == ' ' || line[9] == '\t' ||
         line[9] == '\r' || line[9] == '\n')) {
        double deg = NAN;
        char extra = 0;
        const int n = std::sscanf(line + 9, " %lf %c", &deg, &extra);
        const bool show = std::sscanf(line + 9, " %c", &extra) < 1;
        if (!show && !(n == 1 && deg * 1000.0 >= TIHU_LEAD_MIN_MDEG &&
                       deg * 1000.0 <= TIHU_LEAD_MAX_MDEG)) {
            printf("用法: csp tlead | csp tlead <%.1f..%.1f>（TiHu CSP指令相对实测角的最大超前deg，活动位置模式上限10.0，其余上限0.5）\n",
                   TIHU_LEAD_MIN_MDEG / 1000.0, TIHU_LEAD_MAX_MDEG / 1000.0);
            return true;
        }
        if (!show) g_tihu_lead_mdeg.store(int(std::lround(deg * 1000.0)), std::memory_order_release);
        printf("TiHu活动位置超前窗口 %.3f deg（4轴共用，其他模式最多0.5）；夹住时插值速度清零=%s\n",
               g_tihu_lead_mdeg.load(std::memory_order_acquire) / 1000.0,
               g_tihu_clamp_reset.load(std::memory_order_acquire) ? "on" : "off");
        return true;
    }
    if (std::strncmp(line, "csp treset", 10) == 0 &&
        (line[10] == '\0' || line[10] == ' ' || line[10] == '\t' ||
         line[10] == '\r' || line[10] == '\n')) {
        char word[8] = {0};
        char extra = 0;
        const int n = std::sscanf(line + 10, " %7s %c", word, &extra);
        if (n == 1 && std::strcmp(word, "on") == 0) g_tihu_clamp_reset.store(1, std::memory_order_release);
        else if (n == 1 && std::strcmp(word, "off") == 0) g_tihu_clamp_reset.store(0, std::memory_order_release);
        else if (n >= 1) {
            printf("用法: csp treset | csp treset on|off（TiHu指令被超前窗口夹住时是否清零插值速度，默认on）\n");
            return true;
        }
        printf("TiHu超前窗口 %.3f deg；夹住时插值速度清零=%s\n",
               g_tihu_lead_mdeg.load(std::memory_order_acquire) / 1000.0,
               g_tihu_clamp_reset.load(std::memory_order_acquire) ? "on" : "off");
        return true;
    }
    if (std::strncmp(line, "csp kd", 6) == 0 &&
        (line[6] == '\0' || line[6] == ' ' || line[6] == '\t' ||
         line[6] == '\r' || line[6] == '\n')) {
        char label[8] = {0};
        char extra = 0;
        long value = -1;
        int joint = -1; // -1: all joints
        const char *args = line + 6;
        bool ok = true, set = false, reset = false;
        char word[8] = {0};
        if (std::sscanf(args, " %7s %ld %c", label, &value, &extra) == 2) {
            for (int j = 0; j < NUM_JOINTS; ++j)
                if (std::strcmp(label, JOINT_LABELS[j]) == 0) joint = j;
            ok = joint >= 0; set = true;
        } else if (std::sscanf(args, " %7s %7s %c", label, word, &extra) == 2 &&
                   std::strcmp(word, "drag") == 0) {
            for (int j = 0; j < NUM_JOINTS; ++j)
                if (std::strcmp(label, JOINT_LABELS[j]) == 0) joint = j;
            ok = joint >= 0; reset = true;
        } else if (std::sscanf(args, " %7s %c", word, &extra) == 1 &&
                   std::strcmp(word, "drag") == 0) {
            reset = true;
        } else if (std::sscanf(args, " %ld %c", &value, &extra) == 1) {
            set = true;
        } else {
            ok = std::sscanf(args, " %c", &extra) < 1;
        }
        if (!ok || (set && (value < 0 || value > ARM_CSP_KD_MAX))) {
            printf("用法: csp kd | csp kd <0..%d> | csp kd L1..R7 <0..%d> | csp kd [L1..R7] drag\n",
                   ARM_CSP_KD_MAX, ARM_CSP_KD_MAX);
            return true;
        }
        for (int j = 0; (set || reset) && j < NUM_JOINTS; ++j) {
            if (joint >= 0 && j != joint) continue;
            if (set) g_arm_csp_kd_request[j].store(int(value), std::memory_order_release);
            g_arm_csp_kd_custom[j].store(set, std::memory_order_release);
            g_arm_csp_kd_console[j].store(set, std::memory_order_release);
        }
        printf("驱动Kd 0x60FB:02（仅驱动位置模式生效；未用 csp kd 覆盖时，模式1跟随GUI Kd、"
               "模式2用调校默认值；离开该模式恢复拖动值，写入后读回校验）：\n");
        for (int j = 0; j < NUM_JOINTS; ++j) {
            const bool custom = g_arm_csp_kd_custom[j].load(std::memory_order_acquire);
            printf(" %s request=%s drag=%d wanted=%d drive=%d\n", JOINT_LABELS[j],
                   custom ? std::to_string(g_arm_csp_kd_request[j].load(std::memory_order_acquire)).c_str()
                          : "drag",
                   int(drag_kd_for_joint(j)),
                   g_arm_csp_kd_wanted[j].load(std::memory_order_acquire),
                   g_arm_csp_kd_applied[j].load(std::memory_order_acquire));
        }
        return true;
    }
#endif
    if (command_is_exact(line, "h") || command_is_exact(line, "help")) {
        printf("shm arm 接管 | shm status/p 简要状态 | shm detail 48轴/Kp/Kd | shm arm diag 双臂力矩路径 | shm rx 已接受目标 | shm stop/q 全身停机\n"
               "hand reset 复位 | hand clearerr <left|right> <finger> 逐指清除错误\n"
               "hand status 手反馈 | m 0/1 零力开关 | tb 偏置标定 | h 帮助\n"
               "复位/m/tb仅未接管时可用；运动目标全部来自ROS2，Ctrl-C也可停机。\n");
#ifdef ARM_CSP_ALL_SWITCH_PROBE
        printf("csp speed [速度deg/s [位置模式加速度deg/s^2]] 默认2/4，模式2单参数30对应300，其余按2倍计算\n");
        printf("csp ff [L1..R7] [0..1] 查看/设置驱动位置模式的参考方向摩擦前馈（bc比例），接管中也可用\n");
#ifdef ARM_CSP_MBX_SLICED_PROBE
        printf("csp kd [L1..R7] [0..%d|drag] 查看/设置驱动位置模式的驱动Kd，接管中也可用\n", ARM_CSP_KD_MAX);
        printf("csp vff [L1..R7] [0..1] 查看/设置驱动位置模式的0x60FF速度前馈比例（默认0关闭）\n");
        printf("csp tlead / csp treset 查看TiHu超前窗口与夹紧复位（活动位置流最大10，其他最大0.5）\n");
        printf("csp trace [L1..R7|T1..T4|off] 只读逐周期记录单关节 607A/6064/606C/6077/6071，每段运动后写 /tmp CSV\n");
#endif
#endif
        return true;
    }
    if (command_is_exact(line, "hand reset") || command_is_exact(line, "m 0") ||
        command_is_exact(line, "m 1") || command_is_exact(line, "tb")) {
        robot_ipc::Feedback f{};
        if (!ipc_mapping.get()->feedback.read(f) || f.state != uint64_t(robot_ipc::State::Disarmed) ||
            ipc_cli_armed.load()) { printf("Manual mode/reset rejected while SHM armed/active.\n"); return true; }
        return false;
    }
    if (command_is_exact(line, "hand status") ||
        command_is_exact(line, "hand reset status") ||
        strncmp(line, "hand clearerr", 13) == 0) return false;
    printf("SHM variant: command blocked; type h for allowed commands.\n");
    return true;
}

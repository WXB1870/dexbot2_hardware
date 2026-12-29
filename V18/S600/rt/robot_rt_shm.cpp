/* Independent ROS2/shared-memory variant, snapshot of recovery source.
 * Original source SHA256: e12a227055cec817c38d482fbe89cdd59b1a63577545c185722709a85cc00af6
 * Retains zero-force/gravity logic and mixed-bus recovery. Adds locally armed
 * 48-position + arm software Kp/Kd IPC control; no ROS/DDS in this executable.
 * See README.md; hardware is NEVER started without --hardware.
 */
#define DUAL_ARM_TIHU_POSITION_HOLD_ONLY 1
#define DUAL_ARM_TIHU_AUTO_DISCOVERY 1
#define DUAL_ARM_USE_CURRENT_ENDDRAG_DEFAULTS 1
#define DUAL_ARM_TIHU_RELEASE_BRAKES_PREOP 0
#define DUAL_ARM_TIHU_CSP_POSITION_HOLD 1
#define DUAL_ARM_TIHU_PROVEN_MIXED_STARTUP 1
#define DUAL_ARM_TIHU_OFFICIAL_CSP_STARTUP 1
#define DUAL_ARM_TIHU_MANUAL_POSITION_COMMANDS 1
#define DUAL_ARM_DEXHAND_POSITION_CONTROL 1
#define DUAL_ARM_DEXHAND_ARM_POSITION_CONTROL 0
#define DUAL_ARM_STARTUP_FAULT_RECOVERY 1


#define DUAL_ARM_LEFT_PAYLOAD_HOLD 0

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>
#include <sched.h>
#include <sys/mman.h>
#include <math.h>
#include <signal.h>
#include <sys/select.h>
#include <pthread.h>

#include <algorithm>
#include <atomic>
#include <memory>
#include <exception>
#include <stdexcept>
#include "ipc_mapping.hpp"
#include "soft_impedance.hpp"
#include "velocity_feedback.hpp"
#include "rt_console.hpp"
#include <Eigen/Dense>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>

extern "C" {
#include "ethercat.h"
}

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#include "rt_robot_config.hpp"
#include "hold_profile.hpp"
static robot_ipc::HandProfiles hand_profiles;

/* ===================== 全局变量 ===================== */
/* Startup-only commissioning controls. Position mode remains the production
 * default; impedance mode must be explicitly selected and paired with an
 * explicit stiffness. Both values are immutable after EtherCAT startup. */
static uint16_t g_dexhand_stiffness_raw =
    DEXHAND_POSITION_STIFFNESS_RAW;
static uint16_t g_dexhand_shm_control_mode = DEXHAND_MODE_POSITION;
/* Opt-in comparison with the vendor GUI's 0x33/default-stiffness direct target
 * path. The production target/feedback-lead policy is unchanged. */
static bool g_dexhand_vendor_direct = false;
static bool g_dexhand_position_poses = false;
/* Test-only tolerance for short all-zero finger feedback bursts. Raw zeros
 * never become measured positions or new hand targets. */
static bool g_dexhand_zero_frame_tolerant = false;
static char IOmap[65536];
static pthread_t thread_check;
static pthread_t thread_ecat;
static pthread_t thread_cmd;

static int expectedWKC = 0;
static std::atomic<int> wkc{0};
static std::atomic<bool> inOP{false};
static uint8 currentgroup = 0;

static std::atomic<int> keep_running{1};
static volatile sig_atomic_t signal_stop_requested = 0;
static std::atomic<int> stop_requested{0};
/* The dedicated 1 kHz build hands PDO ownership from the startup thread to
 * the realtime thread only after the latter has completed mlock/scheduler/
 * affinity setup.  These flags make that handoff explicit and prevent a
 * multi-millisecond PDO gap immediately after entering OP. */
static std::atomic<int> g_ecat_thread_ready{0};
static std::atomic<int> g_ecat_thread_go{0};
static std::atomic<int> g_ecat_thread_active{0};
static std::atomic<int> g_tihu_official_phase_report{-1};
static volatile int g_axis_enabled[NUM_JOINTS] = {0};
static std::atomic<int> g_all_enabled{0};
#ifdef ARM_CSP_L1_SWITCH_PROBE
/* Candidate only. The command thread owns CoE SDO; the 1 kHz thread uses
 * atomics to hold 0x607A at measured position until readback confirms Kp. */
static constexpr int L1_CSP_PROBE_KP = ARM_POSITION_HOLD_KP;
static std::atomic<int> g_l1_csp_kp_wanted{0};
static std::atomic<int> g_l1_csp_kp_applied{0};
static std::atomic<int> g_l1_csp_kp_may_have_changed{0};
static int g_l1_csp_quiesce_cycles = 0; // RT thread only
#endif
#ifdef ARM_CSP_ALL_SWITCH_PROBE
static constexpr int ARM_CSP_PROBE_KP = ARM_POSITION_HOLD_KP;
static std::atomic<int> g_arm_csp_kp_wanted[NUM_JOINTS]{};
static std::atomic<int> g_arm_csp_kp_applied[NUM_JOINTS]{};
static std::atomic<int> g_arm_csp_kp_may_have_changed[NUM_JOINTS]{};
static int g_arm_csp_quiesce_cycles = 0; // RT thread only
static bool g_arm_csp_all_matched_rt = false, g_arm_csp_all_zero_rt = true;
static std::atomic<uint64_t> g_arm_csp_profile{robot_ipc::arm_profile(200, 400)};
/* Deadzone/friction FF fade for drive position mode: 0↔1 over 200 cycles. */
static constexpr double ARM_CSP_DZ_FADE_PER_CYCLE = 1.0 / 200.0;
/* In drive position mode the ±bc direction comes from the RT profile's
 * reference velocity, which is continuous, instead of measured 0x606C.
 * tanh(v_ref / ARM_CSP_REF_DZ_VSMOOTH) reaches 0.96 at 2 deg/s. */
static constexpr double ARM_CSP_REF_DZ_VSMOOTH_DEG_S = 1.0;
/* Console `csp ff`: fraction of DEADZONE_BC_OVERRIDE_MA_J used as the
 * reference-direction FF. Until set, a joint keeps the EE-return default
 * (drag scale x EE_RETURN_DZ_SCALE_J). The RT thread slews the value. */
static constexpr double ARM_CSP_REF_FF_SLEW_PER_CYCLE = 1.0 / 1000.0;
static std::atomic<int> g_arm_csp_ref_ff_permille[NUM_JOINTS]{};
static std::atomic<bool> g_arm_csp_ref_ff_custom[NUM_JOINTS]{};
/* Profile reference velocity (deg/s); zeroed every cycle by ipc_prepare and
 * set only while released drive CSP targets are being sent. RT thread only. */
static double g_arm_csp_ref_vel_deg_s[NUM_JOINTS] = {};
/* Candidate-only, fixed-size flight recorder. No printf or allocation in PDO
 * cycles; the snapshot is printed after the RT and SDO threads have joined. */
static constexpr unsigned ARM_CSP_TRACE_CYCLES = 32;
enum ArmCspSdoPhase { ARM_CSP_SDO_IDLE, ARM_CSP_SDO_READ, ARM_CSP_SDO_WRITE, ARM_CSP_SDO_VERIFY };
static std::atomic<unsigned> g_arm_csp_sdo_seq{0};
static std::atomic<int> g_arm_csp_sdo_phase{ARM_CSP_SDO_IDLE};
static std::atomic<int> g_arm_csp_sdo_slave{0};
static std::atomic<int> g_arm_csp_sdo_target{0};
static std::atomic<uint64_t> g_arm_csp_sdo_start_ns{0};
static std::atomic<uint64_t> g_arm_csp_sdo_phase_ns{0};
static std::atomic<uint64_t> g_arm_csp_sdo_end_ns{0};
struct ArmCspPdoTrace {
    uint64_t cycle, begin_ns, sent_ns, received_ns;
    uint64_t sdo_start_ns, sdo_phase_ns, sdo_end_ns;
    uint64_t rx_frames, rx_other_index, rx_unclaimed_index, rx_socket_error, index_exhausted;
    unsigned sdo_seq;
    int send_result, received_wkc, sdo_phase, sdo_slave, sdo_target;
};
static ArmCspPdoTrace g_arm_csp_trace[ARM_CSP_TRACE_CYCLES]{};
static unsigned g_arm_csp_trace_next = 0, g_arm_csp_trace_count = 0;
static_assert(WKC_BAD_LIMIT > 1 && WKC_BAD_LIMIT <= ARM_CSP_TRACE_CYCLES);
static unsigned g_arm_csp_wkc_run = 0, g_arm_csp_wkc_peak = 0;
static uint64_t g_arm_csp_wkc_gaps = 0;
static ec_processdata_diagt g_arm_csp_fault_process{};
#ifdef ARM_CSP_MBX_SLICED_PROBE
#include "sliced_coe_sdo.hpp"
/* Option B1: the gain switch runs in the PDO thread, one datagram per cycle,
 * instead of blocking CoE calls on the command thread. Nothing here prints;
 * the 1 ms thread stays printf-free and the console drains this ring. */
static constexpr int ARM_CSP_SLICED_DATAGRAM_TIMEOUT_US = EC_TIMEOUTRET;
/* Require a short run of healthy cycles before starting the next axis, so a
 * bus that is already struggling is not handed more mailbox work. */
static constexpr unsigned ARM_CSP_SLICED_CLEAN_CYCLES = 10;
static constexpr unsigned ARM_CSP_SLICED_LOG = 64;
struct ArmCspSlicedRecord {
    uint64_t start_ns, end_ns;
    unsigned datagrams, cycles;
    uint32_t abort_code;
    int obj, joint, slave, applied, wanted, stage, ok; /* obj 0 Kp, 1 Kd */
    int verify_readback;
    bool has_verify_readback;
    const char *reason; /* string literal only; shared across threads by value */
};
static ArmCspSlicedRecord g_arm_csp_sliced_log[ARM_CSP_SLICED_LOG]{};
static std::atomic<unsigned> g_arm_csp_sliced_log_write{0};
static unsigned g_arm_csp_sliced_log_read = 0; /* command thread only */
static std::atomic<uint64_t> g_arm_csp_sliced_max_step_ns{0};
static std::atomic<uint64_t> g_arm_csp_sliced_datagrams{0};
/* Read-only per-cycle motion trace of ONE arm joint (console `csp trace`).
 * The RT thread records every cycle into a fixed ring and detects a move
 * from the profile reference velocity. When the move has settled it freezes
 * the ring; the command thread writes the CSV and unfreezes it. No control
 * value is read back from here. */
struct ArmCspMotionSample {
    uint64_t t_ns;
    int32_t target_607a, actual_6064, velocity_606c, velocity_60ff;
    int16_t torque_6077, torque_6071;
    float ref_vel_deg_s;
    int32_t requested_counts;   /* TiHu: requested target before profile/lead clamp */
    uint8_t flags;              /* bit0: TiHu CSP setpoint clamped to the lead window */
};
static constexpr unsigned ARM_CSP_MT_N = 16384;       /* ~16 s at 1 kHz */
static constexpr unsigned ARM_CSP_MT_PRE = 200;       /* cycles before motion */
static constexpr unsigned ARM_CSP_MT_QUIET = 300;     /* settled cycles to end */
static constexpr double ARM_CSP_MT_START_DEG_S = 0.05;
static constexpr double ARM_CSP_MT_QUIET_DEG_S = 0.01;
static ArmCspMotionSample g_arm_csp_mt[ARM_CSP_MT_N]{};
static std::atomic<int> g_arm_csp_mt_joint{-1};      /* 0..13 arm, 14..17 TiHu */
/* TiHu candidate knobs (console `csp tlead` / `csp treset`). Defaults keep the
 * proven behaviour: 0.5 deg lead window, profile velocity reset on clamp. */
static constexpr int TIHU_LEAD_MIN_MDEG = 200, TIHU_LEAD_MAX_MDEG = 10000;
static std::atomic<int> g_tihu_lead_mdeg{500};
static std::atomic<int> g_tihu_clamp_reset{1};
static std::atomic<int> g_arm_csp_mt_frozen{0};       /* 1: RT stopped, dump pending */
static std::atomic<unsigned> g_arm_csp_mt_start{0}, g_arm_csp_mt_end{0};

/* Console `csp vff`: fraction of the profile reference velocity written to
 * 0x60FF as velocity feed-forward while released CSP targets are sent.
 * Units differ between the two velocity objects on these in-house arm drives:
 *   0x606C feedback: 1000 raw per deg/s (2026-09-17 trace, ratio 998..1002)
 *   0x60FF command:   100 raw per deg/s (drive owner, 2026-09-17)
 * The old EE path wrote deg_to_counts (65536/deg), ~655x too large. The
 * 2026-09-17 13:54 vff sweep used 1000/deg, i.e. 10x too large. Default off. */
static constexpr double ARM_60FF_PER_DEG_S = 100.0;
static constexpr int32_t ARM_CSP_VFF_MAX_RAW = 300;    /* 3 deg/s */
static constexpr double ARM_CSP_VFF_SLEW_PER_CYCLE = 1.0 / 1000.0;
static std::atomic<int> g_arm_csp_vff_permille[NUM_JOINTS]{};
static double g_arm_csp_vff_k[NUM_JOINTS] = {}; /* RT thread only, slewed */
/* Drive Kd (0x60FB:02) for drive position mode, set from the console with
 * `csp kd`. Leaving the mode restores the drag value from rt_robot_config.
 * The cap is a hard console limit, far above the drag values (0..3). */
static constexpr int ARM_CSP_KD_MAX = 2000; /* 2026-09-17 fit: ~0.06 torque units per deg/s per count; L1 quiet up to 900 */
static std::atomic<int> g_arm_csp_kd_request[NUM_JOINTS]{};
static std::atomic<bool> g_arm_csp_kd_custom[NUM_JOINTS]{};
/* Set only by the console `csp kd` command, so it can override both the tuned
 * startup defaults and the GUI-mapped compliant gains. */
static std::atomic<bool> g_arm_csp_kd_console[NUM_JOINTS]{};
#ifdef ARM_CSP_MBX_SLICED_PROBE
/* GUI soft gains drive the candidate's compliant mode 1: the wire keeps the
 * protocol's Nm/rad and Nm*s/rad ranges, and the RT scales them onto the
 * drive's raw CSP gains so mode 1 is adjustable and mode 2 stays fixed at the
 * tuned, smallest-tracking-error set. */
static int arm_csp_scale_gui_gain(double value, double gui_max, int raw_max)
{
    if (!(value > 0.0) || !(gui_max > 0.0)) return 0;
    const int raw = int(std::lround(value / gui_max * raw_max));
    return std::max(1, std::min(raw_max, raw));
}
#endif
static std::atomic<int> g_arm_csp_kd_wanted[NUM_JOINTS]{};
static std::atomic<int> g_arm_csp_kd_applied[NUM_JOINTS]{};
static std::atomic<int> g_arm_csp_kd_may_have_changed[NUM_JOINTS]{};
/* RT thread only. The startup configuration wrote drag_kd_for_joint(); the
 * sliced pre-read verifies that before any change. */
static void arm_csp_kd_init_once(void)
{
    static bool done = false;
    if (done) return;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        g_arm_csp_kd_applied[j].store(drag_kd_for_joint(j), std::memory_order_release);
        g_arm_csp_kd_wanted[j].store(drag_kd_for_joint(j), std::memory_order_release);
    }
    done = true;
}
#endif
#endif

static inline int stop_is_requested(void)
{
    return signal_stop_requested != 0 || stop_requested.load(std::memory_order_relaxed) != 0;
}

static volatile double g_cmd_pos_deg[NUM_JOINTS] = {0};
static volatile int32_t g_cmd_counts[NUM_JOINTS] = {0};
static volatile int32_t g_target_counts[NUM_JOINTS] = {0};
static int32_t g_start_counts[NUM_JOINTS] = {0};

static volatile int32_t g_hold_raw[NUM_JOINTS] = {0};
static volatile int g_hold_raw_valid[NUM_JOINTS] = {0};

static volatile int g_any_fault = 0;

/* TiHu commands are relative to the position measured at startup.  The
 * command thread writes requested offsets; the EtherCAT thread alone updates
 * the ramped position and PDOs. */
static std::atomic<int>   g_tihu_axis_enabled[NUM_TIHU_JOINTS];
static std::atomic<int>   g_tihu_all_enabled{0};
static std::atomic<float> g_tihu_zero_rad[NUM_TIHU_JOINTS];
static std::atomic<float> g_tihu_request_offset_deg[NUM_TIHU_JOINTS];
static std::atomic<float> g_tihu_cmd_rad[NUM_TIHU_JOINTS];
static std::atomic<int>   g_tihu_target_enable{0}; /* explicit operator arm */
static std::atomic<int>   g_tihu_quick_stop{0};
static std::atomic<unsigned int> g_tihu_command_seq{0};
static std::atomic<unsigned int> g_tihu_feedback_seq{0};
static std::atomic<float> g_tihu_feedback_pos_rad[NUM_TIHU_JOINTS];
static std::atomic<float> g_tihu_feedback_current_a[NUM_TIHU_JOINTS];
static std::atomic<int> g_tihu_feedback_valid[NUM_TIHU_JOINTS];
/* CiA402 software position limits read once in PRE-OP (0x607D:01/02, same
 * 0x6064 count frame).  T1 parks 0.074 deg below its maximum, so a GUI target
 * a few degrees away used to sit outside the limit until the drive raised
 * statusword bit 11 and the RT stopped the robot.  Targets are clamped into
 * the window instead; only a pair that reads back ordered and containing the
 * startup position is trusted. */
static int32_t g_tihu_soft_min_counts[NUM_TIHU_JOINTS] = {0};
static int32_t g_tihu_soft_max_counts[NUM_TIHU_JOINTS] = {0};
static int g_tihu_soft_limit_valid[NUM_TIHU_JOINTS] = {0};
static std::atomic<int> g_tihu_soft_limit_reported[NUM_TIHU_JOINTS];
#define TIHU_SOFT_LIMIT_MARGIN_DEG 0.05
static std::atomic<int32_t> g_tihu_feedback_position_counts[NUM_TIHU_JOINTS];
static std::atomic<int32_t> g_tihu_feedback_velocity_counts[NUM_TIHU_JOINTS];
static std::atomic<float> g_tihu_feedback_posdiff_vel_deg_s[NUM_TIHU_JOINTS];
static int16_t g_tihu_csp_pid_readback[NUM_TIHU_JOINTS][4] = {{0}};
static int g_tihu_csp_pid_readback_valid[NUM_TIHU_JOINTS] = {0};
#ifdef ARM_CSP_MBX_SLICED_PROBE
/* Candidate `--tihu-csp-pid [Tn=]P/D/VP/VI` (repeatable): written to
 * 0x60FB:01/02 and 0x60F9:01/02 of the selected TiHu drives (all four without
 * a prefix) in PRE-OP, verified, and the startup readback written back in the
 * exit PRE-OP cleanup. Off by default. */
static constexpr int16_t TIHU_PID_MAX[4] = {5000, 2000, 2000, 2000};
static bool g_tihu_pid_override = false;
static bool g_tihu_pid_override_axis[NUM_TIHU_JOINTS] = {false};
static int16_t g_tihu_pid_override_value[NUM_TIHU_JOINTS][4] = {{0}};
static int g_tihu_pid_written[NUM_TIHU_JOINTS] = {0};

/* Tuned candidate defaults from the 2026-09-17 hardware sweeps
 * (arm_test_results/arm_kd_*, arm_treset_*, arm_tlead_*, arm_none_*).
 * Console `csp kd/vff/ff/tlead/treset` still override them at runtime and
 * `--no-csp-defaults` starts from the untuned values instead.
 *   Arm drive position mode: drive Kd (0x60FB:02) per joint, 0x60FF = 1.0 x
 *   reference velocity, reference-direction friction FF as a fraction of bc
 *   (L6/R2 led the command at 0.5, so 0.2 there; 0.2 itself is untested).
 *   R4 1500 rests on one full sweep to 900 plus a single 1500 leg.
 *   TiHu: 10 deg active stream, otherwise at most 0.5 deg, no profile reset on clamp, T3 velocity loop
 *   raised to T4's 600/400 (same C1 V9.0 drive; written in PRE-OP and
 *   restored at exit, never stored as a drive default by this program). */
static constexpr int ARM_CSP_TUNED_KD[NUM_JOINTS] = {
    2000, 2000, 2000, 1500, 1000, 1000, 1000,
    1500, 2000, 2000, 1500, 1000, 1000, 1000};
static constexpr int ARM_CSP_TUNED_FF_PERMILLE[NUM_JOINTS] = {
    500, 500, 500, 500, 500, 200, 500,
    500, 200, 500, 500, 500, 500, 500};
static constexpr int ARM_CSP_TUNED_VFF_PERMILLE = 1000;
static constexpr int TIHU_TUNED_LEAD_MDEG = 10000;
// Independent body16 trial. Never expand capture/manual/stop windows.
static constexpr int body_lead_mdeg(bool active, int configured) {
    return std::min(configured, active ? 10000 : 500);
}
static_assert(body_lead_mdeg(false,10000)==500 && body_lead_mdeg(true,10000)==10000);
static_assert(body_lead_mdeg(false,250)==250 && body_lead_mdeg(true,250)==250);
static constexpr int TIHU_TUNED_CLAMP_RESET = 0;
/* Per axis, all zero = leave that drive's stored PID untouched. T2 and T3 both
 * shipped with a 100/100 velocity loop and felt notchy; both were raised to
 * T4's 600/400 after the operator compared them by hand on 2026-09-18. */
static constexpr int16_t TIHU_TUNED_PID[NUM_TIHU_JOINTS][4] = {
    {0, 0, 0, 0},              /* T1 keeps 1000/500/500/100 */
    {1000, 500, 600, 400},     /* T2 was 1000/500/100/100 */
    {1000, 500, 600, 400},     /* T3 was 1000/500/100/100 */
    {0, 0, 0, 0}};             /* T4 keeps 1000/500/600/400 */
static bool g_csp_tuned_defaults = true;
#endif
/* Read-only PRE-OP diagnostics from the TiHu object dictionary.  The CSP
 * position build assumes 0x2016=0 (outer-encoder full closed loop,
 * 262144 count/rev).  0x606C is different: it is motor-side 16-bit encoder
 * count/s and therefore also needs the reduction ratio from 0x200E:02. */
static uint16_t g_tihu_position_control_mode[NUM_TIHU_JOINTS] = {0};
static int g_tihu_position_control_mode_valid[NUM_TIHU_JOINTS] = {0};
static int32_t g_tihu_reduction_ratio[NUM_TIHU_JOINTS] = {0};
static int g_tihu_reduction_ratio_valid[NUM_TIHU_JOINTS] = {0};

static double tihu_606c_to_output_deg_s(int j, int32_t velocity_raw)
{
    if (j < 0 || j >= NUM_TIHU_JOINTS ||
        !g_tihu_reduction_ratio_valid[j] ||
        g_tihu_reduction_ratio[j] <= 0) {
        return NAN;
    }
    return robot_ipc::tihu_output_deg_s(velocity_raw, g_tihu_reduction_ratio[j]);
}

/* Persistent software mechanical coordinates.  These never rewrite the
 * drive encoder and never change the absolute 0x607A hold target. */
#define TIHU_MECH_ZERO_FILE "tihu_mech_zero_counts.yaml"
static std::atomic<int32_t> g_tihu_mech_zero_count[NUM_TIHU_JOINTS];
static std::atomic<int> g_tihu_mech_zero_valid[NUM_TIHU_JOINTS];
static std::atomic<int> g_tihu_mech_sign[NUM_TIHU_JOINTS];
static std::atomic<int32_t> g_arm_feedback_position[NUM_JOINTS];


/* Cross-thread command mailboxes.  The command thread only publishes atomic
 * requests; the realtime thread alone advances ramps and writes PDO memory. */
static std::atomic<double> g_arm_position_request_deg[NUM_JOINTS];
static std::atomic<double> g_arm_position_cmd_deg[NUM_JOINTS];
static std::atomic<unsigned int> g_arm_position_command_seq{0};
static std::atomic<int> g_arm_position_ready{0}; /* 0=waiting, 1=ready, -1=failed */
static int g_arm_position_velocity_bad_cycles[NUM_JOINTS] = {0};

static std::atomic<unsigned int> g_dexhand_command_seq{0};
static std::atomic<int16_t>
    g_dexhand_target_cdeg[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
static std::atomic<uint16_t> g_dexhand_plan_ms[NUM_DEXHANDS][DEXHAND_FINGERS];
static std::atomic<uint16_t> g_dexhand_stop_force[NUM_DEXHANDS][DEXHAND_FINGERS];
static std::atomic<int> g_dexhand_finger_enable[NUM_DEXHANDS][DEXHAND_FINGERS];
static std::atomic<int16_t>
    g_dexhand_feedback_cdeg[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
static std::atomic<uint16_t> g_dexhand_feedback_state[NUM_DEXHANDS][DEXHAND_FINGERS];
static std::atomic<uint16_t> g_dexhand_feedback_mode[NUM_DEXHANDS][DEXHAND_FINGERS];
static std::atomic<uint16_t> g_dexhand_feedback_side[NUM_DEXHANDS];
static std::atomic<uint16_t> g_dexhand_feedback_frame[NUM_DEXHANDS];
static std::atomic<int> g_dexhand_feedback_valid[NUM_DEXHANDS];
/* The command thread requests start/stop; only the realtime thread captures
 * the centre positions and advances the two cycle endpoints. */
static std::atomic<int> g_dexhand_cycle_request{0};
static std::atomic<int> g_dexhand_cycle_active{0};
/* 0=idle, 1=position ack, 2=cycling, 3=reset gate, 4=standby ack. */
static std::atomic<int> g_dexhand_cycle_phase{0};
/* Explicit requests only. reset_request stays set until acknowledged/cancelled.
 * "ready" is a fresh/quiet feedback gate, NOT a manufacturer reset-done bit. */
static std::atomic<int> g_dexhand_reset_request{0};
static std::atomic<int> g_dexhand_reset_ready{0};
static std::atomic<int> g_dexhand_reset_active{0};
static std::atomic<int> g_dexhand_output_inhibit{0};
static std::atomic<int> g_dexhand_left_middle_warning{0};
/* `hand clearerr` 恢复通道：仅在未接管、双手空闲时，由操作员逐指手动触发，
 * 向该指发送厂家确认的 0x0099 一段时间，然后回待机并报告前后状态。
 * 编码为 hand*DEXHAND_FINGERS+finger，-1 表示无请求。 */
static std::atomic<unsigned> g_dexhand_clear_mask{0};   /* bit h*DEXHAND_FINGERS+f */
static std::atomic<unsigned long long> g_dexhand_clear_until_ns{0};
static std::atomic<int> g_dexhand_clear_done{0};
#define DEXHAND_CLEAR_ERROR_MS 500
/* 复位只让手指回到它内部存储的初始位姿；随后再用位置模式送回 0 度，使复位后的
 * 姿态是确定的。归零期间的手指故障只中止归零并回待机，不做整机停机：这段运动
 * 是 RT 自己发起的，顶在机械限位上的手指本来就会报力矩超限。 */
#define DEXHAND_HOME_PLAN_MS   1200
#define DEXHAND_HOME_TIMEOUT_S 4.0
#define DEXHAND_HOME_TOLERANCE_CDEG 200   /* 2.00 度 */
/* 手指抵在机械死区上会停在 1~5 度并不再移动，靠容差判到位会误报超时。与 SDK 的
 * 手部等待一致：连续 HOME_SETTLE 秒内各轴变化不超过 HOME_SETTLE_CDEG 即视为动作
 * 结束，最终位置由打印的角度为准。 */
#define DEXHAND_HOME_SETTLE_CDEG 30       /* 0.30 度 */
#define DEXHAND_HOME_SETTLE_SEC  0.6
#define DEXHAND_HOME_MIN_SEC     0.8
static bool g_dexhand_reset_home = true;
#if defined(ARM_CSP_RESET_WARN_PROBE) || defined(ARM_CSP_MBX_SLICED_PROBE)
/* Set only when this reset request began with an accepted reset-only warning
 * (the exact right-thumb bit, or any finger's 0x0002 under
 * --hand-reset-limit-recover). Cleared whenever a reset ends. */
static std::atomic<int> g_dexhand_reset_warning_latch{0};
#endif
#ifdef ARM_CSP_MBX_SLICED_PROBE
/* DexHand vendor instruction relayed by the user 2026-09-18: ignore the
 * over-limit status 0x0002 and trust the reported angles. The candidate
 * therefore treats an exact 0x0002 as a warning ONLY while all three axes of
 * that finger read inside their range (plus the existing recovery window);
 * a finger really outside the range still faults. --hand-limit-state-strict
 * restores the old behaviour where any 0x0002 is a fault. */
static bool g_dexhand_limit_state_strict = false;
/* --shm-arm-wait: widen the Waiting window so `shm arm` can be typed before
 * the bridge and GUI start. Default keeps the proven 500 ms. */
static uint64_t g_shm_arm_wait_ns = robot_ipc::ARM_WAIT_NS;
/* --auto-hand-reset / --auto-shm-arm: run the two console steps by themselves
 * so the operator starts RT, bridge and GUI in sequence without returning to
 * this terminal. Both are off by default: the reset moves the fingers, and
 * arming hands authority to the shared memory publisher. Every gate they go
 * through (hand idle/standby, torque bias, servo ready, first-packet jump
 * limit) is the one the typed commands use. */
static bool g_auto_hand_reset = false;
static bool g_auto_shm_arm = false;
static std::atomic<int> g_dexhand_limit_warning_seen[NUM_DEXHANDS][DEXHAND_FINGERS];
#endif
static std::atomic<int> g_dexhand_motion_result{0}; /* 0=not complete, 1=pass, -1=partial */
static std::atomic<int> g_dexhand_moving_axes{0}, g_dexhand_tracking_axes{0};
static std::atomic<int> g_dexhand_cycle_completed_halves{0};
static std::atomic<int16_t>
    g_dexhand_cycle_target_cdeg[NUM_DEXHANDS][DEXHAND_FINGERS]
                                    [DEXHAND_AXES_PER_FINGER];

static inline double tihu_counts_to_deg(int32_t counts)
{
    return (double)counts * 360.0 / TIHU_ENCODER_COUNTS_PER_REV;
}

/* Some TiHu firmware exposes the outer 18-bit position modulo one turn while
 * other revisions keep a continuous int32 position.  At 1 ms no legitimate
 * motion can exceed half a turn, so nearest-turn unwrapping supports both. */
static inline int32_t tihu_position_delta_counts(int32_t current, int32_t previous)
{
    int64_t delta = (int64_t)current - (int64_t)previous;
    const int64_t one_turn = (int64_t)llround(TIHU_ENCODER_COUNTS_PER_REV);
    const int64_t half_turn = one_turn / 2;
    if (delta > half_turn || delta < -half_turn) {
        delta %= one_turn;
        if (delta > half_turn) delta -= one_turn;
        if (delta < -half_turn) delta += one_turn;
    }
    if (delta > INT32_MAX) return INT32_MAX;
    if (delta < INT32_MIN) return INT32_MIN;
    return (int32_t)delta;
}

static double tihu_raw_to_mech_deg(int j, int32_t raw)
{
    if (j < 0 || j >= NUM_TIHU_JOINTS ||
        !g_tihu_mech_zero_valid[j].load(std::memory_order_relaxed)) {
        return NAN;
    }
    const int sign = g_tihu_mech_sign[j].load(std::memory_order_relaxed);
    const int32_t zero =
        g_tihu_mech_zero_count[j].load(std::memory_order_relaxed);
    return (double)sign * (double)((int64_t)raw - (int64_t)zero) *
           360.0 / TIHU_ENCODER_COUNTS_PER_REV;
}

static double tihu_velocity_in_mech_frame(int joint, const tihu_inputs_t& input)
{
    if (!g_tihu_position_control_mode_valid[joint] || !g_tihu_reduction_ratio_valid[joint] ||
        !g_tihu_mech_zero_valid[joint].load(std::memory_order_relaxed)) return NAN;
    return robot_ipc::tihu_feedback_rad_s(input.velocity, g_tihu_reduction_ratio[joint],
        g_tihu_position_control_mode[joint], g_tihu_mech_sign[joint].load(std::memory_order_relaxed));
}

static int tihu_mech_deg_to_raw(int j, double mech_deg, int32_t *raw)
{
    if (!raw || j < 0 || j >= NUM_TIHU_JOINTS || !std::isfinite(mech_deg) ||
        !g_tihu_mech_zero_valid[j].load(std::memory_order_acquire)) {
        return 0;
    }
    const int sign = g_tihu_mech_sign[j].load(std::memory_order_relaxed);
    const int32_t zero =
        g_tihu_mech_zero_count[j].load(std::memory_order_relaxed);
    const double candidate = (double)zero + (double)sign * mech_deg *
        TIHU_ENCODER_COUNTS_PER_REV / 360.0;
    if (candidate < (double)INT32_MIN || candidate > (double)INT32_MAX) return 0;
    *raw = (int32_t)llround(candidate);
    return 1;
}

static void publish_tihu_command(const float offsets[NUM_TIHU_JOINTS], int enable)
{
    g_tihu_command_seq.fetch_add(1, std::memory_order_acq_rel); /* odd: updating */
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        g_tihu_request_offset_deg[j].store(offsets[j], std::memory_order_relaxed);
    }
    g_tihu_target_enable.store(enable != 0, std::memory_order_relaxed);
    g_tihu_command_seq.fetch_add(1, std::memory_order_release); /* even: published */
}

static int read_tihu_command(float offsets[NUM_TIHU_JOINTS], int *enable)
{
    const unsigned int before = g_tihu_command_seq.load(std::memory_order_acquire);
    if (before & 1U) return 0;
    float candidate[NUM_TIHU_JOINTS];
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        candidate[j] = g_tihu_request_offset_deg[j].load(std::memory_order_relaxed);
    }
    const int candidate_enable = g_tihu_target_enable.load(std::memory_order_relaxed);
    const unsigned int after = g_tihu_command_seq.load(std::memory_order_acquire);
    if (before != after || (after & 1U)) return 0;
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) offsets[j] = candidate[j];
    *enable = candidate_enable;
    return 1;
}

static void publish_tihu_feedback(void)
{
    g_tihu_feedback_seq.fetch_add(1, std::memory_order_acq_rel);
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        tihu_inputs_t *in = (tihu_inputs_t *)ec_slave[TIHU_SLAVES[j]].inputs;
        const float pos_rad = tihu_actual_pos_rad(in);
        const float current_a = tihu_actual_current_a(in);
        const int valid = in && std::isfinite(pos_rad) && std::isfinite(current_a);
        g_tihu_feedback_valid[j].store(valid, std::memory_order_relaxed);
        if (valid) {
            g_tihu_feedback_pos_rad[j].store(pos_rad, std::memory_order_relaxed);
            g_tihu_feedback_current_a[j].store(current_a, std::memory_order_relaxed);
            g_tihu_feedback_position_counts[j].store(
                in->position, std::memory_order_relaxed);
            g_tihu_feedback_velocity_counts[j].store(
                in->velocity, std::memory_order_relaxed);
        }
    }
    g_tihu_feedback_seq.fetch_add(1, std::memory_order_release);
}

static void publish_arm_feedback(void)
{
    for (int j = 0; j < NUM_JOINTS; ++j) {
        inputs_t *in = (inputs_t *)ec_slave[JOINT_SLAVES[j]].inputs;
        if (in) g_arm_feedback_position[j].store(in->position, std::memory_order_relaxed);
    }
}

typedef struct
{
    int16_t target_cdeg[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
    uint16_t plan_ms[NUM_DEXHANDS][DEXHAND_FINGERS];
    uint16_t stop_force[NUM_DEXHANDS][DEXHAND_FINGERS];
    int enabled[NUM_DEXHANDS][DEXHAND_FINGERS];
    uint16_t run_mode; /* RT-local override; zero selects legacy 0x22. */
    int reset_mode; /* RT override only; never accepted from the CLI mailbox */
    /* RT 自己在复位后发起的归零运动。reset_ready 此时仍为 0（它要等归零结束才
     * 授予），因此这段运动必须豁免“未过复位门槛不得下发位置指令”这一条；
     * 轨迹参数与协议限位仍照常校验。同样只由 RT 置位，不接受外部指令。 */
    int home_mode;
} dexhand_command_snapshot_t;

typedef struct
{
    int initialized;
    int phase;
    int high_phase;
    int mode_confirm_cycles;
    double arm_deadline_sec;
    double next_switch_sec;
    double half_started_sec;
    double current_sec, stop_deadline_sec;
    int stop_mode_acks;
    double reset_started_sec, quiet_since_sec;
    double home_started_sec;      /* 复位后把手指送回 0 度的阶段 */
    double home_moved_sec;        /* 最近一次观察到手指还在动的时刻 */
    int home_enabled_mask;        /* 参与归零的手指（带故障的跳过） */
    int16_t home_anchor[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
    int reset_quiet;
    unsigned reset_seen;
    int completed_halves;
    int have_frame[NUM_DEXHANDS], fresh[NUM_DEXHANDS];
    uint16_t last_frame[NUM_DEXHANDS], ack_frame[NUM_DEXHANDS];
    double last_change_sec[NUM_DEXHANDS];
    int16_t initial_cdeg[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
    int16_t quiet_anchor[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
    int16_t observed_min[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
    int16_t observed_max[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
    int hit_low[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
    int hit_high[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
    int16_t hold_cdeg[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
    int16_t low_cdeg[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
    int16_t high_cdeg[NUM_DEXHANDS][DEXHAND_FINGERS][DEXHAND_AXES_PER_FINGER];
} dexhand_cycle_runtime_t;

/* Manufacturer clarification relayed by the user: ONLY left middle's exact
 * 0x0002 is a warning. Preserve raw feedback and all combinations/other fingers. */
static int dexhand_vendor_position_warning(int h, int f, uint16_t state)
{
    return h == 0 && f == 2 && DEXHAND_SLAVES[h] == 9 && state == 0x0002U;
}
#ifdef ARM_CSP_MBX_SLICED_PROBE
/* True when 0x0002 is contradicted by the angles the same PDO reports. */
static int dexhand_position_limit_warning(int h, int f, uint16_t state)
{
    if (g_dexhand_limit_state_strict || state != 0x0002U) return 0;
    for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
        const int cdeg = g_dexhand_feedback_cdeg[h][f][a].load(std::memory_order_relaxed);
        if (cdeg < DEXHAND_AXIS_MIN_CDEG[a] - DEXHAND_FEEDBACK_RECOVERY_RANGE_CDEG ||
            cdeg > DEXHAND_AXIS_MAX_CDEG[a] + DEXHAND_FEEDBACK_RECOVERY_RANGE_CDEG)
            return 0;
    }
    return 1;
}
#endif
static int dexhand_state_has_fault(int h, int f, uint16_t state)
{
#ifdef ARM_CSP_MBX_SLICED_PROBE
    if (dexhand_position_limit_warning(h, f, state)) return 0;
#endif
    return state != 0U && !dexhand_vendor_position_warning(h, f, state);
}
#if defined(ARM_CSP_RESET_WARN_PROBE) || defined(ARM_CSP_MBX_SLICED_PROBE)
#include "hand_reset_warning_policy.hpp"
#endif
static int dexhand_reset_only_warning(int h, int f, uint16_t state)
{
#ifdef ARM_CSP_RESET_WARN_PROBE
    if (DEXHAND_SLAVES[h] == 17 &&
        hand_reset_warning_policy::right_thumb_reset_only(h, f, state)) return 1;
#endif
    (void)h; (void)f; (void)state;
    return 0;
}
static int dexhand_reset_warning_accepted(int h, int f, uint16_t state)
{
#if defined(ARM_CSP_RESET_WARN_PROBE) || defined(ARM_CSP_MBX_SLICED_PROBE)
    return g_dexhand_reset_warning_latch.load(std::memory_order_acquire) &&
           dexhand_reset_only_warning(h, f, state);
#else
    (void)h; (void)f; (void)state;
    return 0;
#endif
}
static void dexhand_note_warning(int h, int f, uint16_t state)
{
#ifdef ARM_CSP_MBX_SLICED_PROBE
    if (dexhand_position_limit_warning(h, f, state) &&
        !g_dexhand_limit_warning_seen[h][f].exchange(1, std::memory_order_relaxed))
        printf("\nDexHand WARNING %s %s state=0x0002（超限位）：三轴反馈%+.2f/%+.2f/%+.2fdeg 仍在范围内，"
               "按厂家说明以实际位置为准，不停机；其他故障码与角度检查不变。\n",
               DEXHAND_LABELS[h], DEXHAND_FINGER_LABELS[f],
               g_dexhand_feedback_cdeg[h][f][0].load() / 100.0,
               g_dexhand_feedback_cdeg[h][f][1].load() / 100.0,
               g_dexhand_feedback_cdeg[h][f][2].load() / 100.0);
#endif
    if (dexhand_vendor_position_warning(h, f, state) &&
        !g_dexhand_left_middle_warning.exchange(1, std::memory_order_relaxed))
        printf("\nDexHand WARNING LeftHand/S9 Middle state=0x0002：厂家确认警告；不清除原始状态、不放宽角度或其他故障保护。\n");
}
static int dexhand_actual_axis(const dexhand_finger_input_t &f, int a)
{
    return a == 0 ? f.tip_pitch : a == 1 ? f.joint_pitch : f.joint_yaw;
}
static int dexhand_velocity_axis(const dexhand_finger_input_t &f, int a)
{
    return a == 0 ? f.tip_velocity : a == 1 ? f.joint_pitch_velocity : f.joint_yaw_velocity;
}

static void publish_dexhand_command(const dexhand_command_snapshot_t *command)
{
    if (!command) return;
    g_dexhand_command_seq.fetch_add(1, std::memory_order_acq_rel);
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
                g_dexhand_target_cdeg[h][f][a].store(
                    command->target_cdeg[h][f][a], std::memory_order_relaxed);
            }
            g_dexhand_plan_ms[h][f].store(command->plan_ms[h][f],
                                           std::memory_order_relaxed);
            g_dexhand_stop_force[h][f].store(command->stop_force[h][f],
                                              std::memory_order_relaxed);
            g_dexhand_finger_enable[h][f].store(command->enabled[h][f] != 0,
                                                 std::memory_order_relaxed);
        }
    }
    g_dexhand_command_seq.fetch_add(1, std::memory_order_release);
}

static int read_dexhand_command(dexhand_command_snapshot_t *command)
{
    if (!command) return 0;
    const unsigned int before =
        g_dexhand_command_seq.load(std::memory_order_acquire);
    if (before & 1U) return 0;
    dexhand_command_snapshot_t candidate = {};
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
                candidate.target_cdeg[h][f][a] =
                    g_dexhand_target_cdeg[h][f][a].load(std::memory_order_relaxed);
            }
            candidate.plan_ms[h][f] =
                g_dexhand_plan_ms[h][f].load(std::memory_order_relaxed);
            candidate.stop_force[h][f] =
                g_dexhand_stop_force[h][f].load(std::memory_order_relaxed);
            candidate.enabled[h][f] =
                g_dexhand_finger_enable[h][f].load(std::memory_order_relaxed);
        }
    }
    const unsigned int after =
        g_dexhand_command_seq.load(std::memory_order_acquire);
    if (before != after || (after & 1U)) return 0;
    *command = candidate;
    return 1;
}

static void publish_dexhand_feedback(void)
{
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const dexhand_inputs_t *in =
            (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
        if (!in) {
            g_dexhand_feedback_valid[h].store(0, std::memory_order_relaxed);
            continue;
        }
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            const dexhand_finger_input_t *finger = &in->finger[f];
            g_dexhand_feedback_state[h][f].store(finger->state,
                                                 std::memory_order_relaxed);
            g_dexhand_feedback_mode[h][f].store(finger->run_mode,
                                                std::memory_order_relaxed);
            g_dexhand_feedback_cdeg[h][f][0].store(finger->tip_pitch,
                                                   std::memory_order_relaxed);
            g_dexhand_feedback_cdeg[h][f][1].store(finger->joint_pitch,
                                                   std::memory_order_relaxed);
            g_dexhand_feedback_cdeg[h][f][2].store(finger->joint_yaw,
                                                   std::memory_order_relaxed);
        }
        /* 厂家 TxPDO「左右手反馈」：0=左手、1=右手。我们按槽位绑定 S9=左/S17=右，
         * 这里核对一次；绑定反了会让所有左右手指令互换。 */
        if (in->side_feedback != (uint16_t)h) {
            static int side_notice[NUM_DEXHANDS];
            if (!side_notice[h]++)
                printf("\n警告：%s/S%u 左右手反馈=%u，按槽位绑定应为 %d；"
                       "若两只手都不符，说明左右绑定反了。\n",
                       DEXHAND_LABELS[h], DEXHAND_SLAVES[h],
                       (unsigned)in->side_feedback, h);
        }
        g_dexhand_feedback_side[h].store(in->side_feedback,
                                         std::memory_order_relaxed);
        g_dexhand_feedback_frame[h].store(in->txpdo_frame_count,
                                          std::memory_order_relaxed);
        g_dexhand_feedback_valid[h].store(1, std::memory_order_release);
    }
}

static int dexhand_all_feedback_valid(void)
{
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        if (!g_dexhand_feedback_valid[h].load(std::memory_order_acquire)) return 0;
    }
    return 1;
}

static void write_all_dexhands_disabled(void)
{
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        void *out = ec_slave[DEXHAND_SLAVES[h]].outputs;
        if (out) memset(out, 0, sizeof(dexhand_outputs_t));
    }
}

/* Fail closed for hands without changing arm/TiHu control laws. The existing
 * coordinated robot stop handles true hand faults; warnings do not trigger it. */
static void inhibit_dexhand_motion(void)
{
    g_dexhand_output_inhibit.store(1, std::memory_order_release);
    g_dexhand_reset_ready.store(0, std::memory_order_release);
    g_dexhand_reset_request.store(0, std::memory_order_release);
    g_dexhand_cycle_request.store(0, std::memory_order_release);
    g_dexhand_reset_active.store(0, std::memory_order_release);
    g_dexhand_cycle_active.store(0, std::memory_order_release);
    g_dexhand_cycle_phase.store(0, std::memory_order_release);
#if defined(ARM_CSP_RESET_WARN_PROBE) || defined(ARM_CSP_MBX_SLICED_PROBE)
    g_dexhand_reset_warning_latch.store(0, std::memory_order_release);
#endif
    write_all_dexhands_disabled();
}
/* First hand stop of this run, repeated in the exit summary so the operator
 * does not have to scroll back through the shutdown diagnostics to learn which
 * finger stopped the robot and with which status word. */
static char g_dexhand_stop_cause[352] = {0};
static void dexhand_note_stop_cause(int h, int f, uint16_t state, uint16_t mode)
{
    if (g_dexhand_stop_cause[0]) return;
    char why[256];
    dexhand_state_text(state, why, sizeof(why));
    snprintf(g_dexhand_stop_cause, sizeof(g_dexhand_stop_cause),
             "%s %s state=0x%04X(%s) mode=0x%04X", DEXHAND_LABELS[h],
             DEXHAND_FINGER_LABELS[f], state, why, mode);
}

static int dexhand_fail_stop(const char *why)
{
    if (!g_dexhand_stop_cause[0])
        snprintf(g_dexhand_stop_cause, sizeof(g_dexhand_stop_cause), "%s", why);
    else {
        const size_t used = strlen(g_dexhand_stop_cause);
        snprintf(g_dexhand_stop_cause + used, sizeof(g_dexhand_stop_cause) - used,
                 "（%s）", why);
    }
    printf("\nDexHand safety stop: %s\n", why);
    inhibit_dexhand_motion();
    g_tihu_quick_stop.store(1, std::memory_order_relaxed);
    stop_requested.store(1, std::memory_order_relaxed);
    return 0;
}
static int apply_dexhand_outputs(const dexhand_command_snapshot_t *command,
                                 int fault_cycles[NUM_DEXHANDS][DEXHAND_FINGERS])
{
    /* Standby/reset payloads match the proven standalone vendor adaptation:
     * zeros apart from the 0x55 mode words. In particular, right tail is 0. */
    write_all_dexhands_disabled();
    if (!command || stop_requested.load(std::memory_order_relaxed) ||
        g_tihu_quick_stop.load(std::memory_order_relaxed) ||
        g_dexhand_output_inhibit.load(std::memory_order_acquire)) return 1;
    const int resetting = command->reset_mode != 0;
    if (resetting && (!g_dexhand_reset_active.load(std::memory_order_acquire) ||
                      !g_dexhand_reset_request.load(std::memory_order_acquire))) return 1;
    const auto& hold_profile=hand_profiles.get(command->run_mode);
    const uint16_t requested_run_mode = command->run_mode ?
        command->run_mode : DEXHAND_MODE_POSITION;
    if (!resetting && requested_run_mode != DEXHAND_MODE_POSITION &&
        requested_run_mode != DEXHAND_MODE_IMPEDANCE && requested_run_mode != robot_ipc::FORCE_HAND)
        return dexhand_fail_stop("invalid hand control mode");

    /* Validate BOTH hands before writing any enabled target into the IOmap. */
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
        if (!in || !ec_slave[DEXHAND_SLAVES[h]].outputs)
            return dexhand_fail_stop("missing hand PDO pointer");
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            const auto &feedback = in->finger[f];
            dexhand_note_warning(h, f, feedback.state);
            fault_cycles[h][f] = (resetting || command->enabled[h][f]) &&
                                dexhand_state_has_fault(h, f, feedback.state) &&
                                !(resetting && dexhand_reset_warning_accepted(h, f, feedback.state));
            if (fault_cycles[h][f]) {
                printf(" %s/S%u %s state=0x%04X mode=0x%04X\n",
                       DEXHAND_LABELS[h], DEXHAND_SLAVES[h],
                       DEXHAND_FINGER_LABELS[f], feedback.state, feedback.run_mode);
                dexhand_note_stop_cause(h, f, feedback.state, feedback.run_mode);
                return dexhand_fail_stop("finger fault (not the approved warning)");
            }
            if (!resetting && command->enabled[h][f]) {
                if (!command->home_mode &&
                    !g_dexhand_reset_ready.load(std::memory_order_acquire))
                    return dexhand_fail_stop("position command without reset feedback gate");
                if ((requested_run_mode == DEXHAND_MODE_POSITION &&
                     !command->plan_ms[h][f]) ||
                    (requested_run_mode == DEXHAND_MODE_IMPEDANCE &&
                     command->plan_ms[h][f]) ||
                    (requested_run_mode==robot_ipc::FORCE_HAND ?
                        (!hold_profile.valid || hold_profile.mode!=robot_ipc::FORCE_HAND ||
                         command->plan_ms[h][f]!=hold_profile.plan_ms ||
                         command->stop_force[h][f]!=hold_profile.cutoff[5*h+f]) :
                        command->stop_force[h][f]!=0))
                    return dexhand_fail_stop("invalid hand trajectory parameters");
                for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a)
                    if (command->target_cdeg[h][f][a] < DEXHAND_AXIS_MIN_CDEG[a] ||
                        command->target_cdeg[h][f][a] > DEXHAND_AXIS_MAX_CDEG[a])
                        return dexhand_fail_stop("position target outside protocol limits");
            }
        }
    }
    /* 清除错误：只写被选中那一根手指的模式字，不给任何位置/刚度，其余手指保持
     * 待机。该指此刻正带故障，因此这条路径刻意不经过使能与故障门槛。 */
    const unsigned clear_mask = g_dexhand_clear_mask.load(std::memory_order_acquire);
    if (clear_mask && !resetting) {
        const unsigned long long until = g_dexhand_clear_until_ns.load(std::memory_order_acquire);
        if (robot_ipc::monotonic_ns() < until) {
            for (int h = 0; h < NUM_DEXHANDS; ++h) {
                auto *out = (dexhand_outputs_t *)ec_slave[DEXHAND_SLAVES[h]].outputs;
                if (!out) continue;
                for (int f = 0; f < DEXHAND_FINGERS; ++f)
                    if (clear_mask & (1U << (h * DEXHAND_FINGERS + f)))
                        out->finger[f].run_mode = DEXHAND_MODE_CLEAR_ERROR;
            }
        } else {
            g_dexhand_clear_mask.store(0, std::memory_order_release);
            g_dexhand_clear_done.store(1, std::memory_order_release);
        }
    }
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        auto *out = (dexhand_outputs_t *)ec_slave[DEXHAND_SLAVES[h]].outputs;
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            auto &target = out->finger[f];
            if (resetting) { target.run_mode = DEXHAND_MODE_RESET; continue; }
            if (!command->enabled[h][f]) continue;
            target.run_mode = requested_run_mode;
            target.tip_pitch = command->target_cdeg[h][f][0];
            target.joint_pitch = command->target_cdeg[h][f][1];
            target.joint_yaw = command->target_cdeg[h][f][2];
            target.plan_time_ms = command->plan_ms[h][f];
            target.tip_stiffness = target.joint_pitch_stiffness =
                target.joint_yaw_stiffness =
                    (requested_run_mode==DEXHAND_MODE_IMPEDANCE && hold_profile.valid)
                    ? 0 : g_dexhand_stiffness_raw;
            target.stop_force = command->stop_force[h][f];
        }
    }
    return 1;
}

static int capture_dexhand_cycle_endpoints(dexhand_cycle_runtime_t *cycle)
{
    if (!cycle) return 0;
    int recovery_axes = 0;
    static_assert(DEXHAND_CYCLE_HALF_RANGE_CDEG * 2 ==
                  DEXHAND_CYCLE_TOTAL_RANGE_CDEG,
                  "DexHand cycle range must be symmetric");

    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const dexhand_inputs_t *in =
            (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
        if (!in) {
            printf("\n拒绝双手周期运动：%s/S%u反馈指针为空。\n",
                   DEXHAND_LABELS[h], DEXHAND_SLAVES[h]);
            return 0;
        }
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            if (dexhand_state_has_fault(h, f, in->finger[f].state)) {
                printf("\n拒绝双手周期运动：%s %s状态为0x%04X。\n",
                       DEXHAND_LABELS[h], DEXHAND_FINGER_LABELS[f],
                       (unsigned)in->finger[f].state);
                return 0;
            }
            const int actual[DEXHAND_AXES_PER_FINGER] = {
                in->finger[f].tip_pitch,
                in->finger[f].joint_pitch,
                in->finger[f].joint_yaw
            };
            for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
                if (actual[a] < DEXHAND_AXIS_MIN_CDEG[a] -
                                    DEXHAND_FEEDBACK_RECOVERY_RANGE_CDEG ||
                    actual[a] > DEXHAND_AXIS_MAX_CDEG[a] +
                                    DEXHAND_FEEDBACK_RECOVERY_RANGE_CDEG) {
                    printf("\n拒绝双手周期运动：%s %s axis%d反馈%.2fdeg超出"
                           "[%.2f, %.2f]deg且距离合法范围超过%.2fdeg。\n",
                           DEXHAND_LABELS[h], DEXHAND_FINGER_LABELS[f], a + 1,
                           actual[a] / 100.0,
                           DEXHAND_AXIS_MIN_CDEG[a] / 100.0,
                           DEXHAND_AXIS_MAX_CDEG[a] / 100.0,
                           DEXHAND_FEEDBACK_RECOVERY_RANGE_CDEG / 100.0);
                    return 0;
                }
                if (actual[a] < DEXHAND_AXIS_MIN_CDEG[a] ||
                    actual[a] > DEXHAND_AXIS_MAX_CDEG[a]) {
                    ++recovery_axes;
                }
                /* Intersect [actual-5deg, actual+5deg] with the strict command
                 * interval.  This bounds both the output and the displacement
                 * from an out-of-range measured startup position. */
                const int low = std::max(
                    DEXHAND_AXIS_MIN_CDEG[a],
                    actual[a] - DEXHAND_CYCLE_HALF_RANGE_CDEG);
                const int high = std::min(
                    DEXHAND_AXIS_MAX_CDEG[a],
                    actual[a] + DEXHAND_CYCLE_HALF_RANGE_CDEG);
                if (low >= high) {
                    printf("\n拒绝双手周期运动：%s %s axis%d 交集为空或零宽。\n",
                           DEXHAND_LABELS[h], DEXHAND_FINGER_LABELS[f], a + 1);
                    return 0;
                }
                cycle->initial_cdeg[h][f][a] = (int16_t)actual[a];
                cycle->observed_min[h][f][a] = (int16_t)actual[a];
                cycle->observed_max[h][f][a] = (int16_t)actual[a];
                cycle->hit_low[h][f][a] = cycle->hit_high[h][f][a] = 0;
                cycle->low_cdeg[h][f][a] = (int16_t)low;
                cycle->high_cdeg[h][f][a] = (int16_t)high;
                /* The mode handshake is an enabled position command too.
                 * Freeze its target once, within this same legal interval. */
                cycle->hold_cdeg[h][f][a] =
                    (int16_t)std::max(low, std::min(high, actual[a]));
            }
        }
    }
    if (recovery_axes > 0) {
        printf("\n双手周期运动启动：%d个反馈轴位于协议范围外但仍在"
               "%.2fdeg恢复窗口内；周期端点已与协议范围求交。\n",
               recovery_axes,
               DEXHAND_FEEDBACK_RECOVERY_RANGE_CDEG / 100.0);
    }
    return 1;
}

static int dexhand_all_position_modes_acknowledged(void)
{
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const dexhand_inputs_t *in =
            (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
        if (!in) return 0;
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            if (dexhand_state_has_fault(h, f, in->finger[f].state) ||
                in->finger[f].run_mode != DEXHAND_MODE_POSITION) {
                return 0;
            }
        }
    }
    return 1;
}

static void print_dexhand_cycle_arm_failure(void)
{
    printf("\n拒绝启动双手周期运动：连续%ums发送0x%04X后，"
           "双手10指未全部应答位置模式；本周期起下发待机命令。\n",
           (unsigned)DEXHAND_CYCLE_ARM_TIMEOUT_MS,
           (unsigned)DEXHAND_MODE_POSITION);
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const dexhand_inputs_t *in =
            (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
        if (!in) {
            printf("  %s/S%u feedback=NULL\n",
                   DEXHAND_LABELS[h], DEXHAND_SLAVES[h]);
            continue;
        }
        printf("  %s/S%u side_fb=%u frame=%u\n",
               DEXHAND_LABELS[h], DEXHAND_SLAVES[h],
               (unsigned)in->side_feedback,
               (unsigned)in->txpdo_frame_count);
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            printf("    %-6s state=0x%04X mode_fb=0x%04X "
                   "actual=%+.2f/%+.2f/%+.2fdeg\n",
                   DEXHAND_FINGER_LABELS[f],
                   (unsigned)in->finger[f].state,
                   (unsigned)in->finger[f].run_mode,
                   in->finger[f].tip_pitch / 100.0,
                   in->finger[f].joint_pitch / 100.0,
                   in->finger[f].joint_yaw / 100.0);
        }
    }
}

static void disable_dexhand_snapshot(dexhand_command_snapshot_t *command)
{
    command->reset_mode = 0;
    command->home_mode = 0;
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            command->enabled[h][f] = 0;
        }
    }
}

static void hold_dexhand_cycle_at_start(dexhand_command_snapshot_t *command,
                                       const dexhand_cycle_runtime_t *cycle)
{
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
                command->target_cdeg[h][f][a] = cycle->hold_cdeg[h][f][a];
            }
            command->plan_ms[h][f] = DEXHAND_CYCLE_HALF_PERIOD_MS;
            command->stop_force[h][f] = DEXHAND_CYCLE_STOP_FORCE;
            command->enabled[h][f] = 1;
        }
    }
}

/* CLI-only helper: publication remains single-writer; no socket/IOmap writes. */
/* Console/CLI thread only: sends 0x0099 to every finger in `mask` for
 * DEXHAND_CLEAR_ERROR_MS, then reports each finger's decoded state before and
 * after. Clearing the latched status never moves a finger, so a position or
 * torque limit that survives is mechanical, not a stale flag. */
static int dexhand_clear_errors(unsigned mask, const char *why)
{
    if (!mask || g_dexhand_clear_mask.load(std::memory_order_acquire)) return 0;
    uint16_t before[NUM_DEXHANDS][DEXHAND_FINGERS] = {};
    for (int h = 0; h < NUM_DEXHANDS; ++h)
        for (int f = 0; f < DEXHAND_FINGERS; ++f)
            before[h][f] = g_dexhand_feedback_state[h][f].load();
    printf("%s：向以下手指发送清除错误 0x%04X（%d ms）\n", why,
           DEXHAND_MODE_CLEAR_ERROR, DEXHAND_CLEAR_ERROR_MS);
    g_dexhand_clear_done.store(0, std::memory_order_release);
    g_dexhand_clear_until_ns.store(
        robot_ipc::monotonic_ns() + uint64_t(DEXHAND_CLEAR_ERROR_MS) * 1000000ULL,
        std::memory_order_release);
    g_dexhand_clear_mask.store(mask, std::memory_order_release);
    for (int waited = 0; waited < DEXHAND_CLEAR_ERROR_MS + 1500; waited += 50) {
        if (g_dexhand_clear_done.load(std::memory_order_acquire)) break;
        osal_usleep(50000);
    }
    int still = 0;
    for (int h = 0; h < NUM_DEXHANDS; ++h)
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            if (!(mask & (1U << (h * DEXHAND_FINGERS + f)))) continue;
            const uint16_t after = g_dexhand_feedback_state[h][f].load();
            char text_before[256], text_after[256];
            dexhand_state_text(before[h][f], text_before, sizeof(text_before));
            dexhand_state_text(after, text_after, sizeof(text_after));
            printf("  %s %s: 0x%04X(%s) -> 0x%04X(%s) 角度 %+.2f/%+.2f/%+.2fdeg\n",
                   DEXHAND_LABELS[h], DEXHAND_FINGER_LABELS[f],
                   before[h][f], text_before, after, text_after,
                   g_dexhand_feedback_cdeg[h][f][0].load() / 100.0,
                   g_dexhand_feedback_cdeg[h][f][1].load() / 100.0,
                   g_dexhand_feedback_cdeg[h][f][2].load() / 100.0);
            if (after) ++still;
        }
    if (still)
        printf("  仍有 %d 指带故障：清除错误不改变实际位置，多为机械或零位问题。\n", still);
    return still == 0;
}

static void request_dexhand_reset(void)
{
    if (g_dexhand_cycle_request.load(std::memory_order_acquire) ||
        g_dexhand_reset_request.load(std::memory_order_acquire) ||
        g_dexhand_reset_active.load(std::memory_order_acquire) ||
        g_dexhand_cycle_phase.load(std::memory_order_acquire) == 4) {
        printf("双手复位/周期请求正在执行；如需取消请用 hand cycle stop。\n"); return;
    }
    if (stop_requested.load() || !dexhand_all_feedback_valid()) {
        printf("拒绝复位：停机已请求或双手反馈无效。\n"); return;
    }
    /* A latched fault blocks the reset, so clear the offending fingers once and
     * re-check; only a fault that survives its own clear refuses the reset. */
    unsigned blocking = 0;
    for (int h = 0; h < NUM_DEXHANDS; ++h)
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            const uint16_t state = g_dexhand_feedback_state[h][f].load();
            if (g_dexhand_feedback_mode[h][f].load() == DEXHAND_MODE_DISABLE &&
                dexhand_state_has_fault(h, f, state) &&
                !dexhand_reset_only_warning(h, f, state))
                blocking |= 1U << (h * DEXHAND_FINGERS + f);
        }
    if (blocking) dexhand_clear_errors(blocking, "复位前自动清除错误");

    int reset_warning = 0;
    for (int h = 0; h < NUM_DEXHANDS; ++h)
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            const uint16_t state = g_dexhand_feedback_state[h][f].load();
            const uint16_t mode = g_dexhand_feedback_mode[h][f].load();
            if (mode != DEXHAND_MODE_DISABLE ||
                (dexhand_state_has_fault(h, f, state) &&
                 !dexhand_reset_only_warning(h, f, state))) {
                char text[256];
                dexhand_state_text(state, text, sizeof(text));
                printf("拒绝复位：%s %s state=0x%04X(%s) mode=0x%04X；"
                       "需无其他故障且两手待机（清除错误后仍存在）。\n",
                       DEXHAND_LABELS[h], DEXHAND_FINGER_LABELS[f], state, text, mode);
                return;
            }
            if (dexhand_reset_only_warning(h, f, state)) {
                printf("复位带警告：%s %s state=0x%04X（位置超限位）。\n",
                       DEXHAND_LABELS[h], DEXHAND_FINGER_LABELS[f], state);
                reset_warning = 1;
            }
        }
    if (reset_warning)
        printf("WARNING: 上述手指 state=0x0002（位置超限位）；仅尝试本次0x55复位，"
               "不视为故障已清除，复位后仍存在则不授予reset_ready。\n");
    dexhand_command_snapshot_t standby = {};
    publish_dexhand_command(&standby);
#if defined(ARM_CSP_RESET_WARN_PROBE) || defined(ARM_CSP_MBX_SLICED_PROBE)
    g_dexhand_reset_warning_latch.store(reset_warning, std::memory_order_release);
#endif
    g_dexhand_reset_request.store(1, std::memory_order_release);
    printf("已请求双手复位观察：0x55可能超过±5度，至少5秒及稳定1秒后待机，不自动进入位置运动。\n");
}
static const char *dexhand_phase_name(int phase)
{
    return phase == 4 ? "waiting-standby-ack" :
           phase == 3 ? "reset-feedback-check" : phase == 1 ? "waiting-mode-ack" :
           phase == 2 ? "cycling" : "idle";
}
static void print_dexhand_hand_status(void)
{
    const int phase = g_dexhand_cycle_phase.load(std::memory_order_acquire);
    printf("DexHand phase=%s reset_request=%d reset_ready=%d inhibit=%d；ready为软件反馈门槛。\n",
           dexhand_phase_name(phase), g_dexhand_reset_request.load(),
           g_dexhand_reset_ready.load(), g_dexhand_output_inhibit.load());
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        printf(" %s/S%u 左右手反馈=%u（应为 %d：0左 1右）", DEXHAND_LABELS[h],
               DEXHAND_SLAVES[h], (unsigned)g_dexhand_feedback_side[h].load(), h);
        /* 文档把「左右手反馈」标在偏移 170，而五指按 32 字节连续排列只到 159，
         * 两者差 10 字节。原样打印 160..175，用数据判定该字段到底在哪。 */
        {
            const auto *raw = (const uint8_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
            if (raw) {
                printf("  尾部字节160..175:");
                for (int b = 160; b < 176; ++b) printf(" %02X", raw[b]);
            }
            printf("\n");
        }
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            const uint16_t state = g_dexhand_feedback_state[h][f].load();
            char state_text[256];
            dexhand_state_text(state, state_text, sizeof(state_text));
            printf(" %s %-6s state=0x%04X(%s)%s mode=0x%04X actual=%+.2f/%+.2f/%+.2fdeg frame=%u valid=%d\n",
                   DEXHAND_LABELS[h], DEXHAND_FINGER_LABELS[f], state, state_text,
                   dexhand_vendor_position_warning(h, f, state) ? "(vendor-warning)" : "",
                   g_dexhand_feedback_mode[h][f].load(), g_dexhand_feedback_cdeg[h][f][0].load()/100.0,
                   g_dexhand_feedback_cdeg[h][f][1].load()/100.0, g_dexhand_feedback_cdeg[h][f][2].load()/100.0,
                   g_dexhand_feedback_frame[h].load(), g_dexhand_feedback_valid[h].load());
        }
    }
}

/* Called only by the 1 kHz EtherCAT thread.  It overrides the local command
 * snapshot, so both hands receive each endpoint in the same process frame. */
static void finish_dexhand_cycle(dexhand_command_snapshot_t *command,
                                  dexhand_cycle_runtime_t *cycle, int completed)
{
    if (completed) {
        int moving = 0, tracked = 0;
        for (int h = 0; h < NUM_DEXHANDS; ++h)
            for (int f = 0; f < DEXHAND_FINGERS; ++f)
                for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
                    const int span = cycle->observed_max[h][f][a] - cycle->observed_min[h][f][a];
                    const int needed = std::max(1, std::min(100,
                        (cycle->high_cdeg[h][f][a] - cycle->low_cdeg[h][f][a]) / 3));
                    const int moved = span >= needed;
                    moving += moved;
                    tracked += moved && cycle->hit_low[h][f][a] && cycle->hit_high[h][f][a];
                }
        g_dexhand_moving_axes.store(moving, std::memory_order_relaxed);
        g_dexhand_tracking_axes.store(tracked, std::memory_order_relaxed);
        g_dexhand_motion_result.store(tracked == 30 ? 1 : -1, std::memory_order_release);
        printf("\n双手两轮往返结束：有运动反馈=%d/30，端点跟踪=%d/30；已请求双手待机，双臂/TiHu继续原控制。\n",
               moving, tracked);
    }
    disable_dexhand_snapshot(command);
    cycle->initialized = 1; cycle->phase = 4; cycle->mode_confirm_cycles = 0;
    cycle->stop_mode_acks = 0; cycle->stop_deadline_sec = cycle->current_sec + 0.250;
    for (int h = 0; h < NUM_DEXHANDS; ++h) cycle->ack_frame[h] = cycle->last_frame[h];
    g_dexhand_cycle_request.store(0, std::memory_order_release);
    g_dexhand_reset_request.store(0, std::memory_order_release);
    g_dexhand_reset_active.store(0, std::memory_order_release);
    g_dexhand_cycle_active.store(0, std::memory_order_release);
    g_dexhand_cycle_phase.store(4, std::memory_order_release);
#if defined(ARM_CSP_RESET_WARN_PROBE) || defined(ARM_CSP_MBX_SLICED_PROBE)
    g_dexhand_reset_warning_latch.store(0, std::memory_order_release);
#endif
}
static int dexhand_fresh_feedback(double now, dexhand_cycle_runtime_t *cycle,
                                  int required)
{
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
        if (!in) return !required;
        cycle->fresh[h] = !cycle->have_frame[h] || cycle->last_frame[h] != in->txpdo_frame_count;
        if (cycle->fresh[h]) cycle->last_change_sec[h] = now;
        cycle->last_frame[h] = in->txpdo_frame_count;
        cycle->have_frame[h] = 1;
        if (required && now - cycle->last_change_sec[h] > DEXHAND_FEEDBACK_TIMEOUT_SEC)
            return 0;
    }
    return 1;
}
static int begin_dexhand_position_cycle(double now, dexhand_cycle_runtime_t *cycle)
{
    if (!capture_dexhand_cycle_endpoints(cycle)) return 0;
    cycle->initialized = 1; cycle->phase = 1; cycle->high_phase = 1;
    cycle->mode_confirm_cycles = cycle->completed_halves = 0;
    cycle->arm_deadline_sec = now + DEXHAND_CYCLE_ARM_TIMEOUT_MS / 1000.0;
    for (int h = 0; h < NUM_DEXHANDS; ++h) cycle->ack_frame[h] = cycle->last_frame[h];
    g_dexhand_cycle_phase.store(1, std::memory_order_release);
    g_dexhand_cycle_active.store(0, std::memory_order_release);
    g_dexhand_cycle_completed_halves.store(0, std::memory_order_relaxed);
    g_dexhand_motion_result.store(0, std::memory_order_release);
    g_dexhand_moving_axes.store(0, std::memory_order_relaxed);
    g_dexhand_tracking_axes.store(0, std::memory_order_relaxed);
    printf("\n双手位置预备：冻结当前30轴±5度与协议范围交集；等待10指0x22及20组新反馈。\n");
    return 1;
}
static void update_dexhand_cycle_command(double now,
                                         dexhand_command_snapshot_t *command,
                                         dexhand_cycle_runtime_t *cycle, bool stream_checked)
{
    if (!command || !cycle) return;
    cycle->current_sec = now;
    command->reset_mode = 0; /* never retain a transient RT override */
    const int want_cycle = g_dexhand_cycle_request.load(std::memory_order_acquire);
    const int want_reset = g_dexhand_reset_request.load(std::memory_order_acquire);
    int manual_enabled = 0;
    for (int h = 0; h < NUM_DEXHANDS; ++h)
        for (int f = 0; f < DEXHAND_FINGERS; ++f) manual_enabled |= command->enabled[h][f];

    if (stop_requested.load(std::memory_order_relaxed) ||
        g_tihu_quick_stop.load(std::memory_order_relaxed)) {
        disable_dexhand_snapshot(command); return;
    }
    if (cycle->phase == 4) {
        disable_dexhand_snapshot(command);
        if (!dexhand_fresh_feedback(now, cycle, 1)) {
            (void)dexhand_fail_stop("standby confirmation lost fresh feedback"); return;
        }
        int ack = 1;
        for (int h = 0; h < NUM_DEXHANDS; ++h) {
            const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
            for (int f = 0; f < DEXHAND_FINGERS; ++f)
                if (in->finger[f].run_mode != DEXHAND_MODE_DISABLE) ack = 0;
        }
        if (!ack) cycle->stop_mode_acks = 0;
        else if (cycle->last_frame[0] != cycle->ack_frame[0] &&
                 cycle->last_frame[1] != cycle->ack_frame[1]) {
            ++cycle->stop_mode_acks;
            for (int h = 0; h < NUM_DEXHANDS; ++h) cycle->ack_frame[h] = cycle->last_frame[h];
        }
        if (cycle->stop_mode_acks >= 2) {
            cycle->initialized = cycle->phase = 0;
            g_dexhand_cycle_phase.store(0, std::memory_order_release);
            printf("\n双手待机模式0x0000已由新反馈确认；不改变双臂/TiHu运行模式。\n");
        } else if (now >= cycle->stop_deadline_sec) {
            (void)dexhand_fail_stop("standby mode not acknowledged within 250 ms");
        }
        return;
    }
    if (!want_cycle && !want_reset && cycle->initialized) {
        if (cycle->phase == 3) g_dexhand_reset_ready.store(0, std::memory_order_release);
        finish_dexhand_cycle(command, cycle, 0);
        return; /* cancellation defeats a retained mailbox snapshot */
    }
    // Active V18 impedance commands were checked with the actual PDO frame
    // and integer timestamps in HandDriver. Reset and diagnostics stay strict.
    const bool check_age = want_cycle || want_reset || (manual_enabled && !stream_checked);
    if (!std::isfinite(now) || !dexhand_fresh_feedback(now, cycle, check_age)) {
        disable_dexhand_snapshot(command);
        (void)dexhand_fail_stop("missing/stale hand feedback (>100 ms)");
        return;
    }
    if (g_dexhand_output_inhibit.load(std::memory_order_acquire) && !want_cycle && !want_reset) {
        disable_dexhand_snapshot(command); return;
    }
    if (!want_cycle && !want_reset) return;

    /* Validate status before emitting even the first 0x55. The candidate may
     * also try to recover the right-thumb bit present at reset request time;
     * it is never accepted as a valid post-reset/position status. */
#ifdef ARM_CSP_RESET_WARN_PROBE
    if (want_reset && g_dexhand_reset_warning_latch.load(std::memory_order_acquire)) {
        const auto *right_hand =
            (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[1]].inputs;
        if (right_hand->finger[0].state == 0)
            g_dexhand_reset_warning_latch.store(0, std::memory_order_release);
    }
#endif
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            dexhand_note_warning(h, f, in->finger[f].state);
            if (dexhand_state_has_fault(h, f, in->finger[f].state) &&
                !(!want_cycle && want_reset &&
                  dexhand_reset_warning_accepted(h, f, in->finger[f].state))) {
                printf(" %s %s state=0x%04X mode=0x%04X\n", DEXHAND_LABELS[h],
                       DEXHAND_FINGER_LABELS[f], in->finger[f].state, in->finger[f].run_mode);
                if (cycle->phase == 5) {
                    /* 归零时故意跳过的故障手指不参与、也不下发，它原有的故障
                     * 不应中止其余手指的归零。 */
                    if (!(cycle->home_enabled_mask & (1 << (h * DEXHAND_FINGERS + f)))) continue;
                    char text[256];
                    dexhand_state_text(in->finger[f].state, text, sizeof(text));
                    printf("归零中止：%s %s state=0x%04X(%s)；已请求双手待机，未停机，"
                           "reset_ready 保持 0（可 hand clearerr 后重试 hand reset）。\n",
                           DEXHAND_LABELS[h], DEXHAND_FINGER_LABELS[f],
                           in->finger[f].state, text);
                    g_dexhand_reset_ready.store(0, std::memory_order_release);
                    disable_dexhand_snapshot(command);
                    finish_dexhand_cycle(command, cycle, 0);
                    return;
                }
                dexhand_note_stop_cause(h, f, in->finger[f].state, in->finger[f].run_mode);
                disable_dexhand_snapshot(command);
                (void)dexhand_fail_stop("finger fault during reset/cycle"); return;
            }
        }
    }
    if (!cycle->initialized) {
        if (want_reset || !g_dexhand_reset_ready.load(std::memory_order_acquire)) {
            cycle->initialized = 1; cycle->phase = 3; cycle->reset_seen = 0;
            cycle->reset_quiet = 0; cycle->reset_started_sec = cycle->quiet_since_sec = now;
            for (int h = 0; h < NUM_DEXHANDS; ++h) {
                const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
                for (int f = 0; f < DEXHAND_FINGERS; ++f)
                    for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a)
                        cycle->quiet_anchor[h][f][a] = (int16_t)dexhand_actual_axis(in->finger[f], a);
            }
            g_dexhand_reset_ready.store(0, std::memory_order_release);
            g_dexhand_reset_request.store(1, std::memory_order_release);
            g_dexhand_reset_active.store(1, std::memory_order_release);
            g_dexhand_cycle_phase.store(3, std::memory_order_release);
            g_dexhand_output_inhibit.store(0, std::memory_order_release);
            printf("\n双手0x55复位已请求；复位可超出±5度，仅一次请求，无自动重试；60秒超时。\n");
        } else if (!begin_dexhand_position_cycle(now, cycle)) {
            finish_dexhand_cycle(command, cycle, 0); return;
        }
    }
    if (cycle->phase == 5) {
        /* 位置模式把参与的手指送到 0/0/0；到位、超时或故障都回待机。 */
        command->reset_mode = 0;
        command->home_mode = 1;
        command->run_mode = DEXHAND_MODE_POSITION;
        int reached = 1;
        for (int h = 0; h < NUM_DEXHANDS; ++h) {
            const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
            for (int f = 0; f < DEXHAND_FINGERS; ++f) {
                const int bit = 1 << (h * DEXHAND_FINGERS + f);
                command->enabled[h][f] = (cycle->home_enabled_mask & bit) ? 1 : 0;
                command->plan_ms[h][f] = DEXHAND_HOME_PLAN_MS;
                command->stop_force[h][f] = DEXHAND_CYCLE_STOP_FORCE;
                for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
                    /* 侧摆保持当前角：基关节由两个电机差动驱动，强行把侧摆推到 0
                     * 正是实机 RightHand Ring「电机2堵转(0x0400)」的来源；厂家通路
                     * 的开合也从不下发侧摆。归零只做指尖与基关节俯仰。 */
                    const int actual = in ? dexhand_actual_axis(in->finger[f], a) : 0;
                    if (a == 2) {
                        command->target_cdeg[h][f][a] = (int16_t)std::clamp(
                            actual, DEXHAND_AXIS_MIN_CDEG[a], DEXHAND_AXIS_MAX_CDEG[a]);
                        continue;
                    }
                    command->target_cdeg[h][f][a] = 0;
                    if (!in || !(cycle->home_enabled_mask & bit)) continue;
                    if (abs(actual) > DEXHAND_HOME_TOLERANCE_CDEG) reached = 0;
                }
            }
        }
        if (!cycle->home_enabled_mask) {
            printf("归零跳过：没有可参与的手指（全部带故障）；reset_ready 保持 0。\n");
            finish_dexhand_cycle(command, cycle, 0); return;
        }
        int moving = 0;
        for (int h = 0; h < NUM_DEXHANDS; ++h) {
            const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
            if (!in) continue;
            for (int f = 0; f < DEXHAND_FINGERS; ++f) {
                if (!(cycle->home_enabled_mask & (1 << (h * DEXHAND_FINGERS + f)))) continue;
                for (int a = 0; a < 2; ++a) {   /* 侧摆不参与停稳判定 */
                    const int actual = dexhand_actual_axis(in->finger[f], a);
                    if (abs(actual - cycle->home_anchor[h][f][a]) > DEXHAND_HOME_SETTLE_CDEG) {
                        cycle->home_anchor[h][f][a] = (int16_t)actual;
                        moving = 1;
                    }
                }
            }
        }
        if (moving) cycle->home_moved_sec = now;
        const int settled = now - cycle->home_moved_sec >= DEXHAND_HOME_SETTLE_SEC &&
                            now - cycle->home_started_sec >= DEXHAND_HOME_MIN_SEC;
        const int timed_out = now - cycle->home_started_sec >= DEXHAND_HOME_TIMEOUT_S;
        if (reached || settled || timed_out) {
            printf("归零%s：", reached ? "完成(到位)" : settled ? "完成(已停稳)" : "超时");
            for (int h = 0; h < NUM_DEXHANDS; ++h) {
                const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
                if (!in) continue;
                for (int f = 0; f < DEXHAND_FINGERS; ++f) {
                    if (!(cycle->home_enabled_mask & (1 << (h * DEXHAND_FINGERS + f)))) continue;
                    printf(" %s%s=%+.2f/%+.2f/%+.2f", h ? "R" : "L", DEXHAND_FINGER_LABELS[f],
                           in->finger[f].tip_pitch / 100.0, in->finger[f].joint_pitch / 100.0,
                           in->finger[f].joint_yaw / 100.0);
                }
            }
            printf("（容差%.2f度%s）\n", DEXHAND_HOME_TOLERANCE_CDEG / 100.0,
                   (!reached && settled) ? "，部分轴停在死区上，以上为最终角度" : "");
            g_dexhand_reset_ready.store(1, std::memory_order_release);
#ifdef ARM_CSP_RESET_WARN_PROBE
            g_dexhand_reset_warning_latch.store(0, std::memory_order_release);
#endif
            finish_dexhand_cycle(command, cycle, 0);
            printf("已请求双手待机；reset_ready=1，可 shm arm。\n");
            return;
        }
        return;
    }
    if (cycle->phase == 3) {
        disable_dexhand_snapshot(command); command->reset_mode = 1;
        int quiet = 1;
        for (int h = 0; h < NUM_DEXHANDS; ++h) {
            const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
            for (int f = 0; f < DEXHAND_FINGERS; ++f) {
                const auto &finger = in->finger[f];
                if (finger.run_mode != DEXHAND_MODE_DISABLE && finger.run_mode != DEXHAND_MODE_RESET) {
                    disable_dexhand_snapshot(command);
                    (void)dexhand_fail_stop("unexpected mode during hand reset"); return;
                }
                if (finger.run_mode == DEXHAND_MODE_RESET && cycle->fresh[h])
                    cycle->reset_seen |= 1U << (h * DEXHAND_FINGERS + f);
                for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a)
                    if (abs(dexhand_actual_axis(finger, a) - cycle->quiet_anchor[h][f][a]) > 10 ||
                        abs(dexhand_velocity_axis(finger, a)) > 50) quiet = 0;
            }
        }
        if (cycle->reset_seen != 0x3ffU) quiet = 0;
        if (!quiet || !cycle->reset_quiet) {
            cycle->quiet_since_sec = now;
            for (int h = 0; h < NUM_DEXHANDS; ++h) {
                const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
                for (int f = 0; f < DEXHAND_FINGERS; ++f)
                    for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a)
                        cycle->quiet_anchor[h][f][a] = (int16_t)dexhand_actual_axis(in->finger[f], a);
            }
        }
        cycle->reset_quiet = quiet;
        if (now - cycle->reset_started_sec >= DEXHAND_RESET_TIMEOUT_SEC) {
            printf("\n双手复位反馈检查超时；取消请求，不自动重试。\n");
            for (int h = 0; h < NUM_DEXHANDS; ++h)
                for (int f = 0; f < DEXHAND_FINGERS; ++f) {
                    const uint16_t state = g_dexhand_feedback_state[h][f].load();
                    if (!state) continue;
                    char text[256];
                    dexhand_state_text(state, text, sizeof(text));
                    printf("  超时时 %s %s state=0x%04X(%s)；可执行 hand clearerr %s %s 后重试。\n",
                           DEXHAND_LABELS[h], DEXHAND_FINGER_LABELS[f], state, text,
                           DEXHAND_SIDE_ARGS[h], DEXHAND_FINGER_ARGS[f]);
                }
            finish_dexhand_cycle(command, cycle, 0);
            g_dexhand_reset_ready.store(0, std::memory_order_release); return;
        }
        if (!quiet || now - cycle->quiet_since_sec < 1.0 ||
            now - cycle->reset_started_sec < DEXHAND_RESET_MIN_SEC) return;
#if defined(ARM_CSP_RESET_WARN_PROBE) || defined(ARM_CSP_MBX_SLICED_PROBE)
        int still_warned = 0;
        for (int h = 0; h < NUM_DEXHANDS; ++h) {
            const auto *hand_in =
                (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
            if (!hand_in) continue;
            for (int f = 0; f < DEXHAND_FINGERS; ++f)
                if (dexhand_reset_warning_accepted(h, f, hand_in->finger[f].state)) {
                    printf("\nWARNING: 0x55复位后 %s %s 仍为state=0x%04X；请求双手待机，"
                           "reset_ready保持0，不允许SHM接管。\n", DEXHAND_LABELS[h],
                           DEXHAND_FINGER_LABELS[f], hand_in->finger[f].state);
                    still_warned = 1;
                }
        }
        if (still_warned) {
            g_dexhand_reset_ready.store(0, std::memory_order_release);
            finish_dexhand_cycle(command, cycle, 0);
            return;
        }
#endif
        printf("\n双手复位反馈门槛通过：10指0x55回显，至少5秒且稳定1秒；不是厂家复位完成位。\n");
        /* 归零在授予 reset_ready 之前完成：期间 reset_request/active 保持置位，
         * 状态机不会把本阶段当成“无人请求”而取消，SHM 也不会中途接管。 */
        if (!want_cycle && g_dexhand_reset_home) {
            cycle->phase = 5;
            cycle->home_started_sec = cycle->home_moved_sec = now;
            cycle->home_enabled_mask = 0;
            for (int h = 0; h < NUM_DEXHANDS; ++h) {
                const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
                for (int f = 0; f < DEXHAND_FINGERS; ++f)
                    for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a)
                        cycle->home_anchor[h][f][a] =
                            in ? (int16_t)dexhand_actual_axis(in->finger[f], a) : 0;
            }
            for (int h = 0; h < NUM_DEXHANDS; ++h) {
                const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
                for (int f = 0; f < DEXHAND_FINGERS; ++f)
                    if (in && !in->finger[f].state)   /* 带故障的手指不参与 */
                        cycle->home_enabled_mask |= 1 << (h * DEXHAND_FINGERS + f);
            }
            g_dexhand_cycle_phase.store(5, std::memory_order_release);
            printf("复位完成，开始把手指送回 0 度（仅指尖与基关节俯仰，侧摆保持不动；"
                   "%d ms 规划，最多 %.0f 秒；带故障的手指跳过，本段运动失败不停机）。\n",
                   DEXHAND_HOME_PLAN_MS, DEXHAND_HOME_TIMEOUT_S);
            return;
        }
        g_dexhand_reset_ready.store(1, std::memory_order_release);
        g_dexhand_reset_request.store(0, std::memory_order_release);
        g_dexhand_reset_active.store(0, std::memory_order_release);
#ifdef ARM_CSP_RESET_WARN_PROBE
        g_dexhand_reset_warning_latch.store(0, std::memory_order_release);
#endif
        disable_dexhand_snapshot(command);
        cycle->initialized = cycle->phase = 0;
        if (!want_cycle) {
            finish_dexhand_cycle(command, cycle, 0);
            printf("本次只复位；已请求双手待机，未发送0x22。\n"); return;
        }
        if (!begin_dexhand_position_cycle(now, cycle)) {
            finish_dexhand_cycle(command, cycle, 0); return;
        }
    }

    /* Bound measured feedback around the ORIGINAL captured window. This margin
     * never enlarges transmitted endpoints. It allows the initial recovery pose. */
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const auto *in = (const dexhand_inputs_t *)ec_slave[DEXHAND_SLAVES[h]].inputs;
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            const auto &finger = in->finger[f];
            if ((cycle->phase == 2 && finger.run_mode != DEXHAND_MODE_POSITION) ||
                (cycle->phase == 1 && finger.run_mode != DEXHAND_MODE_DISABLE &&
                 finger.run_mode != DEXHAND_MODE_RESET && finger.run_mode != DEXHAND_MODE_POSITION)) {
                disable_dexhand_snapshot(command);
                (void)dexhand_fail_stop("unexpected position-mode feedback"); return;
            }
            for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
                int q = dexhand_actual_axis(finger, a);
                const int lo = std::min((int)cycle->initial_cdeg[h][f][a], (int)cycle->low_cdeg[h][f][a]);
                const int hi = std::max((int)cycle->initial_cdeg[h][f][a], (int)cycle->high_cdeg[h][f][a]);
                if (q < lo - DEXHAND_OBSERVATION_MARGIN_CDEG || q > hi + DEXHAND_OBSERVATION_MARGIN_CDEG) {
                    disable_dexhand_snapshot(command);
                    (void)dexhand_fail_stop("feedback exceeded frozen cycle window plus 1 degree"); return;
                }
                if (cycle->phase == 2 && cycle->fresh[h]) {
                    cycle->observed_min[h][f][a] = (int16_t)std::min(q, (int)cycle->observed_min[h][f][a]);
                    cycle->observed_max[h][f][a] = (int16_t)std::max(q, (int)cycle->observed_max[h][f][a]);
                    if (now - cycle->half_started_sec >= (DEXHAND_CYCLE_HALF_PERIOD_MS - 500) / 1000.0) {
                        if (cycle->high_phase && abs(q - cycle->high_cdeg[h][f][a]) <= 100)
                            cycle->hit_high[h][f][a] = 1;
                        if (!cycle->high_phase && abs(q - cycle->low_cdeg[h][f][a]) <= 100)
                            cycle->hit_low[h][f][a] = 1;
                    }
                }
            }
        }
    }
    if (cycle->phase == 1) {
        hold_dexhand_cycle_at_start(command, cycle);
        if (!dexhand_all_position_modes_acknowledged()) cycle->mode_confirm_cycles = 0;
        else if (cycle->last_frame[0] != cycle->ack_frame[0] &&
                 cycle->last_frame[1] != cycle->ack_frame[1]) {
            ++cycle->mode_confirm_cycles;
            for (int h = 0; h < NUM_DEXHANDS; ++h) cycle->ack_frame[h] = cycle->last_frame[h];
        }
        if (cycle->mode_confirm_cycles >= DEXHAND_CYCLE_MODE_CONFIRM_CYCLES) {
            cycle->phase = 2; cycle->high_phase = 1; cycle->half_started_sec = now;
            cycle->next_switch_sec = now + DEXHAND_CYCLE_HALF_PERIOD_MS / 1000.0;
            g_dexhand_cycle_phase.store(2, std::memory_order_release);
            g_dexhand_cycle_active.store(1, std::memory_order_release);
            printf("\n双手10指0x22新反馈已确认：开始两轮±5度往返，半周期2500ms，10秒后仅双手待机。\n");
        } else if (now >= cycle->arm_deadline_sec) {
            print_dexhand_cycle_arm_failure();
            finish_dexhand_cycle(command, cycle, 0);
            g_dexhand_reset_ready.store(0, std::memory_order_release); return;
        } else return;
    } else if (now >= cycle->next_switch_sec) {
        ++cycle->completed_halves;
        g_dexhand_cycle_completed_halves.store(cycle->completed_halves, std::memory_order_relaxed);
        if (cycle->completed_halves >= DEXHAND_CYCLE_HALF_COUNT) {
            finish_dexhand_cycle(command, cycle, 1); return;
        }
        cycle->high_phase = !cycle->high_phase; cycle->half_started_sec = now;
        cycle->next_switch_sec = now + DEXHAND_CYCLE_HALF_PERIOD_MS / 1000.0;
    }
    for (int h = 0; h < NUM_DEXHANDS; ++h)
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
                command->target_cdeg[h][f][a] = cycle->high_phase ?
                    cycle->high_cdeg[h][f][a] : cycle->low_cdeg[h][f][a];
                g_dexhand_cycle_target_cdeg[h][f][a].store(
                    command->target_cdeg[h][f][a], std::memory_order_relaxed);
            }
            command->plan_ms[h][f] = DEXHAND_CYCLE_HALF_PERIOD_MS;
            command->stop_force[h][f] = DEXHAND_CYCLE_STOP_FORCE;
            command->enabled[h][f] = 1;
        }
}

static int read_tihu_feedback(float pos_rad[NUM_TIHU_JOINTS],
                              float current_a[NUM_TIHU_JOINTS])
{
    const unsigned int before = g_tihu_feedback_seq.load(std::memory_order_acquire);
    if (before == 0 || (before & 1U)) return 0;
    int valid[NUM_TIHU_JOINTS];
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        valid[j] = g_tihu_feedback_valid[j].load(std::memory_order_relaxed);
        pos_rad[j] = g_tihu_feedback_pos_rad[j].load(std::memory_order_relaxed);
        current_a[j] = g_tihu_feedback_current_a[j].load(std::memory_order_relaxed);
    }
    const unsigned int after = g_tihu_feedback_seq.load(std::memory_order_acquire);
    if (before != after || (after & 1U)) return 0;
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) if (!valid[j]) return 0;
    return 1;
}

static volatile double  g_tau_g_nm[NUM_JOINTS] = {0.0};
static volatile int16_t g_torque_ff_raw[NUM_JOINTS] = {0};
static volatile int16_t g_iq_gravity_raw[NUM_JOINTS] = {0};
/* 调试阶段一旦使能就锁住 TiHu 目标位置（见 tihu_official_hold_latched）。
 * --no-tihu-brake-hold 恢复原来的“全程跟随实测”。 */
static bool g_tihu_brake_hold = true;
/* 锁存瞬间的位置，供调试阶段结束后报告“锁住之后还被推了多少”。 */
static std::atomic<int32_t> g_tihu_latch_counts[NUM_TIHU_JOINTS];
static std::atomic<int> g_tihu_latch_valid[NUM_TIHU_JOINTS];
/* 模型重力力矩（Nm），仅供 `grav` 只读核对，不参与控制。 */
static volatile double  g_gravity_tau_nm[NUM_JOINTS] = {0};
static volatile int16_t g_iq_deadzone_raw[NUM_JOINTS] = {0};
static volatile double  g_iq_deadzone_lpf_raw[NUM_JOINTS] = {0.0};
static volatile double  g_dz_b0_iq_mA[NUM_JOINTS] = {0.0};
static volatile double  g_dz_bc_iq_mA[NUM_JOINTS] = {0.0};
static volatile int     g_deadzone_comp_enable = J12_DEADZONE_COMP_ENABLE_DEFAULT;
static volatile double  g_deadzone_comp_scale_joint[NUM_JOINTS] = {
    Z_SCALE_J1_DEFAULT,
    Z_SCALE_J2_DEFAULT,
    Z_SCALE_J3_DEFAULT,
    Z_SCALE_J4_DEFAULT,
    Z_SCALE_J5_DEFAULT,
    Z_SCALE_J6_DEFAULT,
    Z_SCALE_J7_DEFAULT,
    R_Z_SCALE_J1_DEFAULT,
    R_Z_SCALE_J2_DEFAULT,
    R_Z_SCALE_J3_DEFAULT,
    R_Z_SCALE_J4_DEFAULT,
    R_Z_SCALE_J5_DEFAULT,
    R_Z_SCALE_J6_DEFAULT,
    R_Z_SCALE_J7_DEFAULT
};

static volatile double  g_j67_static_dz_scale_joint[NUM_JOINTS] = {
    0.0, 0.0, 0.0, 0.0, 0.0,
    J67_DZ_STATIC_SCALE_DEFAULT, J67_DZ_STATIC_SCALE_DEFAULT,
    0.0, 0.0, 0.0, 0.0, 0.0,
    J67_DZ_STATIC_SCALE_DEFAULT, J67_DZ_STATIC_SCALE_DEFAULT
};
static volatile double  g_j67_runtime_dz_scale[NUM_JOINTS] = {0.0};
static volatile int     g_j67_drag_active[NUM_JOINTS] = {0};
static volatile int     g_j67_dz_dir[NUM_JOINTS] = {0};
static volatile double  g_j67_last_motion_time[NUM_JOINTS] = {0.0};

/* 方案 B：J6/J7 启动 boost 状态。
 *  g_j67_boost_decay: 当前 boost 衰减进度，1.0 = 启动瞬间，0.0 = 已衰减完
 *  g_j67_was_below_off: 上一周期是否处于静止区，用于检测 v 穿过 OFF 的上升沿
 *  g_j67_boost_gain:   每个关节的启动放大倍数（运行时可调）
 *  g_j67_boost_t0:     当前 boost 起始时间，用于指数衰减计算
 */
static volatile double  g_j67_boost_decay[NUM_JOINTS] = {0.0};
static volatile int     g_j67_was_below_off[NUM_JOINTS] = {
    1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1
};
static volatile double  g_j67_boost_gain[NUM_JOINTS] = {
    1.0, 1.0, 1.0, 1.0, 1.0,
    J67_DZ_BOOST_DEFAULT, J67_DZ_BOOST_DEFAULT,
    1.0, 1.0, 1.0, 1.0, 1.0,
    J67_DZ_BOOST_DEFAULT, J67_DZ_BOOST_DEFAULT
};
static volatile double  g_j67_boost_t0[NUM_JOINTS] = {0.0};

static volatile double  g_gravity_ff_ramp = 0.0;
static volatile double  g_gravity_t0_sec = 0.0;

/* 零力拖动状态量 */
static volatile int     g_zero_force_enable = ZERO_FORCE_ENABLE_DEFAULT;
static volatile double  g_zero_force_ext_raw[NUM_JOINTS] = {0.0};
static volatile double  g_zero_force_ext_raw_filt[NUM_JOINTS] = {0.0};
static volatile double  g_zero_force_target_rviz_deg[NUM_JOINTS] = {0.0};
static volatile int     g_zero_force_target_valid[NUM_JOINTS] = {0};
static volatile double  g_zero_force_cmd_vel_deg_s[NUM_JOINTS] = {0.0};
static volatile int     g_zero_force_ext_sign[NUM_JOINTS] = {
    -1, -1, -1, -1, -1, -1, -1,
    +1, +1, +1, +1, +1, +1, +1
};


static volatile double  g_zero_force_torque_bias_raw[NUM_JOINTS] = {0.0};
static volatile int     g_zero_force_torque_bias_valid = 0;
static volatile int     g_zero_force_bias_collecting = 0;
static volatile int     g_zero_force_bias_sample_count = 0;
static double           g_zero_force_bias_sum_raw[NUM_JOINTS] = {0.0};
static volatile int     g_zero_force_pending_enable_after_bias = 0;

/* 方案 1 启动死区状态：用低速同向速度确认代替 ext_raw 方向判断。 */
static volatile int     g_zero_force_startup_vel_count[NUM_JOINTS] = {0};
static volatile int     g_zero_force_startup_vel_dir[NUM_JOINTS] = {0};
static volatile int     g_zero_force_startup_vel_active[NUM_JOINTS] = {0};


/* 末端回中导纳状态量 */
static volatile int     g_ee_admit_enable = EE_ADMIT_ENABLE_DEFAULT;
static volatile int     g_ee_home_valid = 0;
static volatile double  g_ee_home_xyz[3] = {0.0, 0.0, 0.0};
static volatile double  g_ee_pos_xyz[3] = {0.0, 0.0, 0.0};
static volatile double  g_ee_err_xyz[3] = {0.0, 0.0, 0.0};
static volatile double  g_ee_force_raw[3] = {0.0, 0.0, 0.0};
static volatile double  g_ee_force_filt_raw[3] = {0.0, 0.0, 0.0};
static volatile double  g_ee_cmd_vel_m_s[3] = {0.0, 0.0, 0.0};
static volatile double  g_ee_last_pos_xyz[3] = {0.0, 0.0, 0.0};
static volatile int     g_ee_last_pos_valid = 0;
static volatile double  g_ee_target_rviz_deg[NUM_JOINTS] = {0.0};
static volatile int     g_ee_target_valid[NUM_JOINTS] = {0};
static volatile double  g_ee_home_joint_rviz_deg[NUM_JOINTS] = {0.0};
static volatile int     g_ee_home_joint_valid[NUM_JOINTS] = {0};
static volatile double  g_ee_return_qdot_deg_s[NUM_JOINTS] = {0.0};
static volatile double  g_ee_return_stall_boost[NUM_JOINTS] = {
    1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
    1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0
};
static volatile int32_t g_ee_target_velocity_raw[NUM_JOINTS] = {0};
static volatile int     g_ee_settle_cycles_left = 0;


#if USE_PINOCCHIO_GRAVITY_FF
static pinocchio::Model g_pin_model;
static std::unique_ptr<pinocchio::Data> g_pin_data;
static Eigen::VectorXd g_pin_q;
static int g_pin_qidx[NUM_JOINTS] = {0};
static int g_pin_vidx[NUM_JOINTS] = {0};
static int g_tihu_pin_qidx[NUM_TIHU_JOINTS] = {0};
static int g_tihu_pin_valid[NUM_TIHU_JOINTS] = {0};
static int g_pin_ready = 0;

static pinocchio::FrameIndex g_ee_frame_id = 0;
static pinocchio::JointIndex g_ee_joint_id = 0;
static int g_ee_use_frame = 0;
static int g_ee_ready = 0;
static Eigen::Matrix<double, 6, Eigen::Dynamic> g_ee_J6;
static Eigen::Matrix<double, 3, Eigen::Dynamic> g_ee_Jv;
static Eigen::VectorXd g_ee_tau_ext;
static Eigen::VectorXd g_ee_dq_cmd;
#endif

/* ===================== 工具函数 ===================== */
static inline double counts_to_deg(int32_t counts) { return (double)counts / DEG_SCALE; }
static inline int32_t deg_to_counts(double deg)    { return (int32_t)llround(deg * DEG_SCALE); }
static inline double deg_to_rad(double deg) { return deg * M_PI / 180.0; }

static double now_sec(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static inline void add_ns(struct timespec *ts, long long ns)
{
    ts->tv_nsec += (long)ns;
    while (ts->tv_nsec >= 1000000000L) {
        ts->tv_nsec -= 1000000000L;
        ts->tv_sec += 1;
    }
}

static inline int timespec_after(const struct timespec *a, const struct timespec *b)
{
    return a->tv_sec > b->tv_sec || (a->tv_sec == b->tv_sec && a->tv_nsec > b->tv_nsec);
}

static int64_t g_dc_integral = 0;
static std::atomic<int64_t> g_dc_delta_ns{0};
static std::atomic<int64_t> g_dc_offset_ns{0};
static std::atomic<int64_t> g_cycle_max_wake_late_ns{0};
static std::atomic<unsigned long> g_cycle_rebase_count{0};
static std::atomic<unsigned long> g_cycle_late_over_1ms{0};

static int64_t timespec_diff_ns(const struct timespec *a,
                                const struct timespec *b)
{
    return (int64_t)(a->tv_sec - b->tv_sec) * 1000000000LL +
           (int64_t)a->tv_nsec - (int64_t)b->tv_nsec;
}

static void record_max_wake_lateness(int64_t late_ns)
{
    int64_t previous = g_cycle_max_wake_late_ns.load(std::memory_order_relaxed);
    while (late_ns > previous &&
           !g_cycle_max_wake_late_ns.compare_exchange_weak(
               previous, late_ns, std::memory_order_relaxed)) {}
    if (late_ns >= EC_CYCLETIME_NS) {
        g_cycle_late_over_1ms.fetch_add(1, std::memory_order_relaxed);
    }
}

static void reset_dc_clock_correction(void)
{
    g_dc_integral = 0;
    g_dc_delta_ns = 0;
    g_dc_offset_ns = 0;
}

/* Standard SOEM PI correction.  Keep the host PDO exchange about 50 us after
 * TiHu Sync0 and remove long-term CLOCK_MONOTONIC/DC frequency drift. */
static void update_dc_clock_correction(void)
{
    if (ec_DCtime == 0) return;
    int64_t delta = (ec_DCtime - 50000LL) % EC_CYCLETIME_NS;
    if (delta > EC_CYCLETIME_NS / 2) delta -= EC_CYCLETIME_NS;
    if (delta < -EC_CYCLETIME_NS / 2) delta += EC_CYCLETIME_NS;
    if (delta > 0) ++g_dc_integral;
    if (delta < 0) --g_dc_integral;
    g_dc_delta_ns = delta;
    g_dc_offset_ns = -(delta / 100) - (g_dc_integral / 20);
}

static int receive_processdata_synced(int timeout_us)
{
    const int received_wkc = ec_receive_processdata(timeout_us);
    update_dc_clock_correction();
    return received_wkc;
}

static void sleep_next_period(struct timespec *deadline)
{
    add_ns(deadline, EC_CYCLETIME_NS +
                     g_dc_offset_ns.load(std::memory_order_relaxed));
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    if (timespec_after(&now, deadline)) {
        /* Rebase after an overrun instead of issuing back-to-back catch-up
         * frames, which is particularly undesirable with DC slaves. */
        g_cycle_rebase_count.fetch_add(1, std::memory_order_relaxed);
        *deadline = now;
        add_ns(deadline, EC_CYCLETIME_NS +
                         g_dc_offset_ns.load(std::memory_order_relaxed));
    }
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, deadline, NULL) == EINTR) {}
    clock_gettime(CLOCK_MONOTONIC, &now);
    const int64_t wake_late_ns = timespec_diff_ns(&now, deadline);
    record_max_wake_lateness(wake_late_ns > 0 ? wake_late_ns : 0);
}

static double smoothstep01(double u)
{
    if (u <= 0.0) return 0.0;
    if (u >= 1.0) return 1.0;
    return u * u * (3.0 - 2.0 * u);
}

static inline double clamp_double(double x, double lo, double hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline double zero_force_ext_deadband_for_joint(int j)
{
    return (local_joint_index(j) == 6) ? J7_ZERO_FORCE_EXT_DEADBAND_RAW : ZERO_FORCE_EXT_DEADBAND_RAW;
}

static inline double zero_force_ext_full_for_joint(int j)
{
    return (local_joint_index(j) == 6) ? J7_ZERO_FORCE_EXT_FULL_RAW : ZERO_FORCE_EXT_FULL_RAW;
}

static inline double zero_force_vel_limit_for_joint(int j)
{
    return (local_joint_index(j) == 6) ? J7_ZERO_FORCE_VEL_LIMIT_DEG_S : ZERO_FORCE_VEL_LIMIT_DEG_S;
}

static inline double zero_force_cmd_lead_limit_for_joint(int j)
{
    return (local_joint_index(j) == 6) ? J7_ZERO_FORCE_CMD_LEAD_LIMIT_DEG : ZERO_FORCE_CMD_LEAD_LIMIT_DEG;
}

static inline double zero_force_startup_vel_on_raw_for_joint(int j)
{
    switch (local_joint_index(j)) {
        case 5: return J6_ZERO_FORCE_STARTUP_VEL_ON_RAW;
        case 6: return J7_ZERO_FORCE_STARTUP_VEL_ON_RAW;
        default: return ZERO_FORCE_STARTUP_VEL_ON_RAW;
    }
}

static inline double zero_force_startup_vel_off_raw_for_joint(int j)
{
    switch (local_joint_index(j)) {
        case 5: return J6_ZERO_FORCE_STARTUP_VEL_OFF_RAW;
        case 6: return J7_ZERO_FORCE_STARTUP_VEL_OFF_RAW;
        default: return ZERO_FORCE_STARTUP_VEL_OFF_RAW;
    }
}

static inline double zero_force_startup_dz_scale_for_joint(int j)
{
    switch (local_joint_index(j)) {
        case 5: return J6_ZERO_FORCE_STARTUP_DZ_SCALE;
        case 6: return J7_ZERO_FORCE_STARTUP_DZ_SCALE;
        default: return ZERO_FORCE_STARTUP_DZ_SCALE;
    }
}

static inline int zero_force_startup_confirm_cycles(void)
{
    return (ZERO_FORCE_STARTUP_VEL_CONFIRM_CYCLES < 1) ? 1 : ZERO_FORCE_STARTUP_VEL_CONFIRM_CYCLES;
}

static inline void zero_force_startup_vel_state_reset(int j)
{
    if (j < 0 || j >= NUM_JOINTS) return;
    g_zero_force_startup_vel_count[j] = 0;
    g_zero_force_startup_vel_dir[j] = 0;
    g_zero_force_startup_vel_active[j] = 0;
}

static int cia402_is_operation_enabled(uint16_t sw);

static double zero_force_estimate_external_raw(int j, const inputs_t *in,
                                               double raw_gravity_hint,
                                               double raw_deadzone_hint,
                                               int use_runtime_sign)
{
    if (!in || j < 0 || j >= NUM_JOINTS) return 0.0;

    /* 0x6077 的单位在你当前代码中按 iq/raw 处理。
     * 先减掉本程序已经写入的重力与死区前馈，得到外扰残差；
     * 再乘方向符号；最后扣掉静态 torque bias，避免无人触碰时自己跑。
     */
    double ext = (double)in->torque - raw_gravity_hint - raw_deadzone_hint;
    if (use_runtime_sign) {
        ext *= (double)g_zero_force_ext_sign[j];
#if ZERO_FORCE_BIAS_ENABLE
        if (g_zero_force_torque_bias_valid) {
            ext -= (double)g_zero_force_torque_bias_raw[j];
        }
#endif
    }
    return ext;
}

static void zero_force_bias_clear(int clear_value)
{
#if ZERO_FORCE_BIAS_ENABLE
    g_zero_force_bias_collecting = 0;
    g_zero_force_bias_sample_count = 0;
    g_zero_force_pending_enable_after_bias = 0;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        g_zero_force_bias_sum_raw[j] = 0.0;
        if (clear_value) {
            g_zero_force_torque_bias_raw[j] = 0.0;
            g_zero_force_ext_raw[j] = 0.0;
            g_zero_force_ext_raw_filt[j] = 0.0;
            g_zero_force_cmd_vel_deg_s[j] = 0.0;
            zero_force_startup_vel_state_reset(j);
            g_zero_force_target_valid[j] = 0;
        }
    }
    if (clear_value) {
        g_zero_force_torque_bias_valid = 0;
        g_zero_force_enable = 0;
    }
#endif
}

static void zero_force_bias_start(int enable_after_done)
{
#if ZERO_FORCE_BIAS_ENABLE
    g_zero_force_enable = 0;  /* 标定期间禁止外力残差积分目标 */
    g_zero_force_bias_collecting = 1;
    g_zero_force_bias_sample_count = 0;
    g_zero_force_torque_bias_valid = 0;
    g_zero_force_pending_enable_after_bias = enable_after_done ? 1 : 0;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        g_zero_force_bias_sum_raw[j] = 0.0;
        g_zero_force_torque_bias_raw[j] = 0.0;
        g_zero_force_ext_raw[j] = 0.0;
        g_zero_force_ext_raw_filt[j] = 0.0;
        g_zero_force_cmd_vel_deg_s[j] = 0.0;
        zero_force_startup_vel_state_reset(j);
        g_zero_force_target_valid[j] = 0;
    }
#else
    (void)enable_after_done;
#endif
}

static void zero_force_bias_update_sample(void)
{
#if ZERO_FORCE_BIAS_ENABLE
    if (!g_zero_force_bias_collecting) return;

    /* 等重力 ramp 基本稳定后再采样，否则 bias 会把 ramp 过程也记进去。 */
    if (g_gravity_ff_enable && g_gravity_ff_ramp < ZERO_FORCE_BIAS_MIN_GRAVITY_RAMP) {
        return;
    }

    for (int j = 0; j < NUM_JOINTS; ++j) {
        uint16_t slave = JOINT_SLAVES[j];
        inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
        if (!in || !cia402_is_operation_enabled(in->statusword)) return;
    }

    for (int j = 0; j < NUM_JOINTS; ++j) {
        uint16_t slave = JOINT_SLAVES[j];
        inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
        double sample = (double)in->torque - (double)g_iq_gravity_raw[j] - (double)g_iq_deadzone_raw[j];
        sample *= (double)g_zero_force_ext_sign[j];
        g_zero_force_bias_sum_raw[j] += sample;
    }

    g_zero_force_bias_sample_count++;
    if (g_zero_force_bias_sample_count >= ZERO_FORCE_BIAS_SAMPLES) {
        for (int j = 0; j < NUM_JOINTS; ++j) {
            g_zero_force_torque_bias_raw[j] = g_zero_force_bias_sum_raw[j] / (double)g_zero_force_bias_sample_count;
            g_zero_force_ext_raw[j] = 0.0;
            g_zero_force_ext_raw_filt[j] = 0.0;
            g_zero_force_cmd_vel_deg_s[j] = 0.0;
            zero_force_startup_vel_state_reset(j);
            g_zero_force_target_valid[j] = 0;
        }
        g_zero_force_torque_bias_valid = 1;
        g_zero_force_bias_collecting = 0;
        if (g_zero_force_pending_enable_after_bias) {
            g_zero_force_enable = 1;
        }
        RT_DEBUG("Zero-force torque bias raw: ");
        for (int j = 0; j < NUM_JOINTS; ++j) {
            RT_DEBUG("%s=%+.1f%s", JOINT_LABELS[j], (double)g_zero_force_torque_bias_raw[j],
                   (j == NUM_JOINTS - 1) ? "" : " ");
        }
        RT_DEBUG("\n");
        printf("Zero-force torque bias 标定完成%s\n", g_zero_force_enable ? "，已自动 m=1" : "，请手动输入 m 1 开启纯零力拖动");
        fflush(stdout);
    }
#endif
}

static double zero_force_apply_deadband(double x, double deadband, double full)
{
    double ax = fabs(x);
    if (ax <= deadband) return 0.0;

    double u = (ax - deadband) / (full - deadband);
    u = clamp_double(u, 0.0, 1.0);

    /* smoothstep 只改变启动柔顺性；保留 x 的真实幅值，避免刚过阈值突跳。 */
    double gain = smoothstep01(u);
    return (x > 0.0 ? +1.0 : -1.0) * (ax - deadband) * gain;
}

static int32_t compute_zero_force_target_raw(int j, const inputs_t *in)
{
    if (!in || j < 0 || j >= NUM_JOINTS) return 0;
    if (!g_zero_force_enable) {
        g_zero_force_target_valid[j] = 0;
        g_zero_force_cmd_vel_deg_s[j] = 0.0;
        zero_force_startup_vel_state_reset(j);
        g_zero_force_ext_raw[j] = 0.0;
        g_zero_force_ext_raw_filt[j] = 0.0;
        return in->position;
    }

    double q_now = raw_to_rviz_deg(j, in->position);

    if (!g_zero_force_target_valid[j]) {
        g_zero_force_target_rviz_deg[j] = q_now;
        g_zero_force_target_valid[j] = 1;
        g_zero_force_ext_raw_filt[j] = 0.0;
    }

    double ext_raw = zero_force_estimate_external_raw(
        j, in, (double)g_iq_gravity_raw[j], (double)g_iq_deadzone_raw[j], 1);

    double alpha = ZERO_FORCE_EXT_LPF_ALPHA;
    alpha = clamp_double(alpha, 0.0, 0.999);
    g_zero_force_ext_raw_filt[j] = alpha * g_zero_force_ext_raw_filt[j] + (1.0 - alpha) * ext_raw;
    g_zero_force_ext_raw[j] = ext_raw;

    double ext_eff = zero_force_apply_deadband(g_zero_force_ext_raw_filt[j],
                                               zero_force_ext_deadband_for_joint(j),
                                               zero_force_ext_full_for_joint(j));

    double v_cmd = ZERO_FORCE_ADMIT_GAIN_DEG_PER_S_PER_RAW[j] * ext_eff;
    v_cmd = clamp_double(v_cmd, -zero_force_vel_limit_for_joint(j), zero_force_vel_limit_for_joint(j));
    g_zero_force_cmd_vel_deg_s[j] = v_cmd;

    double q_ref = g_zero_force_target_rviz_deg[j];

    if (fabs(ext_eff) <= 1e-9) {
        /* 没有人手外力时，参考点缓慢贴回实际位置，避免松手后继续“拉着走”。 */
        q_ref += ZERO_FORCE_CMD_SYNC_RATE * (q_now - q_ref);
    } else {
        q_ref += v_cmd * EC_DT_SEC;
    }

    /* 参考点永远只允许在实际位置附近一个很小窗口内超前。
     * 这比直接积分位置更安全，不会因为估计偏置长期漂走。
     */
    double lead = q_ref - q_now;
    lead = clamp_double(lead, -zero_force_cmd_lead_limit_for_joint(j), zero_force_cmd_lead_limit_for_joint(j));
    q_ref = q_now + lead;

    g_zero_force_target_rviz_deg[j] = q_ref;
    return rviz_deg_to_raw(j, q_ref);
}

#if USE_PINOCCHIO_GRAVITY_FF
static int fill_tihu_pin_q_from_actual(void)
{
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        if (!g_tihu_pin_valid[j]) continue;
        tihu_inputs_t *in = (tihu_inputs_t *)ec_slave[TIHU_SLAVES[j]].inputs;
        if (!in) return 0;
        /* 用已标定的机械角，而不是原始驱动角减一个编译期常量：机械零位只有
         * YAML 一个来源，避免两处零位不一致时重力补偿被静默算错。 */
        const double mech_deg = tihu_raw_to_mech_deg(j, in->position);
        if (!std::isfinite(mech_deg)) return 0;
        g_pin_q[g_tihu_pin_qidx[j]] = (double)TIHU_PIN_Q_SIGN[j] *
            deg_to_rad(mech_deg - (double)TIHU_PIN_URDF_ZERO_DEG[j]);
    }
    return 1;
}

static int fill_pin_q_from_actual_for_control(void)
{
    if (!g_pin_ready) return 0;
    g_pin_q = pinocchio::neutral(g_pin_model);
    for (int j = 0; j < NUM_JOINTS; ++j) {
        uint16_t slave = JOINT_SLAVES[j];
        inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
        if (!in || !g_rviz_zero_valid[j]) return 0;
        double q_rviz_deg = raw_to_rviz_deg(j, in->position);
        g_pin_q[g_pin_qidx[j]] = PIN_Q_SIGN[j] * deg_to_rad(q_rviz_deg);
    }
    return fill_tihu_pin_q_from_actual();
}
#endif

static double apply_norm_deadband_vec3(Eigen::Vector3d f, double deadband, double full, Eigen::Vector3d *out)
{
    double n = f.norm();
    if (n <= deadband) {
        *out = Eigen::Vector3d::Zero();
        return 0.0;
    }
    double u = (n - deadband) / (full - deadband);
    u = clamp_double(u, 0.0, 1.0);
    double gain = smoothstep01(u);
    *out = f * ((n - deadband) / n) * gain;
    return out->norm();
}

/* 末端回中导纳：根据关节外力残差估计末端等效力，生成末端 XYZ 速度，
 * 再用阻尼最小二乘雅可比逆映射成 7 个关节的 CSP 小步目标。
 */
static int compute_ee_admittance_targets_raw(int32_t target_raw[NUM_JOINTS])
{
    for (int j = 0; j < NUM_JOINTS; ++j) {
        uint16_t slave = JOINT_SLAVES[j];
        inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
        target_raw[j] = in ? in->position : 0;
    }

#if USE_PINOCCHIO_GRAVITY_FF
    if (!g_ee_admit_enable || !g_pin_ready || !g_ee_ready) return 0;
    if (!fill_pin_q_from_actual_for_control()) return 0;

    try {
        pinocchio::forwardKinematics(g_pin_model, *g_pin_data, g_pin_q);
        pinocchio::computeJointJacobians(g_pin_model, *g_pin_data, g_pin_q);
        pinocchio::updateFramePlacements(g_pin_model, *g_pin_data);

        Eigen::Vector3d p;
        g_ee_J6.setZero();
        if (g_ee_use_frame) {
            p = (*g_pin_data).oMf[g_ee_frame_id].translation();
            pinocchio::getFrameJacobian(g_pin_model, *g_pin_data, g_ee_frame_id,
                                        pinocchio::LOCAL_WORLD_ALIGNED, g_ee_J6);
        } else {
            p = (*g_pin_data).oMi[g_ee_joint_id].translation();
            pinocchio::getJointJacobian(g_pin_model, *g_pin_data, g_ee_joint_id,
                                        pinocchio::LOCAL_WORLD_ALIGNED, g_ee_J6);
        }
        g_ee_Jv = g_ee_J6.topRows(3);

        if (!g_ee_home_valid) {
            for (int k = 0; k < 3; ++k) {
                g_ee_home_xyz[k] = p[k];
                g_ee_last_pos_xyz[k] = p[k];
                g_ee_force_filt_raw[k] = 0.0;
                g_ee_cmd_vel_m_s[k] = 0.0;
            }
            /* home 记录的同时，把 7 个关节的导纳目标也初始化为当前实际位置。
             * 后续回中控制在这个目标上积分，而不是每个周期只发 q_now+dt 小步。
             */
            for (int jj = 0; jj < NUM_JOINTS; ++jj) {
                uint16_t s2 = JOINT_SLAVES[jj];
                inputs_t *in2 = (inputs_t *)ec_slave[s2].inputs;
                if (in2 && g_rviz_zero_valid[jj]) {
                    double q_home_j = raw_to_rviz_deg(jj, in2->position);
                    g_ee_target_rviz_deg[jj] = q_home_j;
                    g_ee_target_valid[jj] = 1;
                    g_ee_home_joint_rviz_deg[jj] = q_home_j;
                    g_ee_home_joint_valid[jj] = 1;
                } else {
                    g_ee_target_rviz_deg[jj] = 0.0;
                    g_ee_target_valid[jj] = 0;
                    g_ee_home_joint_rviz_deg[jj] = 0.0;
                    g_ee_home_joint_valid[jj] = 0;
                }
                g_ee_return_qdot_deg_s[jj] = 0.0;
                g_ee_target_velocity_raw[jj] = 0;
            }
            g_ee_home_valid = 1;
            g_ee_last_pos_valid = 1;
            g_ee_settle_cycles_left = EE_HOME_SETTLE_CYCLES;
        }

        Eigen::Vector3d home((double)g_ee_home_xyz[0],
                             (double)g_ee_home_xyz[1],
                             (double)g_ee_home_xyz[2]);
        Eigen::Vector3d xerr = p - home;

        Eigen::Vector3d v_meas = Eigen::Vector3d::Zero();
        if (g_ee_last_pos_valid) {
            v_meas[0] = (p[0] - g_ee_last_pos_xyz[0]) / EC_DT_SEC;
            v_meas[1] = (p[1] - g_ee_last_pos_xyz[1]) / EC_DT_SEC;
            v_meas[2] = (p[2] - g_ee_last_pos_xyz[2]) / EC_DT_SEC;
        }
        for (int k = 0; k < 3; ++k) {
            g_ee_last_pos_xyz[k] = p[k];
            g_ee_pos_xyz[k] = p[k];
            g_ee_err_xyz[k] = xerr[k];
        }
        g_ee_last_pos_valid = 1;

        double ee_pos_err_norm = xerr.norm();
        double ee_max_joint_home_err_abs = 0.0;
        for (int jj = 0; jj < NUM_JOINTS; ++jj) {
            uint16_t s2 = JOINT_SLAVES[jj];
            inputs_t *in2 = (inputs_t *)ec_slave[s2].inputs;
            if (in2 && g_rviz_zero_valid[jj] && g_ee_home_joint_valid[jj]) {
                double q_now_j = raw_to_rviz_deg(jj, in2->position);
                double e_j = fabs(g_ee_home_joint_rviz_deg[jj] - q_now_j);
                if (e_j > ee_max_joint_home_err_abs) ee_max_joint_home_err_abs = e_j;
            }
        }

        /* 到位停止：已经回到 home 附近后，不再继续给 q_ref 积分，也不再保持旧的 target lead。
         * 直接把目标同步为当前位置，切断“回位拉扯-静摩擦-死区补偿”的极限环。
         */
        if (!EE_CONSTANT_HOME_STIFFNESS_ENABLE &&
            ee_pos_err_norm < EE_RETURN_POS_DEADBAND_M &&
            ee_max_joint_home_err_abs < EE_JOINT_HOME_MAXERR_STOP_DEG) {
            for (int j = 0; j < NUM_JOINTS; ++j) {
                uint16_t slave = JOINT_SLAVES[j];
                inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
                target_raw[j] = in ? in->position : 0;
                if (in && g_rviz_zero_valid[j]) {
                    g_ee_target_rviz_deg[j] = raw_to_rviz_deg(j, in->position);
                    g_ee_target_valid[j] = 1;
                }
                g_ee_return_qdot_deg_s[j] = 0.0;
                    g_ee_return_stall_boost[j] = 1.0;
                    g_ee_target_velocity_raw[j] = 0;
            }
            for (int k = 0; k < 3; ++k) {
                g_ee_force_raw[k] = 0.0;
                g_ee_force_filt_raw[k] = 0.0;
                g_ee_cmd_vel_m_s[k] = 0.0;
            }
            return 1;
        }

        /* 安全保护：home 刚记录后的短时间内，不让末端导纳/回位项接管。
         * 只把 0x607A 设为当前实际位置，避免刚启动时因力矩残差、Jacobian 或 home 误差导致乱动。
         */
        if (g_ee_settle_cycles_left > 0) {
            g_ee_settle_cycles_left--;
            for (int j = 0; j < NUM_JOINTS; ++j) {
                uint16_t slave = JOINT_SLAVES[j];
                inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
                target_raw[j] = in ? in->position : 0;
                if (in && g_rviz_zero_valid[j]) {
                    g_ee_target_rviz_deg[j] = raw_to_rviz_deg(j, in->position);
                    g_ee_target_valid[j] = 1;
                }
                g_ee_return_qdot_deg_s[j] = 0.0;
                    g_ee_return_stall_boost[j] = 1.0;
                    g_ee_target_velocity_raw[j] = 0;
            }
            for (int k = 0; k < 3; ++k) {
                g_ee_force_raw[k] = 0.0;
                g_ee_force_filt_raw[k] = 0.0;
                g_ee_cmd_vel_m_s[k] = 0.0;
            }
            return 1;
        }

#if EE_CONSTANT_HOME_STIFFNESS_ENABLE
        /* 恒定刚度 home hold：
         * 1) 不再使用“到位后 target = 当前值”的自由区，否则初始推动会很软；
         * 2) 不再使用 q_ref/v_ref 回位轨迹，否则推开后会叠加额外虚拟刚度；
         * 3) 目标始终是 home 方向的限幅弹簧目标，刚度主要由 Jx_DRAG_KP/KD 决定。
         */
        for (int j = 0; j < NUM_JOINTS; ++j) {
            uint16_t slave = JOINT_SLAVES[j];
            inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
            if (!in || !g_rviz_zero_valid[j] || !g_ee_home_joint_valid[j]) {
                target_raw[j] = in ? in->position : 0;
                g_ee_return_qdot_deg_s[j] = 0.0;
                g_ee_target_velocity_raw[j] = 0;
                continue;
            }

            double q_now_deg = raw_to_rviz_deg(j, in->position);
            double q_home_deg = (double)g_ee_home_joint_rviz_deg[j];
            double err_home = q_home_deg - q_now_deg;
            double abs_err = fabs(err_home);

            double lead_limit = EE_CONSTANT_HOME_LEAD_LIMIT_DEG_J[j];
            if (lead_limit <= 0.0) lead_limit = EE_JOINT_TARGET_LEAD_LIMIT_DEG_J[j];
            if (lead_limit <= 0.0) lead_limit = EE_JOINT_TARGET_LEAD_LIMIT_DEG;

            double lead = 0.0;
            double qdot_dbg = 0.0;
            if (abs_err > EE_CONSTANT_HOME_DEADBAND_DEG) {
                lead = clamp_double(err_home, -lead_limit, lead_limit);

                /* 注意：恒定 home 刚度模式不再用 q_ref/qdot_ref 轨迹积分，
                 * 但死区补偿函数仍会参考 g_ee_return_qdot_deg_s[j] 来判断回位方向和低速补偿强度。
                 * 因此这里给一个“虚拟回位速度”仅用于死区方向/打印，不写 0x60FF。
                 */
                double v_abs = EE_SMOOTH_RETURN_K_VEL * abs_err;
                if (v_abs > EE_SMOOTH_RETURN_VMAX_DEG_S[j]) v_abs = EE_SMOOTH_RETURN_VMAX_DEG_S[j];
                qdot_dbg = (err_home > 0.0) ? v_abs : -v_abs;
            }

            double q_target = q_now_deg + lead;
            g_ee_target_rviz_deg[j] = q_target;
            g_ee_target_valid[j] = 1;
            g_ee_return_qdot_deg_s[j] = qdot_dbg;
            g_ee_target_velocity_raw[j] = 0;
            target_raw[j] = rviz_deg_to_raw(j, q_target);
        }
        for (int k = 0; k < 3; ++k) {
            g_ee_force_raw[k] = 0.0;
            g_ee_force_filt_raw[k] = 0.0;
            g_ee_cmd_vel_m_s[k] = 0.0;
        }
        return 1;
#endif

        g_ee_tau_ext.setZero();
        for (int j = 0; j < NUM_JOINTS; ++j) {
            uint16_t slave = JOINT_SLAVES[j];
            inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
            if (!in) return 0;
            double tau_ext_raw = zero_force_estimate_external_raw(
                j, in, (double)g_iq_gravity_raw[j], (double)g_iq_deadzone_raw[j], 1);
            if (g_pin_vidx[j] >= 0 && g_pin_vidx[j] < g_ee_tau_ext.size()) {
                g_ee_tau_ext[g_pin_vidx[j]] = tau_ext_raw;
            }
        }

        Eigen::Matrix3d A = g_ee_Jv * g_ee_Jv.transpose()
                          + (EE_DLS_LAMBDA * EE_DLS_LAMBDA) * Eigen::Matrix3d::Identity();
        Eigen::Vector3d f_raw = A.ldlt().solve(g_ee_Jv * g_ee_tau_ext);
        Eigen::Vector3d f_eff;
        apply_norm_deadband_vec3(f_raw, EE_FORCE_DEADBAND_RAW, EE_FORCE_FULL_RAW, &f_eff);

        double alpha = clamp_double(EE_FORCE_LPF_ALPHA, 0.0, 0.999);
        for (int k = 0; k < 3; ++k) {
            g_ee_force_raw[k] = f_raw[k];
            g_ee_force_filt_raw[k] = alpha * g_ee_force_filt_raw[k] + (1.0 - alpha) * f_eff[k];
        }
        Eigen::Vector3d f_filt((double)g_ee_force_filt_raw[0],
                               (double)g_ee_force_filt_raw[1],
                               (double)g_ee_force_filt_raw[2]);

        Eigen::Vector3d v_cart = EE_FORCE_TO_VEL_GAIN_M_S_PER_RAW * f_filt
                               - EE_RETURN_K_M_S_PER_M * xerr
                               - EE_CART_DAMPING * v_meas;

        /* 靠近 home 时线性减速。否则回位快到 home 附近仍有速度，低阻尼/静摩擦下容易越过再拉回。 */
        if (ee_pos_err_norm < EE_RETURN_SLOW_ZONE_M) {
            double slow = ee_pos_err_norm / EE_RETURN_SLOW_ZONE_M;
            slow = clamp_double(slow, 0.0, 1.0);
            v_cart *= slow;
        }

        double vn = v_cart.norm();
        if (vn > EE_CART_VEL_LIMIT_M_S) {
            v_cart *= (EE_CART_VEL_LIMIT_M_S / vn);
        }
        for (int k = 0; k < 3; ++k) g_ee_cmd_vel_m_s[k] = v_cart[k];

        g_ee_dq_cmd = g_ee_Jv.transpose() * A.ldlt().solve(v_cart);  /* rad/s, model joint coordinates */

        for (int j = 0; j < NUM_JOINTS; ++j) {
            uint16_t slave = JOINT_SLAVES[j];
            inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
            if (!in) return 0;

            double q_now_deg = raw_to_rviz_deg(j, in->position);
            if (!g_ee_target_valid[j]) {
                g_ee_target_rviz_deg[j] = q_now_deg;
                g_ee_target_valid[j] = 1;
            }

            double dq_model_rad_s = 0.0;
            if (g_pin_vidx[j] >= 0 && g_pin_vidx[j] < g_ee_dq_cmd.size()) {
                dq_model_rad_s = g_ee_dq_cmd[g_pin_vidx[j]];
            }
            double dq_rviz_deg = (dq_model_rad_s / PIN_Q_SIGN[j]) * 180.0 / M_PI;
            double step_deg = clamp_double(dq_rviz_deg * EC_DT_SEC,
                                           -EE_JOINT_STEP_LIMIT_DEG, EE_JOINT_STEP_LIMIT_DEG);

            /* 关键修正：积分关节目标，形成可克服静摩擦的小位置误差。
             * 原来 target = q_now + step_deg，每周期只有 1ms 小误差，KP=50 时往往推不动。
             * 现在 target 累积，但始终限制在实际位置附近，防止目标漂走。
             */
            double q_ref = g_ee_target_rviz_deg[j] + step_deg;

#if EE_JOINT_HOME_BACKUP_ENABLE
            /* 兜底回位：如果末端回中雅可比输出太小，仍用关节 home 小步拉回。
             * 这样可以先保证“松手能回到启动姿态”，再慢慢调纯末端导纳。
             */
            if (g_ee_home_joint_valid[j]) {
                double q_home_err = g_ee_home_joint_rviz_deg[j] - q_now_deg;
                double q_home_step = 0.0;
                if (fabs(q_home_err) > EE_JOINT_HOME_DEADBAND_DEG) {
                    q_home_step = clamp_double(EE_JOINT_HOME_BACKUP_GAIN * q_home_err,
                                               -EE_JOINT_HOME_BACKUP_STEP_DEG,
                                                EE_JOINT_HOME_BACKUP_STEP_DEG);
                }
                q_ref += q_home_step;
            }
#endif

#if EE_SMOOTH_HOME_RETURN_ENABLE
            /* 关键修正：真正的连续关节 home 轨迹。
             * 1) 回位误差使用 q_ref 到 q_home 的误差，而不是 q_now 到 q_home 的误差；
             *    这样参考轨迹自身是连续的，不会被实际关节的 stick-slip 反复打断。
             * 2) qdot_ref 是状态量，经过限加速度后再积分到 q_ref；
             *    因此 q_ref 和 qdot_ref 都连续。
             * 3) q_now 只用于跟随误差保护，防止 q_ref 跑得离实际关节太远。
             */
            if (g_ee_home_joint_valid[j]) {
                double q_home_err_ref = g_ee_home_joint_rviz_deg[j] - q_ref;
                double abs_err_ref = fabs(q_home_err_ref);
                double v_des = 0.0;

                if (abs_err_ref > EE_SMOOTH_RETURN_POS_DEADBAND_DEG) {
                    double vmax = EE_SMOOTH_RETURN_VMAX_DEG_S[j];
                    v_des = clamp_double(EE_SMOOTH_RETURN_K_VEL * q_home_err_ref, -vmax, vmax);
                }

                double qdot = g_ee_return_qdot_deg_s[j];
                double dv_max = EE_SMOOTH_RETURN_MAX_ACC_DEG_S2 * EC_DT_SEC;
                qdot += clamp_double(v_des - qdot, -dv_max, dv_max);

                if (abs_err_ref <= EE_SMOOTH_RETURN_POS_DEADBAND_DEG &&
                    fabs(qdot) <= EE_SMOOTH_RETURN_STOP_VEL_DEG_S) {
                    qdot = 0.0;
                    q_ref = g_ee_home_joint_rviz_deg[j];
                } else {
                    q_ref += qdot * EC_DT_SEC;
                }

                g_ee_return_qdot_deg_s[j] = qdot;

#if EE_RETURN_STALL_BOOST_ENABLE
                /* 卡滞检测：离 home 较远，参考速度想回去，但实际 0x606C 速度很小。
                 * 卡住时逐步增大 boost；运动起来后逐步衰减到 1。
                 */
                {
                    double q_home_err_now = g_ee_home_joint_rviz_deg[j] - q_now_deg;
                    double v_raw_abs = in ? fabs((double)in->velocity) : 0.0;
                    int stalled = (fabs(q_home_err_now) > EE_RETURN_STALL_ERR_DEG) &&
                                  (fabs(qdot) > EE_RETURN_STALL_QDOT_REF_DEG_S) &&
                                  (v_raw_abs < EE_RETURN_STALL_VEL_RAW);
                    double boost = g_ee_return_stall_boost[j];
                    if (stalled) {
                        boost += EE_RETURN_STALL_BOOST_RISE_PER_S * EC_DT_SEC;
                    } else {
                        boost -= EE_RETURN_STALL_BOOST_FALL_PER_S * EC_DT_SEC;
                    }
                    boost = clamp_double(boost, 1.0, EE_RETURN_STALL_BOOST_MAX);
                    g_ee_return_stall_boost[j] = boost;
                }
#endif

#if EE_CSP_VELOCITY_FF_ENABLE
                g_ee_target_velocity_raw[j] = deg_to_counts(qdot);  /* 0x60FF: deg/s -> raw/s, 驱动若支持则作为速度前馈 */
#else
                g_ee_target_velocity_raw[j] = 0;
#endif
            }
#endif

            /* 跟随误差保护：只在 q_ref 跑得离实际关节太远时才夹回来。
             * 注意这里不是每周期把 q_ref 重置成 q_now+step，而是保留连续 q_ref；
             * 只有超出 lead limit 才限幅，避免目标漂走或突然拉扯。
             */
            double lead = q_ref - q_now_deg;
            double lead_limit = EE_JOINT_TARGET_LEAD_LIMIT_DEG_J[j];
            if (lead_limit <= 0.0) lead_limit = EE_JOINT_TARGET_LEAD_LIMIT_DEG;
#if EE_RETURN_STALL_BOOST_ENABLE
            lead_limit *= clamp_double((double)g_ee_return_stall_boost[j], 1.0, EE_RETURN_STALL_BOOST_MAX);
#endif
            if (lead > lead_limit) {
                q_ref = q_now_deg + lead_limit;
                /* 不再把 qdot_ref 清零。保持目标贴在 lead 上，
                 * 给低刚度 CSP 持续位置误差，帮助克服静摩擦。
                 */
            } else if (lead < -lead_limit) {
                q_ref = q_now_deg - lead_limit;
            }

            g_ee_target_rviz_deg[j] = q_ref;
            target_raw[j] = rviz_deg_to_raw(j, q_ref);
        }
        return 1;
    } catch (const std::exception &e) {
        printf("EE admittance compute failed: %s\n", e.what());
        g_ee_home_valid = 0;
        g_ee_last_pos_valid = 0;
        g_ee_settle_cycles_left = 0;
        for (int jj = 0; jj < NUM_JOINTS; ++jj) { g_ee_target_valid[jj] = 0; g_ee_return_qdot_deg_s[jj] = 0.0;
                g_ee_target_velocity_raw[jj] = 0; }
        return 0;
    }
#else
    (void)target_raw;
#endif
    return 0;
}


static void signal_handler(int sig)
{
    (void)sig;
    signal_stop_requested = 1;
}

static void set_realtime_priority(void)
{
    struct sched_param schp;
    cpu_set_t cpuset;
    memset(&schp, 0, sizeof(schp));
    schp.sched_priority = 80;

    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        printf("警告: mlockall 失败: %s\n", strerror(errno));
    }
    if (sched_setscheduler(0, SCHED_FIFO, &schp) != 0) {
        printf("警告: 设置 SCHED_FIFO 失败: %s。可用 sudo 运行或先忽略。\n", strerror(errno));
    }

    const long cpu_count = sysconf(_SC_NPROCESSORS_ONLN);
    const int cpu = cpu_count > 2 ? 2 : 0;
    CPU_ZERO(&cpuset);
    CPU_SET(cpu, &cpuset);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpuset), &cpuset) != 0) {
        printf("警告: EtherCAT线程绑定CPU%d失败。\n", cpu);
    } else {
        printf("EtherCAT实时线程绑定CPU%d，SCHED_FIFO priority=%d。\n",
               cpu, schp.sched_priority);
    }
}

/* ===================== Pinocchio 重力补偿工具 ===================== */

static int16_t clamp_i16_from_double(double x, double abs_limit)
{
    if (abs_limit > 0.0) {
        if (x >  abs_limit) x =  abs_limit;
        if (x < -abs_limit) x = -abs_limit;
    }
    if (x >  32767.0) x =  32767.0;
    if (x < -32768.0) x = -32768.0;
    return (int16_t)llround(x);
}


static double wrap_deg_pm180(double q)
{
    while (q > 180.0) q -= 360.0;
    while (q < -180.0) q += 360.0;
    return q;
}

static int lookup_j12_deadzone_iq(double q_rviz_deg, double *b0_iq_mA, double *bc_iq_mA)
{
    double q = wrap_deg_pm180(q_rviz_deg);

    if (q <= J12_DZ_Q_DEG[0]) {
        *b0_iq_mA = J12_DZ_B0_IQ_MA[0];
        *bc_iq_mA = J12_DZ_BC_IQ_MA[0];
        return 1;
    }
    if (q >= J12_DZ_Q_DEG[J12_DEADZONE_TABLE_N - 1]) {
        *b0_iq_mA = J12_DZ_B0_IQ_MA[J12_DEADZONE_TABLE_N - 1];
        *bc_iq_mA = J12_DZ_BC_IQ_MA[J12_DEADZONE_TABLE_N - 1];
        return 1;
    }

    for (int i = 0; i < J12_DEADZONE_TABLE_N - 1; ++i) {
        double q0 = J12_DZ_Q_DEG[i];
        double q1 = J12_DZ_Q_DEG[i + 1];
        if (q >= q0 && q <= q1) {
            double u = (q - q0) / (q1 - q0);
            *b0_iq_mA = J12_DZ_B0_IQ_MA[i] + u * (J12_DZ_B0_IQ_MA[i + 1] - J12_DZ_B0_IQ_MA[i]);
            *bc_iq_mA = J12_DZ_BC_IQ_MA[i] + u * (J12_DZ_BC_IQ_MA[i + 1] - J12_DZ_BC_IQ_MA[i]);
            return 1;
        }
    }
    return 0;
}


static int lookup_j345_deadzone_iq(double q_rviz_deg, double *b0_iq_mA, double *bc_iq_mA)
{
    double q = wrap_deg_pm180(q_rviz_deg);

    if (q <= J345_DZ_Q_DEG[0]) {
        *b0_iq_mA = J345_DZ_B0_IQ_MA[0];
        *bc_iq_mA = J345_DZ_BC_IQ_MA[0];
        return 1;
    }
    if (q >= J345_DZ_Q_DEG[J345_DEADZONE_TABLE_N - 1]) {
        *b0_iq_mA = J345_DZ_B0_IQ_MA[J345_DEADZONE_TABLE_N - 1];
        *bc_iq_mA = J345_DZ_BC_IQ_MA[J345_DEADZONE_TABLE_N - 1];
        return 1;
    }

    for (int i = 0; i < J345_DEADZONE_TABLE_N - 1; ++i) {
        double q0 = J345_DZ_Q_DEG[i];
        double q1 = J345_DZ_Q_DEG[i + 1];
        if (q >= q0 && q <= q1) {
            double u = (q - q0) / (q1 - q0);
            *b0_iq_mA = J345_DZ_B0_IQ_MA[i] + u * (J345_DZ_B0_IQ_MA[i + 1] - J345_DZ_B0_IQ_MA[i]);
            *bc_iq_mA = J345_DZ_BC_IQ_MA[i] + u * (J345_DZ_BC_IQ_MA[i + 1] - J345_DZ_BC_IQ_MA[i]);
            return 1;
        }
    }
    return 0;
}


static int lookup_j67_deadzone_iq(double q_rviz_deg, double *b0_iq_mA, double *bc_iq_mA)
{
    double q = wrap_deg_pm180(q_rviz_deg);

    if (q <= J67_DZ_Q_DEG[0]) {
        *b0_iq_mA = J67_DZ_B0_IQ_MA[0];
        *bc_iq_mA = J67_DZ_BC_IQ_MA[0];
        return 1;
    }
    if (q >= J67_DZ_Q_DEG[J67_DEADZONE_TABLE_N - 1]) {
        *b0_iq_mA = J67_DZ_B0_IQ_MA[J67_DEADZONE_TABLE_N - 1];
        *bc_iq_mA = J67_DZ_BC_IQ_MA[J67_DEADZONE_TABLE_N - 1];
        return 1;
    }

    for (int i = 0; i < J67_DEADZONE_TABLE_N - 1; ++i) {
        double q0 = J67_DZ_Q_DEG[i];
        double q1 = J67_DZ_Q_DEG[i + 1];
        if (q >= q0 && q <= q1) {
            double u = (q - q0) / (q1 - q0);
            *b0_iq_mA = J67_DZ_B0_IQ_MA[i] + u * (J67_DZ_B0_IQ_MA[i + 1] - J67_DZ_B0_IQ_MA[i]);
            *bc_iq_mA = J67_DZ_BC_IQ_MA[i] + u * (J67_DZ_BC_IQ_MA[i + 1] - J67_DZ_BC_IQ_MA[i]);
            return 1;
        }
    }
    return 0;
}


/* ============================================================
 *  全关节统一软死区补偿方向与幅值
 *
 *  所有关节统一使用“速度门控 + smoothstep 平滑增益”的死区补偿逻辑：
 *    - 低速/松手：iq_dz = 0，避免持续推关节造成自激。
 *    - 拖动中：按实际速度方向补偿 ±bc。
 *      J1~J7 全部使用 tanh(v/V_SMOOTH) 作为连续方向项，避免过零硬翻转。
 *    - 中间速度段：按 smoothstep 从 0 平滑增加到 z，避免阶跃冲击。
 *
 *  注意：这里不使用 b0 偏置，只使用方向项*bc。b0 是死区中心偏置，
 *  对零力拖拽容易造成固定方向自走。
 * ============================================================ */
static inline int deadzone_use_tanh_direction_for_joint(int j)
{
    switch (local_joint_index(j)) {
#if J1_DZ_TANH_DIRECTION_ENABLE
        case 0: return 1;
#endif
#if J2_DZ_TANH_DIRECTION_ENABLE
        case 1: return 1;
#endif
#if J3_DZ_TANH_DIRECTION_ENABLE
        case 2: return 1;
#endif
#if J4_DZ_TANH_DIRECTION_ENABLE
        case 3: return 1;
#endif
#if J5_DZ_TANH_DIRECTION_ENABLE
        case 4: return 1;
#endif
#if J6_DZ_TANH_DIRECTION_ENABLE
        case 5: return 1;
#endif
#if J7_DZ_TANH_DIRECTION_ENABLE
        case 6: return 1;
#endif
        default: return 0;
    }
}

static inline double deadzone_tanh_vel_smooth_raw_for_joint(int j)
{
    switch (local_joint_index(j)) {
        case 0: return J1_DZ_VEL_SMOOTH_RAW;
        case 1: return J2_DZ_VEL_SMOOTH_RAW;
        case 2: return J3_DZ_VEL_SMOOTH_RAW;
        case 3: return J4_DZ_VEL_SMOOTH_RAW;
        case 4: return J5_DZ_VEL_SMOOTH_RAW;
        case 5: return J6_DZ_VEL_SMOOTH_RAW;
        case 6: return J7_DZ_VEL_SMOOTH_RAW;
        default: return 1.0;
    }
}

static inline double deadzone_vel_deadband_raw_for_joint(int j)
{
    switch (local_joint_index(j)) {
        case 0: return J1_DZ_VEL_DEADBAND_RAW;
        case 1: return J2_DZ_VEL_DEADBAND_RAW;
        case 2: return J3_DZ_VEL_DEADBAND_RAW;
        case 3: return J4_DZ_VEL_DEADBAND_RAW;
        case 4: return J5_DZ_VEL_DEADBAND_RAW;
        case 5: return J6_DZ_VEL_DEADBAND_RAW;
        case 6: return J7_DZ_VEL_DEADBAND_RAW;
        default: return DEADZONE_SOFT_VEL_DEADBAND_RAW;
    }
}

static inline double deadzone_vel_full_raw_for_joint(int j)
{
    switch (local_joint_index(j)) {
        case 0: return J1_DZ_VEL_FULL_RAW;
        case 1: return J2_DZ_VEL_FULL_RAW;
        case 2: return J3_DZ_VEL_FULL_RAW;
        case 3: return J4_DZ_VEL_FULL_RAW;
        case 4: return J5_DZ_VEL_FULL_RAW;
        case 5: return J6_DZ_VEL_FULL_RAW;
        case 6: return J7_DZ_VEL_FULL_RAW;
        default: return DEADZONE_SOFT_VEL_FULL_RAW;
    }
}

static double deadzone_direction_sign_for_joint(int j, const inputs_t *in,
                                                double raw_gravity,
                                                double min_abs_iq,
                                                double t_now,
                                                double *scale_out)
{
    (void)raw_gravity;
    (void)min_abs_iq;

    const double v_raw = in ? (RVIZ_SIGN[j] * (double)in->velocity) : 0.0;
    const double av = fabs(v_raw);

#if EE_RETURN_DZ_ENABLE && EE_RETURN_PRIORITIZE_REF_DZ
    /* 0) 末端回中阶段优先用“连续参考速度 qdot_ref / home 方向”决定死区方向。
     *    这是修复一顿一顿的关键：不要让实际速度过零时反复切换 ±bc。
     */
    if (g_ee_admit_enable && g_ee_home_valid && g_ee_home_joint_valid[j] && in && g_rviz_zero_valid[j]) {
        double q_now_deg = raw_to_rviz_deg(j, in->position);
        double q_err_home = g_ee_home_joint_rviz_deg[j] - q_now_deg;
        double ae = fabs(q_err_home);

        if (ae > EE_RETURN_DZ_ERR_DEADBAND_DEG) {
            double u_err = (ae - EE_RETURN_DZ_ERR_DEADBAND_DEG) /
                           (EE_RETURN_DZ_ERR_FULL_DEG - EE_RETURN_DZ_ERR_DEADBAND_DEG);
            u_err = clamp_double(u_err, 0.0, 1.0);
            double gain_err = smoothstep01(u_err);

            double qdot_ref = g_ee_return_qdot_deg_s[j];
            double dir = 0.0;
            if (fabs(qdot_ref) > EE_RETURN_DZ_MIN_QDOT_DEG_S) {
                dir = (qdot_ref > 0.0) ? +1.0 : -1.0;
            } else {
                dir = (q_err_home > 0.0) ? +1.0 : -1.0;
            }

            /* 速度越接近期望轨迹，补偿越连续；低速启动仍保留一部分，避免卡住。 */
            double speed_gain = 0.35 + 0.65 * smoothstep01(fabs(qdot_ref) / 2.0);
            double runtime_scale = g_deadzone_comp_scale_joint[j] * EE_RETURN_DZ_SCALE_J[j] * gain_err * speed_gain;
#if EE_RETURN_STALL_BOOST_ENABLE
            runtime_scale *= clamp_double((double)g_ee_return_stall_boost[j], 1.0, EE_RETURN_STALL_BOOST_MAX);
#endif
            if (scale_out) *scale_out = runtime_scale;

            if (local_joint_index(j) == 5 || local_joint_index(j) == 6) {
                g_j67_runtime_dz_scale[j] = runtime_scale;
                g_j67_drag_active[j] = 1;
                g_j67_dz_dir[j] = (dir > 0.0) ? +1 : -1;
                g_j67_last_motion_time[j] = t_now;
            }
            return dir;
        }
    }
#endif

    /* 1) 普通拖动阶段：实际已经运动起来时，用速度方向软死区。
     *
     * J5/J6/J7 使用 tanh(v/V_SMOOTH) 替代硬 sign(v)：
     *   - |v| 很大时 tanh ≈ ±1，接近原来的死区补偿；
     *   - v 过零附近 tanh 连续经过 0，避免 ±bc 瞬间翻转造成极限环；
     *   - 仍保留外层 smoothstep 速度门控，所以松手低速时补偿会自然归零。
     */
    const double vel_deadband = deadzone_vel_deadband_raw_for_joint(j);
    const double vel_full = deadzone_vel_full_raw_for_joint(j);

    if (av > vel_deadband) {
        double denom = vel_full - vel_deadband;
        if (denom < 1.0) denom = 1.0;
        double u = (av - vel_deadband) / denom;
        u = clamp_double(u, 0.0, 1.0);

        double gain = smoothstep01(u);
        double runtime_scale = g_deadzone_comp_scale_joint[j] * gain;

#if ZERO_FORCE_STARTUP_DZ_ENABLE
        /* 如果刚从“速度确认启动补偿”切入普通速度门控，给一个随速度升高而衰减的
         * startup floor，避免 av 刚超过 vel_deadband 时普通 smoothstep 从 0 开始，
         * 导致启动补偿突然掉没。到 vel_full 附近后完全交给普通速度门控。
         */
        if (g_zero_force_enable && g_zero_force_startup_vel_active[j]) {
            int startup_dir = g_zero_force_startup_vel_dir[j];
            int v_dir = (v_raw > 0.0) ? +1 : -1;
            if (startup_dir == v_dir) {
                double startup_scale = zero_force_startup_dz_scale_for_joint(j);
                double startup_floor = g_deadzone_comp_scale_joint[j] * startup_scale * (1.0 - smoothstep01(u));
                if (runtime_scale < startup_floor) runtime_scale = startup_floor;
                if (u >= 1.0) zero_force_startup_vel_state_reset(j);
            } else {
                zero_force_startup_vel_state_reset(j);
            }
        }
#endif

        if (scale_out) *scale_out = runtime_scale;

        double dir = 0.0;
        if (deadzone_use_tanh_direction_for_joint(j)) {
            double v_smooth = deadzone_tanh_vel_smooth_raw_for_joint(j);
            if (v_smooth < 1.0) v_smooth = 1.0;
            dir = tanh(v_raw / v_smooth);
        } else {
            dir = (v_raw > 0.0) ? +1.0 : -1.0;
        }

        if (local_joint_index(j) == 5 || local_joint_index(j) == 6) {
            g_j67_runtime_dz_scale[j] = runtime_scale;
            g_j67_drag_active[j] = 1;
            g_j67_dz_dir[j] = (dir > 0.0) ? +1 : -1;
            g_j67_last_motion_time[j] = t_now;
        }

        return dir;
    }

#if ZERO_FORCE_STARTUP_DZ_ENABLE
    /* 2) 关节零力导纳启动阶段：方案 1。
     * 速度还没达到普通 deadzone 速度门槛时，不再用 ext_raw/0x6077 电流残差判断方向，
     * 而是要求 0x606C 速度在同一方向连续超过 startup_vel_on 若干周期。
     */
    if (g_zero_force_enable && in) {
        double v_on = zero_force_startup_vel_on_raw_for_joint(j);
        double v_off = zero_force_startup_vel_off_raw_for_joint(j);
        if (v_on < 1.0) v_on = 1.0;
        if (v_off < 0.0) v_off = 0.0;
        if (v_off >= v_on) v_off = 0.5 * v_on;

        if (av >= v_on) {
            int dir_now = (v_raw > 0.0) ? +1 : -1;
            if (g_zero_force_startup_vel_dir[j] == dir_now) {
                int cnt = g_zero_force_startup_vel_count[j];
                if (cnt < zero_force_startup_confirm_cycles()) cnt++;
                g_zero_force_startup_vel_count[j] = cnt;
            } else {
                g_zero_force_startup_vel_dir[j] = dir_now;
                g_zero_force_startup_vel_count[j] = 1;
                g_zero_force_startup_vel_active[j] = 0;
            }

            if (g_zero_force_startup_vel_count[j] >= zero_force_startup_confirm_cycles()) {
                g_zero_force_startup_vel_active[j] = 1;
            }
        } else if (av <= v_off) {
            zero_force_startup_vel_state_reset(j);
        }
        /* v_off < |v| < v_on 时保持原 active 状态，但不继续累计确认计数，形成速度滞回。 */

        if (g_zero_force_startup_vel_active[j] && g_zero_force_startup_vel_dir[j] != 0) {
            double startup_dz_scale = zero_force_startup_dz_scale_for_joint(j);
            double runtime_scale = g_deadzone_comp_scale_joint[j] * startup_dz_scale;
            if (scale_out) *scale_out = runtime_scale;

            if (local_joint_index(j) == 5 || local_joint_index(j) == 6) {
                g_j67_runtime_dz_scale[j] = runtime_scale;
                g_j67_drag_active[j] = 1;
                g_j67_dz_dir[j] = g_zero_force_startup_vel_dir[j];
                g_j67_last_motion_time[j] = t_now;
            }

            return (g_zero_force_startup_vel_dir[j] > 0) ? +1.0 : -1.0;
        }
    } else {
        zero_force_startup_vel_state_reset(j);
    }
#endif

    zero_force_startup_vel_state_reset(j);
    if (scale_out) *scale_out = 0.0;
    if (local_joint_index(j) == 5 || local_joint_index(j) == 6) {
        g_j67_drag_active[j] = 0;
        g_j67_runtime_dz_scale[j] = 0.0;
        g_j67_boost_decay[j] = 0.0;
        g_j67_was_below_off[j] = 1;
    }
    return 0.0;
}

static double torque_nm_to_raw(int j, double tau_joint_nm)
{
    int lj = local_joint_index(j);
#if J12_USE_CALIBRATED_KT
    if (lj == 0 || lj == 1) {
        double tau = tau_joint_nm;
#if J12_KT_USE_INTERCEPT
        tau -= J12_KT_INTERCEPT_FROM_FIT_NM;
#endif
        if (fabs(J12_KT_SLOPE_NM_PER_MA) <= 1e-12) return 0.0;
        return DRIVE_TORQUE_SIGN[j] * tau / J12_KT_SLOPE_NM_PER_MA;
    }
#endif

#if J345_USE_CALIBRATED_KT
    if (lj == 2 || lj == 3 || lj == 4) {
        double tau = tau_joint_nm;
#if J345_KT_USE_INTERCEPT
        tau -= J345_KT_INTERCEPT_FROM_FIT_NM;
#endif
        if (fabs(J345_KT_SLOPE_NM_PER_MA) <= 1e-12) return 0.0;
        return DRIVE_TORQUE_SIGN[j] * tau / J345_KT_SLOPE_NM_PER_MA;
    }
#endif

#if J67_USE_CALIBRATED_KT
    if (lj == 5 || lj == 6) {
        double tau = tau_joint_nm;
#if J67_KT_USE_INTERCEPT
        tau -= J67_KT_INTERCEPT_FROM_FIT_NM;
#endif
        if (fabs(J67_KT_SLOPE_NM_PER_MA) <= 1e-12) return 0.0;
        return DRIVE_TORQUE_SIGN[j] * tau / J67_KT_SLOPE_NM_PER_MA;
    }
#endif

    const double kt  = MOTOR_KT_NM_PER_A[j];
    const double gr  = GEAR_RATIO[j];
    const double eta = GEAR_EFFICIENCY[j];
    const double denom = kt * gr * eta;
    if (denom <= 1e-12) return 0.0;

    return DRIVE_TORQUE_SIGN[j] * (tau_joint_nm / denom) * 1000.0;
}

static void zero_gravity_ff(void)
{
    for (int j = 0; j < NUM_JOINTS; j++) {
        g_tau_g_nm[j] = 0.0;
        g_torque_ff_raw[j] = 0;
        g_iq_gravity_raw[j] = 0;
        g_iq_deadzone_raw[j] = 0;
        g_iq_deadzone_lpf_raw[j] = 0.0;
    }
    for (int j = 0; j < NUM_JOINTS; j++) {
        g_dz_b0_iq_mA[j] = 0.0;
        g_dz_bc_iq_mA[j] = 0.0;
    }
    g_gravity_ff_ramp = 0.0;
}

#if USE_PINOCCHIO_GRAVITY_FF
static int init_pinocchio_gravity_model(const char *urdf_path)
{
    RT_DEBUG("\n[Pinocchio] try load URDF: %s\n", urdf_path ? urdf_path : "(null)");
    fflush(stdout);

    if (!urdf_path || access(urdf_path, R_OK) != 0) {
        printf("[Pinocchio] URDF cannot be read: %s, errno=%d, %s\n",
               urdf_path ? urdf_path : "(null)", errno, strerror(errno));
        return -3;
    }

    try {
        pinocchio::urdf::buildModel(urdf_path, g_pin_model);
        g_pin_data.reset(new pinocchio::Data(g_pin_model));
        g_pin_q = pinocchio::neutral(g_pin_model);
        g_pin_model.gravity.linear() << 0.0, 0.0, GRAVITY_LINEAR_Z;

        printf("\nPinocchio model loaded: %s\n", urdf_path);
        RT_DEBUG("  nq=%d, nv=%d, gravity=[0,0,%.3f]\n",
               (int)g_pin_model.nq, (int)g_pin_model.nv, GRAVITY_LINEAR_Z);

        for (int j = 0; j < NUM_JOINTS; j++) {
            if (!g_pin_model.existJointName(PIN_JOINT_NAMES[j])) {
                printf("Pinocchio ERROR: URDF 中找不到关节 %s\n", PIN_JOINT_NAMES[j]);
                return -1;
            }
            pinocchio::JointIndex jid = g_pin_model.getJointId(PIN_JOINT_NAMES[j]);
            g_pin_qidx[j] = g_pin_model.idx_qs[jid];
            g_pin_vidx[j] = g_pin_model.idx_vs[jid];
            RT_DEBUG("  %s %-16s qidx=%d vidx=%d zero_raw=%+d sign=%+.1f\n",
                   JOINT_LABELS[j], PIN_JOINT_NAMES[j], g_pin_qidx[j], g_pin_vidx[j],
                   g_rviz_zero_raw[j], PIN_Q_SIGN[j]);
        }

        int mapped_tihu_joints = 0;
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            g_tihu_pin_valid[j] = 0;
            if (!TIHU_PIN_JOINT_NAMES[j] || TIHU_PIN_JOINT_NAMES[j][0] == '\0') continue;
            if (!std::isfinite(TIHU_PIN_URDF_ZERO_DEG[j])) {
                printf("Pinocchio ERROR: %s configured as '%s' but urdf_zero_deg is NAN\n",
                       TIHU_LABELS[j], TIHU_PIN_JOINT_NAMES[j]);
                return -1;
            }
            /* 机械零位没标定就直接报错：宁可不启动，也不要用一个未知零位算重力。 */
            if (!g_tihu_mech_zero_valid[j].load(std::memory_order_relaxed)) {
                printf("Pinocchio ERROR: %s (%s) 机械零位未标定，无法送入重力模型\n",
                       TIHU_LABELS[j], TIHU_PIN_JOINT_NAMES[j]);
                return -1;
            }
            if (!g_pin_model.existJointName(TIHU_PIN_JOINT_NAMES[j])) {
                printf("Pinocchio ERROR: URDF 中找不到 TiHu joint %s (%s)\n",
                       TIHU_PIN_JOINT_NAMES[j], TIHU_LABELS[j]);
                return -1;
            }
            pinocchio::JointIndex jid = g_pin_model.getJointId(TIHU_PIN_JOINT_NAMES[j]);
            g_tihu_pin_qidx[j] = g_pin_model.idx_qs[jid];
            g_tihu_pin_valid[j] = 1;
            ++mapped_tihu_joints;
            /* 这条以前是 RT_DEBUG，发布版看不到。重力补偿是否随躯干修正，
             * 是开机时最该一眼确认的事，改为常规打印。 */
            printf("  重力模型映射：%s -> %-14s qidx=%d urdf_zero=%.1fdeg sign=%+.1f\n",
                   TIHU_LABELS[j], TIHU_PIN_JOINT_NAMES[j], g_tihu_pin_qidx[j],
                   (double)TIHU_PIN_URDF_ZERO_DEG[j], (double)TIHU_PIN_Q_SIGN[j]);
        }
        if (mapped_tihu_joints == 0) {
            printf("  WARNING: 未配置 TiHu->Pinocchio 映射；躯干运动时模型仍使用 URDF neutral。\n");
        }

        g_ee_joint_id = g_pin_model.getJointId(PIN_JOINT_NAMES[EE_FALLBACK_JOINT_INDEX]);
        if (g_pin_model.existFrame(EE_FRAME_NAME)) {
            g_ee_frame_id = g_pin_model.getFrameId(EE_FRAME_NAME);
            g_ee_use_frame = 1;
            RT_DEBUG("  EE frame: %s frame_id=%d\n", EE_FRAME_NAME, (int)g_ee_frame_id);
        } else {
            g_ee_use_frame = 0;
            printf("  EE frame: %s not found, fallback to J7 joint origin (%s).\n",
                   EE_FRAME_NAME, PIN_JOINT_NAMES[EE_FALLBACK_JOINT_INDEX]);
        }
        g_ee_J6.resize(6, g_pin_model.nv);
        g_ee_Jv.resize(3, g_pin_model.nv);
        g_ee_tau_ext.resize(g_pin_model.nv);
        g_ee_dq_cmd.resize(g_pin_model.nv);
        g_ee_ready = 1;

        g_pin_ready = 1;
        return 0;
    } catch (const std::exception &e) {
        printf("Pinocchio buildModelFromUrdf failed: %s\n", e.what());
        return -2;
    }
}
#endif

#ifdef ARM_CSP_ALL_SWITCH_PROBE
static inline double arm_csp_ref_ff_target(int j)
{
    return g_arm_csp_ref_ff_custom[j].load(std::memory_order_acquire)
        ? g_arm_csp_ref_ff_permille[j].load(std::memory_order_acquire) / 1000.0
        : g_deadzone_comp_scale_joint[j] * EE_RETURN_DZ_SCALE_J[j];
}
#endif

static void update_gravity_ff_from_actual(double t_now)
{
#if USE_PINOCCHIO_GRAVITY_FF
    if (!g_gravity_ff_enable || !g_pin_ready) {
        zero_gravity_ff();
        return;
    }

    double ramp = smoothstep01((t_now - g_gravity_t0_sec) / GRAVITY_FF_RAMP_SEC);
    if (ramp < 0.0) ramp = 0.0;
    if (ramp > 1.0) ramp = 1.0;
    g_gravity_ff_ramp = ramp;

    try {
        g_pin_q = pinocchio::neutral(g_pin_model);

        for (int j = 0; j < NUM_JOINTS; j++) {
            uint16_t slave = JOINT_SLAVES[j];
            inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
            if (!in || !g_rviz_zero_valid[j]) {
                g_pin_q[g_pin_qidx[j]] = 0.0;
                continue;
            }
            double q_rviz_deg = raw_to_rviz_deg(j, in->position);
            g_pin_q[g_pin_qidx[j]] = PIN_Q_SIGN[j] * deg_to_rad(q_rviz_deg);
        }
        if (!fill_tihu_pin_q_from_actual()) {
            zero_gravity_ff();
            return;
        }

        const Eigen::VectorXd &tau = pinocchio::computeGeneralizedGravity(g_pin_model, *g_pin_data, g_pin_q);


        for (int j = 0; j < NUM_JOINTS; j++) {
            uint16_t slave = JOINT_SLAVES[j];
            inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
            double q_rviz_deg = (in && g_rviz_zero_valid[j]) ? raw_to_rviz_deg(j, in->position) : 0.0;
            const double robot_tau_nm = tau[g_pin_vidx[j]];
            /* 只读诊断用：控制路径不读它。躯干弯曲时要能把“模型算出来的重力”
             * 和“驱动器实测力矩”并排比对，才能确认俯仰符号没有接反。 */
            g_gravity_tau_nm[j] = robot_tau_nm;
            double commanded_tau_nm = robot_tau_nm * g_gravity_ff_scale_joint[j];

            double raw_gravity = torque_nm_to_raw(j, commanded_tau_nm * ramp);
            double raw_deadzone = 0.0;

            if (g_deadzone_comp_enable && ((GRAVITY_APPLY_MASK >> j) & 0x01)) {
                double b0 = 0.0, bc = 0.0;
                int dz_ok = 0;
                double min_abs_iq = 0.0;
                double max_comp_iq = 0.0;

                int lj = local_joint_index(j);
                if (lj == 0 || lj == 1) {
                    dz_ok = lookup_j12_deadzone_iq(q_rviz_deg, &b0, &bc);
                    min_abs_iq = J12_DEADZONE_MIN_ABS_IQ_MA;
                } else if (lj == 2 || lj == 3 || lj == 4) {
                    dz_ok = lookup_j345_deadzone_iq(q_rviz_deg, &b0, &bc);
                    min_abs_iq = J345_DEADZONE_MIN_ABS_IQ_MA;
                } else if (lj == 5 || lj == 6) {
                    dz_ok = lookup_j67_deadzone_iq(q_rviz_deg, &b0, &bc);
                    min_abs_iq = J67_DEADZONE_MIN_ABS_IQ_MA;
                }

                if (dz_ok) {
                    g_dz_b0_iq_mA[j] = b0;

                    /* J1~J7 全部使用独立实测死区半宽覆盖值。
                     * 原位置相关查表值仍保留在 lookup 中，可作为后续恢复/对比依据；
                     * 实际用于前馈的是 DEADZONE_BC_OVERRIDE_MA_J[j]。
                     */
                    if (DEADZONE_BC_OVERRIDE_MA_J[j] > 0.0) {
                        bc = DEADZONE_BC_OVERRIDE_MA_J[j];
                    }
                    g_dz_bc_iq_mA[j] = bc;
                    max_comp_iq = DEADZONE_MAX_COMP_MA_J[j];

                    double dz_scale_used = g_deadzone_comp_scale_joint[j];
                    double sgn = deadzone_direction_sign_for_joint(j, in, raw_gravity, min_abs_iq, t_now, &dz_scale_used);
                    if (sgn != 0.0 && dz_scale_used > 0.0) {
#if DEADZONE_SOFT_USE_B0
                        raw_deadzone = DEADZONE_TORQUE_SIGN[j] * dz_scale_used * ramp * (b0 + sgn * bc);
#else
                        /* 全关节统一软补偿默认不使用 b0，只用速度方向相关的 ±bc。 */
                        raw_deadzone = DEADZONE_TORQUE_SIGN[j] * dz_scale_used * ramp * sgn * bc;
#endif
                        if (raw_deadzone >  max_comp_iq) raw_deadzone =  max_comp_iq;
                        if (raw_deadzone < -max_comp_iq) raw_deadzone = -max_comp_iq;
                    }
                }
            }

#ifdef ARM_CSP_ALL_SWITCH_PROBE
            /* The drag ±bc term is gated on measured 0x606C velocity. Under
             * the drive's CSP loop it switches on when the joint breaks away
             * and off when it sticks, feeding a stick-slip limit cycle
             * (capture 2026-09-17: cmd steady 2 deg/s, q 0↔5 deg/s). In drive
             * position mode it is crossfaded to the same ±bc driven by the
             * continuous profile velocity, at the EE-return magnitude. It
             * returns to drag behaviour only once every Kp is verified 0. */
            {
                static double csp_dz_mix[NUM_JOINTS] = {}; /* 0 drag, 1 CSP */
                static double csp_ff_frac[NUM_JOINTS] = {};
                static bool csp_ff_frac_init = false;
                if (!csp_ff_frac_init) {
                    for (int k = 0; k < NUM_JOINTS; ++k) csp_ff_frac[k] = arm_csp_ref_ff_target(k);
                    csp_ff_frac_init = true;
                }
                csp_ff_frac[j] += clamp_double(arm_csp_ref_ff_target(j) - csp_ff_frac[j],
                                               -ARM_CSP_REF_FF_SLEW_PER_CYCLE,
                                               ARM_CSP_REF_FF_SLEW_PER_CYCLE);
                const double want = (g_arm_csp_quiesce_cycles > 0 ||
                                     !g_arm_csp_all_zero_rt) ? 1.0 : 0.0;
                csp_dz_mix[j] += clamp_double(want - csp_dz_mix[j],
                                              -ARM_CSP_DZ_FADE_PER_CYCLE,
                                              ARM_CSP_DZ_FADE_PER_CYCLE);
                double raw_ref_dz = 0.0;
                if (DEADZONE_BC_OVERRIDE_MA_J[j] > 0.0 &&
                    ((GRAVITY_APPLY_MASK >> j) & 0x01)) {
                    const double dir = tanh(g_arm_csp_ref_vel_deg_s[j] /
                                            ARM_CSP_REF_DZ_VSMOOTH_DEG_S);
                    raw_ref_dz = DEADZONE_TORQUE_SIGN[j] * csp_ff_frac[j] * ramp * dir *
                                 DEADZONE_BC_OVERRIDE_MA_J[j];
                    raw_ref_dz = clamp_double(raw_ref_dz, -DEADZONE_MAX_COMP_MA_J[j],
                                              DEADZONE_MAX_COMP_MA_J[j]);
                }
                raw_deadzone = (1.0 - csp_dz_mix[j]) * raw_deadzone +
                               csp_dz_mix[j] * raw_ref_dz;
            }
#endif

            /* 回位阶段死区补偿低通，避免 ±bc 门控突然变化造成 stick-slip 顿挫。 */
            if (g_ee_admit_enable && g_ee_home_valid) {
                double a_dz = clamp_double(EE_RETURN_DZ_LPF_ALPHA, 0.0, 0.999);
                g_iq_deadzone_lpf_raw[j] = a_dz * g_iq_deadzone_lpf_raw[j] + (1.0 - a_dz) * raw_deadzone;
                raw_deadzone = g_iq_deadzone_lpf_raw[j];
            } else {
                g_iq_deadzone_lpf_raw[j] = raw_deadzone;
            }

            double raw = raw_gravity + raw_deadzone;
            if (((GRAVITY_APPLY_MASK >> j) & 0x01) == 0) raw = 0.0;

            /* Preserve the legacy status meaning: unscaled model gravity. */
            g_tau_g_nm[j] = robot_tau_nm;
            g_iq_gravity_raw[j] = clamp_i16_from_double(raw_gravity, 32767.0);
            g_iq_deadzone_raw[j] = clamp_i16_from_double(raw_deadzone, 32767.0);
            g_torque_ff_raw[j] = clamp_i16_from_double(raw, GRAVITY_FF_MAX_RAW_ABS);
        }
    } catch (const std::exception &e) {
        printf("Pinocchio gravity compute failed: %s\n", e.what());
        zero_gravity_ff();
    }
#else
    (void)t_now;
    zero_gravity_ff();
#endif
}

/* ===================== CIA402 ===================== */
static int cia402_is_operation_enabled(uint16_t sw)
{
    return ((sw & 0x006F) == 0x0027);
}

static uint16_t cia402_next_controlword(uint16_t sw)
{
    if (sw & 0x0008) return 0x0080;

    switch (sw & 0x006F) {
        case 0x0000: return 0x0000;
        case 0x0040: return 0x0006;
        case 0x0021: return 0x0007;
        case 0x0023: return 0x000F;
        case 0x0027: return 0x000F;
        default:     return 0x0006;
    }
}

static const char *cia402_state_name(uint16_t sw)
{
    if ((sw & 0x004F) == 0x0008) return "Fault";
    if ((sw & 0x004F) == 0x000F) return "Fault reaction";

    switch (sw & 0x006F) {
        case 0x0000: return "Not ready";
        case 0x0040: return "Switch on disabled";
        case 0x0021: return "Ready to switch on";
        case 0x0023: return "Switched on";
        case 0x0027: return "Operation enabled";
        case 0x0007: return "Quick stop active";
        default:     return "Unknown";
    }
}


/* ===================== SDO / KP-KD / 故障码 ===================== */
static int write_single_sdo_i16(uint16_t slave, uint16_t index, uint8_t subidx, int16_t value)
{
    int size = sizeof(int16_t);
    int ret = ec_SDOwrite(slave, index, subidx, FALSE, size, &value, EC_TIMEOUTRXM);
    if (ret <= 0) {
        printf("Slave %u SDOwrite failed: 0x%04X:%02X = %d\n", slave, index, subidx, value);
        return -1;
    }
    return 0;
}

static int read_single_sdo_i16(uint16_t slave, uint16_t index, uint8_t subidx, int16_t *value)
{
    int size = sizeof(int16_t);
    int ret = ec_SDOread(slave, index, subidx, FALSE, &size, value, EC_TIMEOUTRXM);
    if (ret <= 0) {
        printf("Slave %u SDOread failed: 0x%04X:%02X\n", slave, index, subidx);
        return -1;
    }
    return 0;
}

static int read_sdo_u16(uint16_t slave, uint16_t index, uint8_t subidx, uint16_t *value)
{
    int size = sizeof(uint16_t);
    int ret = ec_SDOread(slave, index, subidx, FALSE, &size, value, EC_TIMEOUTRXM);
    if (ret <= 0) return -1;
    return 0;
}

static int read_sdo_u8(uint16_t slave, uint16_t index, uint8_t subidx,
                       uint8_t *value)
{
    int size = sizeof(*value);
    const int ret = ec_SDOread(slave, index, subidx, FALSE, &size, value,
                               EC_TIMEOUTRXM);
    return ret > 0 && size == (int)sizeof(*value) ? 0 : -1;
}

static int read_sdo_i32(uint16_t slave, uint16_t index, uint8_t subidx,
                        int32_t *value)
{
    int size = sizeof(*value);
    const int ret = ec_SDOread(slave, index, subidx, FALSE, &size, value,
                               EC_TIMEOUTRXM);
    return ret > 0 && size == (int)sizeof(*value) ? 0 : -1;
}

#define ARM_EEPROM_VENDOR_ID    0xE00004D8U
#define ARM_EEPROM_PRODUCT_CODE 0x00009252U

static void drain_discovery_sdo_errors(void)
{
    ec_errort error;
    while (ec_poperror(&error)) {}
}

static int discovery_sdo_read_exact(uint16_t slave, uint16_t index, uint8_t subidx,
                                    void *value, int expected_size)
{
    drain_discovery_sdo_errors();
    int size = expected_size;
    const int ret = ec_SDOread(slave, index, subidx, FALSE,
                               &size, value, EC_TIMEOUTRXM);
    drain_discovery_sdo_errors();
    return ret > 0 && size == expected_size;
}

static int is_verified_arm_servo(uint16_t slave)
{
    if (ec_slave[slave].eep_man != ARM_EEPROM_VENDOR_ID ||
        ec_slave[slave].eep_id != ARM_EEPROM_PRODUCT_CODE) {
        return 0;
    }

    uint16_t statusword = 0;
    int32_t position = 0;
    int16_t kp = 0;
    int16_t kd = 0;
    return discovery_sdo_read_exact(slave, 0x6041, 0x00,
                                    &statusword, sizeof(statusword)) &&
           discovery_sdo_read_exact(slave, 0x6064, 0x00,
                                    &position, sizeof(position)) &&
           discovery_sdo_read_exact(slave, 0x60FB, 0x01,
                                    &kp, sizeof(kp)) &&
           discovery_sdo_read_exact(slave, 0x60FB, 0x02,
                                    &kd, sizeof(kd));
}

static int is_verified_tihu_servo(uint16_t slave)
{
    uint16_t statusword = 0;
    float position = 0.0f;
    float kp = 0.0f;
    uint8_t field_count = 0;

    if (!discovery_sdo_read_exact(slave, 0x6041, 0x00,
                                  &statusword, sizeof(statusword)) ||
        !discovery_sdo_read_exact(slave, 0x2010, 0x00,
                                  &position, sizeof(position))) {
        return 0;
    }

    const int has_count = discovery_sdo_read_exact(slave, 0x200F, 0x00,
                                                    &field_count, sizeof(field_count));
    const int has_kp = discovery_sdo_read_exact(slave, 0x200F, 0x01,
                                                 &kp, sizeof(kp));
    return has_count || has_kp;
}

static int is_verified_dexhand(uint16_t slave)
{
    if (ec_slave[slave].eep_man != DEXHAND_VENDOR_ID ||
        ec_slave[slave].eep_id != DEXHAND_PRODUCT_CODE) {
        return 0;
    }

    /* This dedicated build has a separately enforced 23-node topology:
     * S9/S17 are the leaves after the seven arm joints on X2/X3.  The hand
     * firmware can leave 0x1C12/0x1C13 mailbox uploads unavailable after a
     * previous bus shutdown even though its ESC, CoE mailbox and fixed PDO
     * image are healthy.  Avoid fragile SDO probes during classification;
     * pin_dexhand_factory_pdo_layout_for_soem() later verifies 0x1601/0x1A00
     * when readable, pins 104B/176B, and the mapped-size/feedback checks still
     * run before any hand command can be enabled. */
    if (slave != 9U && slave != 17U) return 0;
    return strcmp(ec_slave[slave].name, "Microchip PIC32 Slaves") == 0 &&
           ec_slave[slave].CoEdetails != 0U &&
           ec_slave[slave].mbx_l > 0U && ec_slave[slave].mbx_rl > 0U;
}

static int name_is_cu1128(const char *name)
{
    return name && strstr(name, "CU1128") != NULL;
}

/* Return the first slave on this branch below the nearest CU1128 ancestor. */
static uint16_t cu1128_branch_root(uint16_t slave)
{
    uint16_t child = slave;
    uint16_t parent = ec_slave[child].parent;
    int guard = 0;
    while (parent > 0 && parent <= ec_slavecount && guard++ <= ec_slavecount) {
        if (name_is_cu1128(ec_slave[parent].name)) return child;
        if (ec_slave[parent].parent == parent) break;
        child = parent;
        parent = ec_slave[parent].parent;
    }
    return 0;
}

static int same_cu1128_branch(const uint16_t *slaves, int begin, int end,
                              uint16_t expected_root)
{
    for (int i = begin; i < end; ++i) {
        if (cu1128_branch_root(slaves[i]) != expected_root) return 0;
    }
    return 1;
}

static int discover_x2_x3_x4_servos(void)
{
    uint16_t arm_candidates[NUM_JOINTS] = {0};
    uint16_t tihu_candidates[NUM_TIHU_JOINTS] = {0};
    uint16_t hand_candidates[NUM_DEXHANDS] = {0};
    int arm_count = 0;
    int tihu_count = 0;
    int hand_count = 0;

    printf("PRE-OP 自动识别 X2/X3/X4 伺服（只读 SDO）...\n");
    for (int slave = 1; slave <= ec_slavecount; ++slave) {
        /* DexHand and the self-developed arm servos deliberately share the
         * same EEPROM vendor/product/revision identity.  Classify the two
         * dedicated hand leaves before probing any arm-only object; an SDO
         * abort from 0x6041 can poison their following mailbox requests. */
        if (is_verified_dexhand((uint16_t)slave)) {
            if (hand_count < NUM_DEXHANDS) {
                hand_candidates[hand_count] = (uint16_t)slave;
            }
            ++hand_count;
        } else
        if (is_verified_arm_servo((uint16_t)slave)) {
            if (arm_count < NUM_JOINTS) arm_candidates[arm_count] = (uint16_t)slave;
            ++arm_count;
        } else if (is_verified_tihu_servo((uint16_t)slave)) {
            if (tihu_count < NUM_TIHU_JOINTS) tihu_candidates[tihu_count] = (uint16_t)slave;
            ++tihu_count;
        }
    }

    if (arm_count != NUM_JOINTS || tihu_count != NUM_TIHU_JOINTS ||
        hand_count != NUM_DEXHANDS) {
        printf("自动识别失败: 自研关节=%d（期望%d），TiHu=%d（期望%d），"
               "DexHand=%d（期望%d）。禁止使能。\n",
               arm_count, NUM_JOINTS, tihu_count, NUM_TIHU_JOINTS,
               hand_count, NUM_DEXHANDS);
        return -1;
    }

    const uint16_t left_root = cu1128_branch_root(arm_candidates[0]);
    const uint16_t right_root = cu1128_branch_root(arm_candidates[JOINTS_PER_ARM]);
    const uint16_t tihu_root = cu1128_branch_root(tihu_candidates[0]);
    if (left_root == 0 || right_root == 0 || tihu_root == 0 ||
        left_root == right_root || left_root == tihu_root || right_root == tihu_root ||
        !same_cu1128_branch(arm_candidates, 0, JOINTS_PER_ARM, left_root) ||
        !same_cu1128_branch(arm_candidates, JOINTS_PER_ARM, NUM_JOINTS, right_root) ||
        !same_cu1128_branch(tihu_candidates, 0, NUM_TIHU_JOINTS, tihu_root)) {
        printf("CU1128 分支校验失败：必须是 X2=7个左臂、X3=7个右臂、X4=4个TiHu。禁止使能。\n");
        return -1;
    }

    int left_hand = -1;
    int right_hand = -1;
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const uint16_t root = cu1128_branch_root(hand_candidates[h]);
        if (root == left_root && left_hand < 0) left_hand = h;
        else if (root == right_root && right_hand < 0) right_hand = h;
        else {
            printf("DexHand 分支校验失败：每条手臂分支必须恰好有一只手，"
                   "发现 S%u 的分支根为 S%u。禁止使能。\n",
                   hand_candidates[h], root);
            return -1;
        }
    }
    if (left_hand < 0 || right_hand < 0) {
        printf("DexHand 分支校验失败：X2/X3 各需要一只手。禁止使能。\n");
        return -1;
    }

    for (int j = 0; j < NUM_JOINTS; ++j) JOINT_SLAVES[j] = arm_candidates[j];
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) TIHU_SLAVES[j] = tihu_candidates[j];
    DEXHAND_SLAVES[0] = hand_candidates[left_hand];
    DEXHAND_SLAVES[1] = hand_candidates[right_hand];

    printf("自动绑定完成（CU1128 分支根节点: X2=S%u, X3=S%u, X4=S%u）\n",
           left_root, right_root, tihu_root);
    RT_DEBUG("  X2 左臂:");
    for (int j = 0; j < JOINTS_PER_ARM; ++j) RT_DEBUG(" %s=S%u", JOINT_LABELS[j], JOINT_SLAVES[j]);
    RT_DEBUG(" LeftHand=S%u", DEXHAND_SLAVES[0]);
    RT_DEBUG("\n  X3 右臂:");
    for (int j = JOINTS_PER_ARM; j < NUM_JOINTS; ++j) RT_DEBUG(" %s=S%u", JOINT_LABELS[j], JOINT_SLAVES[j]);
    RT_DEBUG(" RightHand=S%u", DEXHAND_SLAVES[1]);
    RT_DEBUG("\n  X4 TiHu:");
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) RT_DEBUG(" %s=S%u", TIHU_LABELS[j], TIHU_SLAVES[j]);
    RT_DEBUG("\n");
    return 0;
}

#define TIHU_EEPROM_VENDOR_ID    0x00522227U
#define TIHU_EEPROM_PRODUCT_CODE 0x00009253U

static int verify_dedicated_x2_x3_x4_topology(void)
{
    if (ec_slavecount != DEDICATED_TOTAL_SLAVES ||
        !name_is_cu1128(ec_slave[1].name) ||
        !name_is_cu1128(ec_slave[18].name) ||
        !name_is_cu1128(ec_slave[23].name)) {
        printf("专用拓扑错误：期望%d从站且CU1128节点位于S1/S18/S23。\n",
               DEDICATED_TOTAL_SLAVES);
        return -1;
    }
    for (int j = 0; j < NUM_JOINTS; ++j) {
        const uint16_t expected = (uint16_t)(j < JOINTS_PER_ARM ? j + 2 : j + 3);
        if (JOINT_SLAVES[j] != expected ||
            ec_slave[expected].eep_man != ARM_EEPROM_VENDOR_ID ||
            ec_slave[expected].eep_id != ARM_EEPROM_PRODUCT_CODE) {
            printf("专用拓扑错误：%s=S%u，期望S%u自研关节。\n",
                   JOINT_LABELS[j], JOINT_SLAVES[j], expected);
            return -1;
        }
    }
    const uint16_t expected_hands[NUM_DEXHANDS] = {9, 17};
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const uint16_t expected = expected_hands[h];
        if (DEXHAND_SLAVES[h] != expected || !is_verified_dexhand(expected)) {
            printf("专用拓扑错误：%s=S%u，期望S%u DexHand Pro。\n",
                   DEXHAND_LABELS[h], DEXHAND_SLAVES[h], expected);
            return -1;
        }
    }
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        const uint16_t expected = (uint16_t)(j + 19);
        if (TIHU_SLAVES[j] != expected ||
            ec_slave[expected].eep_man != TIHU_EEPROM_VENDOR_ID ||
            ec_slave[expected].eep_id != TIHU_EEPROM_PRODUCT_CODE) {
            printf("专用拓扑错误：%s=S%u，期望S%u TiHu。\n",
                   TIHU_LABELS[j], TIHU_SLAVES[j], expected);
            return -1;
        }
    }
    printf("专用拓扑严格校验通过：X2=L1~L7(S2~S8)+左手S9，"
           "X3=R1~R7(S10~S16)+右手S17，X4=T1~T4(S19~S22)。\n");
    return 0;
}

static int set_kp_kd_value(uint16_t slave, kp_kd_type_t kp_value, kp_kd_type_t kd_value)
{
    kp_kd_type_t kp_rb = 0x7FFF;
    kp_kd_type_t kd_rb = 0x7FFF;

    if (write_single_sdo_i16(slave, KP_INDEX, KP_SUBINDEX, kp_value) != 0) return -1;
    if (write_single_sdo_i16(slave, KD_INDEX, KD_SUBINDEX, kd_value) != 0) return -2;

    osal_usleep(20000);

    if (read_single_sdo_i16(slave, KP_INDEX, KP_SUBINDEX, &kp_rb) != 0) return -3;
    if (read_single_sdo_i16(slave, KD_INDEX, KD_SUBINDEX, &kd_rb) != 0) return -4;

    if (kp_rb != kp_value || kd_rb != kd_value) {
        printf("Slave %u KP/KD 回读不匹配: expect %d/%d, actual %d/%d\n",
               slave, kp_value, kd_value, kp_rb, kd_rb);
        return -5;
    }
    return 0;
}

static int configure_custom_kp_kd(void)
{
    RT_DEBUG("设置 CSP KP/KD: 每臂局部J1~J7拖拽=%d/%d,%d/%d,%d/%d,%d/%d,%d/%d,%d/%d,%d/%d，索引 0x60FB:01/02 ...\n",
           J1_DRAG_KP, J1_DRAG_KD, J2_DRAG_KP, J2_DRAG_KD, J3_DRAG_KP, J3_DRAG_KD,
           J4_DRAG_KP, J4_DRAG_KD, J5_DRAG_KP, J5_DRAG_KD, J6_DRAG_KP, J6_DRAG_KD,
           J7_DRAG_KP, J7_DRAG_KD);

    for (int j = 0; j < NUM_JOINTS; j++) {
        uint16_t slave = JOINT_SLAVES[j];
        kp_kd_type_t kp = 0;
        kp_kd_type_t kd = 0;

        if (joint_is_drag_mode(j)) {
            kp = drag_kp_for_joint(j);
            kd = drag_kd_for_joint(j);
        } else if (HOLD_JOINT_ENABLE[j]) {
            kp = (kp_kd_type_t)HOLD_JOINT_KP;
            kd = (kp_kd_type_t)HOLD_JOINT_KD;
        } else {
            kp = (kp_kd_type_t)FREE_JOINT_KP;
            kd = (kp_kd_type_t)FREE_JOINT_KD;
        }

        if (set_kp_kd_value(slave, kp, kd) != 0) {
            printf("%s / Slave %u 设置 KP/KD 失败，退出。\n", JOINT_LABELS[j], slave);
            return -1;
        }
        RT_DEBUG("  %s / Slave %u: KP/KD = %d/%d OK\n", JOINT_LABELS[j], slave, kp, kd);
    }
    return 0;
}

static void print_fault_codes_once(void)
{
    printf("\n停机后SDO只读诊断（实时PDO线程已停止）：\n");
    for (int j = 0; j < NUM_JOINTS; j++) {
        uint16_t slave = JOINT_SLAVES[j];
        inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
        if (!in) continue;
        uint16_t err = 0;
        int ok = read_sdo_u16(slave, 0x603F, 0x00, &err);
        printf("  %s/S%u sw=0x%04X %-18s 0x603F=%s0x%04X\n",
               JOINT_LABELS[j], slave, in->statusword, cia402_state_name(in->statusword),
               ok == 0 ? "" : "READ_FAIL/", err);
    }
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        uint16_t slave = TIHU_SLAVES[j];
        tihu_inputs_t *in = (tihu_inputs_t *)ec_slave[slave].inputs;
        if (!in) continue;
        uint8_t error_register = 0;
        uint16_t err = 0;
        int32_t sdo_position = 0;
        int32_t motor_single = 0;
        int32_t motor_multi = 0;
        int32_t reducer_single = 0;
        int32_t reducer_multi = 0;
        const int error_register_ok =
            read_sdo_u8(slave, 0x1001, 0x00, &error_register) == 0;
        const int error_code_ok =
            read_sdo_u16(slave, 0x603F, 0x00, &err) == 0;
        const int position_ok =
            read_sdo_i32(slave, 0x6064, 0x00, &sdo_position) == 0;
        const int motor_single_ok =
            read_sdo_i32(slave, 0x200D, 0x01, &motor_single) == 0;
        const int motor_multi_ok =
            read_sdo_i32(slave, 0x200D, 0x02, &motor_multi) == 0;
        const int reducer_single_ok =
            read_sdo_i32(slave, 0x200D, 0x03, &reducer_single) == 0;
        const int reducer_multi_ok =
            read_sdo_i32(slave, 0x200D, 0x04, &reducer_multi) == 0;
        const int32_t pdo_position = in->position;
        printf("  %s/S%u sw=0x%04X %-18s PDO6064=%+d 0x1001=",
               TIHU_LABELS[j], slave, in->statusword, cia402_state_name(in->statusword),
               pdo_position);
        if (error_register_ok) printf("0x%02X", error_register);
        else printf("READ_FAIL");
        printf(" 0x603F=");
        if (error_code_ok) printf("0x%04X", err);
        else printf("READ_FAIL");
        printf(" SDO6064=");
        if (position_ok) printf("%+d", sdo_position);
        else printf("READ_FAIL");
        printf("\n      0x200D motor_single=");
        if (motor_single_ok) printf("%+d", motor_single);
        else printf("READ_FAIL");
        printf(" motor_multi=");
        if (motor_multi_ok) printf("%+d", motor_multi);
        else printf("READ_FAIL");
        printf(" reducer_single=");
        if (reducer_single_ok) printf("%+d", reducer_single);
        else printf("READ_FAIL");
        printf(" reducer_multi=");
        if (reducer_multi_ok) printf("%+d", reducer_multi);
        else printf("READ_FAIL");
        printf("\n");
    }
    printf("  判读：0x1001 bit7或0x603F=0x7300才是官方定义的编码器报警；"
           "若四轴在停止PDO后同时为0x1001=0x11/0x603F=0x7500，"
           "属于退出OP引起的共同通信报警，不是单轴编码器证据。\n");
}

/* TiHu C1 PT firmware uses bit 4 as its final enable/new-command gate.  Its
 * proven examples finish with 0x001F, so do not reuse the arm-only 0x000F
 * terminal state here. */
static uint16_t tihu_next_controlword(uint16_t sw)
{
    if (sw & 0x0008) return 0x0086;

    switch (sw & 0x006F) {
        case 0x0000: return 0x0000;
        case 0x0040: return 0x0006;
        case 0x0021: return 0x0007;
        case 0x0023: return 0x001F;
        case 0x0027: return 0x001F;
        default:     return 0x0006;
    }
}

static int sdo_write_u8(uint16_t slave, uint16_t index, uint8_t subidx, uint8_t value)
{
    return ec_SDOwrite(slave, index, subidx, FALSE, sizeof(value), &value, EC_TIMEOUTRXM) > 0 ? 0 : -1;
}

static int sdo_write_u16(uint16_t slave, uint16_t index, uint8_t subidx, uint16_t value)
{
    return ec_SDOwrite(slave, index, subidx, FALSE, sizeof(value), &value, EC_TIMEOUTRXM) > 0 ? 0 : -1;
}

static int sdo_write_u32(uint16_t slave, uint16_t index, uint8_t subidx, uint32_t value)
{
    return ec_SDOwrite(slave, index, subidx, FALSE, sizeof(value), &value, EC_TIMEOUTRXM) > 0 ? 0 : -1;
}

static int sdo_write_i8(uint16_t slave, uint16_t index, uint8_t subidx, int8_t value)
{
    return ec_SDOwrite(slave, index, subidx, FALSE, sizeof(value), &value, EC_TIMEOUTRXM) > 0 ? 0 : -1;
}

static int sdo_write_i16(uint16_t slave, uint16_t index, uint8_t subidx, int16_t value)
{
    return ec_SDOwrite(slave, index, subidx, FALSE, sizeof(value), &value, EC_TIMEOUTRXM) > 0 ? 0 : -1;
}

static int sdo_read_i8(uint16_t slave, uint16_t index, uint8_t subidx, int8_t *value)
{
    int size = (int)sizeof(*value);
    return ec_SDOread(slave, index, subidx, FALSE, &size, value, EC_TIMEOUTRXM) > 0 &&
           size == (int)sizeof(*value) ? 0 : -1;
}

/* The dedicated position-hold build deliberately leaves the TiHu default CSP
 * PDO mapping untouched, exactly as csp_shareMm.c/csp_trajYaml.c do.  Some
 * TiHu firmware accepts writes to 0x1600/0x1A00 but then refuses SAFE-OP->OP
 * without reporting an AL error.  The legacy PT build still needs a remap. */
static int configure_tihu_pdo(uint16_t slave)
{
    /* Default PDO is checked after ec_config_map through its exact 14B/14B
     * process-image size.  Do not touch 0x1600, 0x1A00, 0x1C12 or 0x1C13. */

    /* csp_test.c does not write 0x6060 or the cascaded-loop PID through SDO
     * in PRE-OP.  Mode 8 is carried in every cyclic RxPDO only after the
     * EtherCAT state machine has reached OP.  Keep this path byte-for-byte
     * compatible with that commissioning assumption. */
    (void)slave;
    return 0;
}

static int sdo_read_i16(uint16_t slave, uint16_t index, uint8_t subidx,
                        int16_t *value)
{
    int size = (int)sizeof(*value);
    return ec_SDOread(slave, index, subidx, FALSE, &size, value,
                      EC_TIMEOUTRXM) > 0 &&
           size == (int)sizeof(*value) ? 0 : -1;
}

static void drain_tihu_diagnostic_sdo_errors(void)
{
    ec_errort error;
    while (ec_poperror(&error)) {}
}

static int sdo_diagnostic_read_exact(uint16_t slave, uint16_t index,
                                     uint8_t subidx, void *value,
                                     int expected_size)
{
    drain_tihu_diagnostic_sdo_errors();
    int size = expected_size;
    const int ret = ec_SDOread(slave, index, subidx, FALSE, &size, value,
                               EC_TIMEOUTRXM);
    if (ret <= 0 || size != expected_size) {
        drain_tihu_diagnostic_sdo_errors();
        return -1;
    }
    return 0;
}

static int sdo_diagnostic_read_string(uint16_t slave, uint16_t index,
                                      uint8_t subidx, char *value,
                                      size_t capacity)
{
    if (!value || capacity < 2) return -1;
    memset(value, 0, capacity);
    drain_tihu_diagnostic_sdo_errors();
    int size = (int)capacity - 1;
    const int ret = ec_SDOread(slave, index, subidx, FALSE, &size, value,
                               EC_TIMEOUTRXM);
    if (ret <= 0 || size <= 0) {
        drain_tihu_diagnostic_sdo_errors();
        value[0] = '\0';
        return -1;
    }
    if ((size_t)size >= capacity) size = (int)capacity - 1;
    value[size] = '\0';
    for (int k = 0; k < size && value[k] != '\0'; ++k) {
        const unsigned char ch = (unsigned char)value[k];
        if (ch < 0x20 || ch > 0x7E) value[k] = '?';
    }
    return 0;
}

static int configure_all_tihu_pdo(void)
{
    printf("TiHu 官方 CSP 启动：保留默认 14B/14B PDO 和驱动参数；PRE-OP 不写模式/PID。\n");
    int incompatible_position_mode = 0;
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        if (configure_tihu_pdo(TIHU_SLAVES[j]) != 0) {
            printf("  %s / Slave %u: TiHu PDO/模式/PID 配置失败。\n",
                   TIHU_LABELS[j], TIHU_SLAVES[j]);
            while (ec_iserror()) {
                printf("    SOEM CoE: %s", ec_elist2string());
            }
            return -1;
        }
        const uint16_t slave = TIHU_SLAVES[j];
        uint16_t position_mode = 0;
        int32_t reduction_ratio = 0;
        uint8_t error_register = 0;
        uint16_t error_code = 0;
        char firmware[48] = {0};
        char hardware[48] = {0};
        const int mode_ok = sdo_diagnostic_read_exact(
            slave, 0x2016, 0x00, &position_mode,
            (int)sizeof(position_mode)) == 0;
        const int ratio_ok = sdo_diagnostic_read_exact(
            slave, 0x200E, 0x02, &reduction_ratio,
            (int)sizeof(reduction_ratio)) == 0;
        const int error_register_ok = sdo_diagnostic_read_exact(
            slave, 0x1001, 0x00, &error_register,
            (int)sizeof(error_register)) == 0;
        const int error_code_ok = sdo_diagnostic_read_exact(
            slave, 0x603F, 0x00, &error_code,
            (int)sizeof(error_code)) == 0;
        const int firmware_ok = sdo_diagnostic_read_string(
            slave, 0x100A, 0x00, firmware, sizeof(firmware)) == 0;
        const int hardware_ok = sdo_diagnostic_read_string(
            slave, 0x1009, 0x00, hardware, sizeof(hardware)) == 0;

        g_tihu_position_control_mode[j] = position_mode;
        g_tihu_position_control_mode_valid[j] = mode_ok;
        g_tihu_reduction_ratio[j] = reduction_ratio;
        g_tihu_reduction_ratio_valid[j] = ratio_ok && reduction_ratio > 0;

        int32_t soft_min = 0, soft_max = 0, soft_pos = 0;
        const int soft_ok =
            sdo_diagnostic_read_exact(slave, 0x607D, 0x01, &soft_min, (int)sizeof(soft_min)) == 0 &&
            sdo_diagnostic_read_exact(slave, 0x607D, 0x02, &soft_max, (int)sizeof(soft_max)) == 0 &&
            sdo_diagnostic_read_exact(slave, 0x6064, 0x00, &soft_pos, (int)sizeof(soft_pos)) == 0 &&
            soft_min < soft_max && soft_pos > soft_min && soft_pos < soft_max;
        g_tihu_soft_limit_valid[j] = soft_ok;
        if (soft_ok) {
            g_tihu_soft_min_counts[j] = soft_min;
            g_tihu_soft_max_counts[j] = soft_max;
        }
        printf("  %s/S%u 软限位 0x607D=", TIHU_LABELS[j], slave);
        if (soft_ok) {
            const double scale = 360.0 / TIHU_ENCODER_COUNTS_PER_REV;
            printf("[%+.3f, %+.3f]deg 当前%+.3fdeg 余量 负%+.3f 正%+.3fdeg\n",
                   soft_min * scale, soft_max * scale, soft_pos * scale,
                   (soft_pos - soft_min) * scale, (soft_max - soft_pos) * scale);
        } else {
            printf("READ_FAIL或不可信（min<max且包含当前位置才采用）：目标不按驱动软限位收敛。\n");
        }
        int16_t *pid = g_tihu_csp_pid_readback[j];
        if (sdo_read_i16(slave, 0x60FB, 0x01, &pid[0]) == 0 &&
            sdo_read_i16(slave, 0x60FB, 0x02, &pid[1]) == 0 &&
            sdo_read_i16(slave, 0x60F9, 0x01, &pid[2]) == 0 &&
            sdo_read_i16(slave, 0x60F9, 0x02, &pid[3]) == 0) {
            g_tihu_csp_pid_readback_valid[j] = 1;
        } else {
            g_tihu_csp_pid_readback_valid[j] = 0;
        }
        if (rt_verbose || !mode_ok || !ratio_ok || !firmware_ok || !hardware_ok ||
            !error_register_ok || !error_code_ok || !g_tihu_csp_pid_readback_valid[j] ||
            position_mode != 0 || error_register != 0 || error_code != 0) {
            printf("  %s/S%u READ-ONLY: 0x2016=", TIHU_LABELS[j], slave);
            if (mode_ok) {
                printf("%u(%s)", position_mode,
                       position_mode == 0 ? "outer-encoder/262144" :
                       position_mode == 2 ? "inner-encoder/65536xratio" :
                                            "unknown");
            } else {
                printf("READ_FAIL");
            }
            printf(" ratio=");
            if (ratio_ok) printf("%d", reduction_ratio);
            else printf("READ_FAIL");
            printf(" fw=%s hw=%s 0x1001=",
                   firmware_ok ? firmware : "READ_FAIL",
                   hardware_ok ? hardware : "READ_FAIL");
            if (error_register_ok) printf("0x%02X", error_register);
            else printf("READ_FAIL");
            printf(" 0x603F=");
            if (error_code_ok) printf("0x%04X", error_code);
            else printf("READ_FAIL");
            printf(" PID=");
            if (g_tihu_csp_pid_readback_valid[j]) {
                printf("%d/%d/%d/%d", pid[0], pid[1], pid[2], pid[3]);
            } else {
                printf("READ_FAIL");
            }
            printf("\n");
        }

        if (mode_ok && position_mode != 0) {
            incompatible_position_mode = 1;
        }
    }
    if (incompatible_position_mode) {
        printf("TiHu拒绝启动：本程序按外圈编码器 262144 count/rev 计算，"
               "但至少一轴 0x2016:00 != 0。未自动改写驱动参数。\n");
        return -1;
    }
#ifdef ARM_CSP_MBX_SLICED_PROBE
    if (g_tihu_pid_override) {
        static const uint16_t idx[4] = {0x60FB, 0x60FB, 0x60F9, 0x60F9};
        static const uint8_t sub[4] = {0x01, 0x02, 0x01, 0x02};
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            if (g_tihu_pid_override_axis[j] && !g_tihu_csp_pid_readback_valid[j]) {
                printf("TiHu PID覆盖拒绝：%s 原PID读取失败，无法保证退出时恢复。\n", TIHU_LABELS[j]);
                return -1;
            }
        }
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            if (!g_tihu_pid_override_axis[j]) continue;
            const int16_t *want = g_tihu_pid_override_value[j];
            const uint16_t slave = TIHU_SLAVES[j];
            g_tihu_pid_written[j] = 1; // cleanup restores even a partial write
            int16_t back[4] = {0};
            bool ok = true;
            for (int k = 0; k < 4 && ok; ++k) {
                ok = write_single_sdo_i16(slave, idx[k], sub[k], want[k]) == 0 &&
                     read_single_sdo_i16(slave, idx[k], sub[k], &back[k]) == 0 &&
                     back[k] == want[k];
            }
            printf("  %s/S%u PID %d/%d/%d/%d -> %d/%d/%d/%d readback=%d/%d/%d/%d %s\n",
                   TIHU_LABELS[j], slave,
                   g_tihu_csp_pid_readback[j][0], g_tihu_csp_pid_readback[j][1],
                   g_tihu_csp_pid_readback[j][2], g_tihu_csp_pid_readback[j][3],
                   want[0], want[1], want[2], want[3],
                   back[0], back[1], back[2], back[3], ok ? "OK" : "FAILED");
            if (!ok) return -1;
        }
    }
#endif
    return 0;
}

static int prepare_all_tihu_brakes_preop(void)
{
    printf("TiHu 抱闸保持原状态：未写 0x2018。\n");
    return 0;
}

/* ===================== PDO 配置 ===================== */
static int configure_pdo(uint16_t slave)
{
    int ret = 0;
    uint8_t u8;
    uint16_t u16;
    uint32_t u32;

    u8 = 0;
    ret += ec_SDOwrite(slave, 0x1600, 0x00, FALSE, sizeof(u8), &u8, EC_TIMEOUTRXM);
    u32 = 0x60400010; ret += ec_SDOwrite(slave, 0x1600, 0x01, FALSE, sizeof(u32), &u32, EC_TIMEOUTRXM);
    u32 = 0x607A0020; ret += ec_SDOwrite(slave, 0x1600, 0x02, FALSE, sizeof(u32), &u32, EC_TIMEOUTRXM);
    u32 = 0x60FF0020; ret += ec_SDOwrite(slave, 0x1600, 0x03, FALSE, sizeof(u32), &u32, EC_TIMEOUTRXM);
    u32 = 0x60710010; ret += ec_SDOwrite(slave, 0x1600, 0x04, FALSE, sizeof(u32), &u32, EC_TIMEOUTRXM);
    u32 = 0x60600008; ret += ec_SDOwrite(slave, 0x1600, 0x05, FALSE, sizeof(u32), &u32, EC_TIMEOUTRXM);
    u8 = 5;
    ret += ec_SDOwrite(slave, 0x1600, 0x00, FALSE, sizeof(u8), &u8, EC_TIMEOUTRXM);

    u8 = 0;
    ret += ec_SDOwrite(slave, 0x1A00, 0x00, FALSE, sizeof(u8), &u8, EC_TIMEOUTRXM);
    u32 = 0x60410010; ret += ec_SDOwrite(slave, 0x1A00, 0x01, FALSE, sizeof(u32), &u32, EC_TIMEOUTRXM);
    u32 = 0x60640020; ret += ec_SDOwrite(slave, 0x1A00, 0x02, FALSE, sizeof(u32), &u32, EC_TIMEOUTRXM);
    u32 = 0x606C0020; ret += ec_SDOwrite(slave, 0x1A00, 0x03, FALSE, sizeof(u32), &u32, EC_TIMEOUTRXM);
    u32 = 0x60770010; ret += ec_SDOwrite(slave, 0x1A00, 0x04, FALSE, sizeof(u32), &u32, EC_TIMEOUTRXM);
    u32 = 0x60610008; ret += ec_SDOwrite(slave, 0x1A00, 0x05, FALSE, sizeof(u32), &u32, EC_TIMEOUTRXM);
    u8 = 5;
    ret += ec_SDOwrite(slave, 0x1A00, 0x00, FALSE, sizeof(u8), &u8, EC_TIMEOUTRXM);

    u8 = 0;
    ret += ec_SDOwrite(slave, 0x1C12, 0x00, FALSE, sizeof(u8), &u8, EC_TIMEOUTRXM);
    u16 = 0x1600;
    ret += ec_SDOwrite(slave, 0x1C12, 0x01, FALSE, sizeof(u16), &u16, EC_TIMEOUTRXM);
    u8 = 1;
    ret += ec_SDOwrite(slave, 0x1C12, 0x00, FALSE, sizeof(u8), &u8, EC_TIMEOUTRXM);

    u8 = 0;
    ret += ec_SDOwrite(slave, 0x1C13, 0x00, FALSE, sizeof(u8), &u8, EC_TIMEOUTRXM);
    u16 = 0x1A00;
    ret += ec_SDOwrite(slave, 0x1C13, 0x01, FALSE, sizeof(u16), &u16, EC_TIMEOUTRXM);
    u8 = 1;
    ret += ec_SDOwrite(slave, 0x1C13, 0x00, FALSE, sizeof(u8), &u8, EC_TIMEOUTRXM);

    return ret;
}

static int configure_all_pdo(void)
{
#if USE_CU1128_DEFAULT_PDO
    printf("使用 CU1128/PIC32 当前默认 PDO，跳过 0x1600/0x1A00 remap。\n");
    return 0;
#else
    printf("配置 %d 轴 PDO ...\n", NUM_JOINTS);
    for (int j = 0; j < NUM_JOINTS; j++) {
        uint16_t slave = JOINT_SLAVES[j];
        int ret = configure_pdo(slave);
        if (ret > 0) {
            printf("  %s / Slave %u: PDO 配置完成，ret=%d\n", JOINT_LABELS[j], slave, ret);
        } else {
            printf("  %s / Slave %u: PDO 配置返回 ret=%d，请检查从站对象字典。\n",
                   JOINT_LABELS[j], slave, ret);
            return -1;
        }
    }
    return 0;
#endif
}

static int verify_default_pdo_sizes(void)
{
    const int expected_obits = (int)(sizeof(outputs_t) * 8);
    const int expected_ibits = (int)(sizeof(inputs_t) * 8);
    int ok = 1;

    for (int j = 0; j < NUM_JOINTS; j++) {
        uint16_t slave = JOINT_SLAVES[j];
        if (ec_slave[slave].Obits != expected_obits || ec_slave[slave].Ibits != expected_ibits) {
            printf("  %s / Slave %u: PDO size mismatch, Obits=%d Ibits=%d, expected=%d/%d\n",
                   JOINT_LABELS[j], slave, ec_slave[slave].Obits, ec_slave[slave].Ibits,
                   expected_obits, expected_ibits);
            ok = 0;
        } else {
            RT_DEBUG("  %s / Slave %u: PDO size OK, Obits=%d Ibits=%d\n",
                   JOINT_LABELS[j], slave, ec_slave[slave].Obits, ec_slave[slave].Ibits);
        }
    }
    return ok ? 0 : -1;
}

static int verify_tihu_pdo_sizes(void)
{
    int ok = 1;
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        uint16_t slave = TIHU_SLAVES[j];
        const int expected_obits = (int)(sizeof(tihu_outputs_t) * 8);
        const int expected_ibits = (int)(sizeof(tihu_inputs_t) * 8);
        if (ec_slave[slave].Obits != expected_obits || ec_slave[slave].Ibits != expected_ibits) {
            printf("  %s / Slave %u: TiHu PDO size mismatch, Obits=%d Ibits=%d, expected=%d/%d\n",
                   TIHU_LABELS[j], slave, ec_slave[slave].Obits, ec_slave[slave].Ibits,
                   expected_obits, expected_ibits);
            ok = 0;
        } else {
            RT_DEBUG("  %s / Slave %u: TiHu PDO size OK, Obits=%d Ibits=%d\n",
                   TIHU_LABELS[j], slave, ec_slave[slave].Obits, ec_slave[slave].Ibits);
        }
    }
    return ok ? 0 : -1;
}

static int verify_dexhand_pdo_sizes(void)
{
    int ok = 1;
    const int expected_obits = DEXHAND_OUTPUT_BYTES * 8;
    const int expected_ibits = DEXHAND_INPUT_BYTES * 8;
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const uint16_t slave = DEXHAND_SLAVES[h];
        if (ec_slave[slave].Obits != expected_obits ||
            ec_slave[slave].Ibits != expected_ibits) {
            printf("  %s / Slave %u: DexHand PDO size mismatch, "
                   "Obits=%d Ibits=%d, expected=%d/%d\n",
                   DEXHAND_LABELS[h], slave, ec_slave[slave].Obits,
                   ec_slave[slave].Ibits, expected_obits, expected_ibits);
            ok = 0;
        } else {
            RT_DEBUG("  %s / Slave %u: DexHand PDO size OK, "
                   "Obits=%d Ibits=%d\n",
                   DEXHAND_LABELS[h], slave, ec_slave[slave].Obits,
                   ec_slave[slave].Ibits);
        }
    }
    return ok ? 0 : -1;
}

/* The vendor application describes the DexHand process image statically:
 *   SM2 / 0x1601: 26 x 32 bit = 104 B master output
 *   SM3 / 0x1A00: 44 x 32 bit = 176 B master input
 *
 * SOEM normally obtains these sizes by reading every mapping entry through
 * CoE.  The PIC32 firmware can sporadically miss the long 0x1A00 read after a
 * master restart; SOEM then keeps the valid 104 B output but silently records
 * a zero-length input.  Pin the already verified factory layout for SOEM's
 * FMMU/SM calculation.  This does not write 0x1601/0x1A00/0x1C12/0x1C13. */
static uint16_t g_dexhand_saved_configindex[NUM_DEXHANDS] = {0};
static int g_dexhand_static_layout_pinned = 0;


static int pin_dexhand_factory_pdo_layout_for_soem(void)
{
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const uint16_t slave = DEXHAND_SLAVES[h];
        uint8_t rx_entries = 0;
        uint8_t tx_entries = 0;
        /* This dedicated 23-node build has verified the hand identity and
         * branch position. The vendor application supplies a static mapping.
         * Skip the previously unsuccessful 0x1601/0x1A00 uploads here; those
         * timeouts do NOT establish the cause of a PRE-OP/SAFE-OP failure. */
        const int rx_count_read = 0;
        const int tx_count_read = 0;

        /* A successful but different count means this is not the documented
         * factory process image.  A timed-out read is allowed because avoiding
         * that PIC32/CoE timeout is the purpose of the static descriptor. */
        if ((rx_count_read && rx_entries != 26U) ||
            (tx_count_read && tx_entries != 44U)) {
            printf("  %s / Slave %u: DexHand映射项数量不匹配，"
                   "0x1601=%s%u（期望26），0x1A00=%s%u（期望44）；禁止固定PDO。\n",
                   DEXHAND_LABELS[h], slave,
                   rx_count_read ? "" : "READ_FAIL/", (unsigned)rx_entries,
                   tx_count_read ? "" : "READ_FAIL/", (unsigned)tx_entries);
            return -1;
        }

        const uint16_t sm2_start = etohs(ec_slave[slave].SM[2].StartAddr);
        const uint16_t sm3_start = etohs(ec_slave[slave].SM[3].StartAddr);
        if (sm2_start == 0U || sm3_start == 0U) {
            printf("  %s / Slave %u: SM2/SM3物理地址无效（0x%04X/0x%04X），"
                   "禁止固定PDO。\n",
                   DEXHAND_LABELS[h], slave, sm2_start, sm3_start);
            return -2;
        }

        g_dexhand_saved_configindex[h] = ec_slave[slave].configindex;
        /* A nonzero config index tells SOEM that the application supplied a
         * static mapping, so it must not issue the fragile per-entry CoE scan. */
        ec_slave[slave].configindex = UINT16_MAX;
        ec_slave[slave].Obits = (uint16_t)(DEXHAND_OUTPUT_BYTES * 8);
        ec_slave[slave].Ibits = (uint16_t)(DEXHAND_INPUT_BYTES * 8);
        ec_slave[slave].SM[2].SMlength = htoes((uint16_t)DEXHAND_OUTPUT_BYTES);
        ec_slave[slave].SM[3].SMlength = htoes((uint16_t)DEXHAND_INPUT_BYTES);
        ec_slave[slave].SMtype[2] = 3; /* master output / slave RxPDO */
        ec_slave[slave].SMtype[3] = 4; /* master input / slave TxPDO */

        RT_DEBUG("  %s / Slave %u: 固定厂家PDO供SOEM映射，"
               "SM2@0x%04X=%dB、SM3@0x%04X=%dB；映射对象保持只读。"
               " 0x1601:00=%s，0x1A00:00=%s\n",
               DEXHAND_LABELS[h], slave, sm2_start, DEXHAND_OUTPUT_BYTES,
               sm3_start, DEXHAND_INPUT_BYTES,
               rx_count_read ? "26" : "SKIP(厂家固定26)",
               tx_count_read ? "44" : "SKIP(厂家固定44)");
    }
    g_dexhand_static_layout_pinned = 1;
    return 0;
}

static void restore_dexhand_configindex_after_map(void)
{
    if (!g_dexhand_static_layout_pinned) return;
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const uint16_t slave = DEXHAND_SLAVES[h];
        ec_slave[slave].configindex = g_dexhand_saved_configindex[h];
    }
    g_dexhand_static_layout_pinned = 0;
}

/* A clean PRE-OP/AL=0 result alone does not identify why SAFE-OP failed.
 * Retry only the two verified hands, only when
 * they remain in clean PRE-OP (no ERROR bit and AL status 0).  This changes
 * EtherCAT communication state only; all hand outputs are still disabled. */
static int retry_clean_dexhands_to_safeop(void)
{
    int attempted = 0;
    int all_recovered = 1;
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const uint16_t slave = DEXHAND_SLAVES[h];
        const uint16_t state = ec_slave[slave].state;
        if (state == EC_STATE_SAFE_OP) continue;
        if (state != EC_STATE_PRE_OP || ec_slave[slave].ALstatuscode != 0U) {
            all_recovered = 0;
            continue;
        }

        attempted = 1;
        int recovered = 0;
        printf("  %s/S%u停在PRE-OP且AL=0；逐站重试SAFE-OP...\n",
               DEXHAND_LABELS[h], slave);
        for (int attempt = 1; attempt <= 3; ++attempt) {
            ec_slave[slave].state = EC_STATE_SAFE_OP;
            const int write_wkc = ec_writestate(slave);
            (void)ec_statecheck(slave, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
            ec_readstate();
            /* ec_statecheck() returns the low state nibble, omitting ERROR.
             * Do not treat SAFE-OP+ERROR as a successful recovery. */
            if (ec_slave[slave].state == EC_STATE_SAFE_OP &&
                ec_slave[slave].ALstatuscode == 0U) {
                printf("    第%d次成功，state=0x%02X writeWKC=%d。\n",
                       attempt, ec_slave[slave].state, write_wkc);
                recovered = 1;
                break;
            }
            printf("    第%d次未成功，state=0x%02X AL=0x%04X (%s) "
                   "writeWKC=%d。\n",
                   attempt, ec_slave[slave].state,
                   ec_slave[slave].ALstatuscode,
                   ec_ALstatuscode2string(ec_slave[slave].ALstatuscode),
                   write_wkc);
            if (ec_slave[slave].state != EC_STATE_PRE_OP ||
                ec_slave[slave].ALstatuscode != 0U) {
                printf("    从站已不是无错误PRE-OP，停止逐站重试。\n");
                break;
            }
            osal_usleep(100000);
        }
        if (!recovered) all_recovered = 0;
    }
    return attempted && all_recovered;
}

/* ===================== 状态监控线程 ===================== */
static void *ecatcheck(void *ptr)
{
    (void)ptr;
    while (keep_running && !stop_is_requested())
    {
        if (inOP && (wkc < expectedWKC || ec_group[currentgroup].docheckstate))
        {
            ec_group[currentgroup].docheckstate = FALSE;
            ec_readstate();
            for (int slave = 1; slave <= ec_slavecount; slave++)
            {
                if (ec_slave[slave].state != EC_STATE_OPERATIONAL)
                {
                    printf("\nEtherCAT state safety stop: Slave %d state=0x%02X AL=0x%04X (%s)\n",
                           slave, ec_slave[slave].state, ec_slave[slave].ALstatuscode,
                           ec_ALstatuscode2string(ec_slave[slave].ALstatuscode));
                    g_tihu_quick_stop = 1;
                    stop_requested = 1;
                    break;
                }
            }
        }
        osal_usleep(10000);
    }
    return NULL;
}

static int validate_tihu_official_phase(int phase)
{
    static const uint16_t expected_state[TIHU_OFFICIAL_ENABLE_PHASES] = {
        0x0021U, 0x0021U, 0x0021U, 0x0021U,
        0x0023U, 0x0027U, 0x0027U
    };
    int ok = 1;
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        const tihu_inputs_t *in =
            (const tihu_inputs_t *)ec_slave[TIHU_SLAVES[j]].inputs;
        if (!in || (in->statusword & 0x006FU) != expected_state[phase] ||
            (phase >= 2 && in->mode_display != MODE_TIHU_CSP)) {
            printf("\nTiHu官方阶段%d校验失败: %s/S%u sw=0x%04X "
                   "mode=%d expected_sw=0x%04X expected_mode=%d。\n",
                   phase + 1, TIHU_LABELS[j], TIHU_SLAVES[j],
                   in ? in->statusword : 0U,
                   in ? (int)in->mode_display : -1,
                   expected_state[phase], (int)TIHU_OFFICIAL_MODES[phase]);
            ok = 0;
        }
    }
    return ok ? 0 : -1;
}

#include "rt_shm_adapter.inc"

#ifdef ARM_CSP_ALL_SWITCH_PROBE
/* One expedited SDO transaction per non-RT console iteration. PDO ownership
 * stays with the RT thread and no axis receives a position error until all
 * 14 readbacks have reached the requested value. */
#ifndef ARM_CSP_MBX_SLICED_PROBE
/* Blocking variant: CoE from the command thread. Superseded by the sliced
 * engine in ARM_CSP_MBX_SLICED_PROBE builds, kept for A/B comparison. */
static void service_all_arm_csp_gain_switch(void)
{
    if (stop_is_requested()) return;
    for (int j = 0; j < NUM_JOINTS; ++j) {
        const int wanted = g_arm_csp_kp_wanted[j].load(std::memory_order_acquire);
        const int applied = g_arm_csp_kp_applied[j].load(std::memory_order_acquire);
        if (applied == wanted) continue;
        const uint16_t slave = JOINT_SLAVES[j];
        if (wanted < 0 || wanted > ARM_CSP_PROBE_KP ||
            applied < 0 || applied > ARM_CSP_PROBE_KP ||
            !inOP.load(std::memory_order_acquire) ||
            !g_all_enabled.load(std::memory_order_acquire) ||
            wkc.load(std::memory_order_acquire) != expectedWKC ||
            slave != (uint16_t)(j < JOINTS_PER_ARM ? j + 2 : j + 3)) {
            printf("%s CSP gain switch precondition failed; stopping.\n", JOINT_LABELS[j]);
            stop_requested.store(1, std::memory_order_release); return;
        }
        const unsigned long late_before = g_cycle_late_over_1ms.load();
        const uint64_t start_ns = robot_ipc::monotonic_ns();
        const unsigned sdo_seq = g_arm_csp_sdo_seq.fetch_add(1, std::memory_order_relaxed) + 1;
        g_arm_csp_sdo_slave.store(slave, std::memory_order_relaxed);
        g_arm_csp_sdo_target.store(wanted, std::memory_order_relaxed);
        g_arm_csp_sdo_start_ns.store(start_ns, std::memory_order_relaxed);
        g_arm_csp_sdo_phase_ns.store(start_ns, std::memory_order_relaxed);
        g_arm_csp_sdo_phase.store(ARM_CSP_SDO_READ, std::memory_order_release);
        int16_t before = 0, after = 0;
        int size = sizeof(before);
        const int read_before = ec_SDOread(slave, KP_INDEX, KP_SUBINDEX, FALSE,
                                           &size, &before, EC_TIMEOUTRXM);
        const uint64_t read_end_ns = robot_ipc::monotonic_ns();
        int wrote = 0, read_after = 0;
        uint64_t write_start_ns = 0, write_end_ns = 0;
        uint64_t verify_start_ns = 0, verify_end_ns = 0;
        if (read_before > 0 && size == (int)sizeof(before) && before == applied &&
            !stop_is_requested() && wkc.load() == expectedWKC) {
            const int16_t value = (int16_t)wanted;
            g_arm_csp_kp_may_have_changed[j].store(1, std::memory_order_release);
            write_start_ns = robot_ipc::monotonic_ns();
            g_arm_csp_sdo_phase_ns.store(write_start_ns, std::memory_order_relaxed);
            g_arm_csp_sdo_phase.store(ARM_CSP_SDO_WRITE, std::memory_order_release);
            wrote = ec_SDOwrite(slave, KP_INDEX, KP_SUBINDEX, FALSE,
                                 sizeof(value), &value, EC_TIMEOUTRXM);
            write_end_ns = robot_ipc::monotonic_ns();
            if (wrote > 0 && !stop_is_requested() && wkc.load() == expectedWKC) {
                size = sizeof(after);
                verify_start_ns = robot_ipc::monotonic_ns();
                g_arm_csp_sdo_phase_ns.store(verify_start_ns, std::memory_order_relaxed);
                g_arm_csp_sdo_phase.store(ARM_CSP_SDO_VERIFY, std::memory_order_release);
                read_after = ec_SDOread(slave, KP_INDEX, KP_SUBINDEX, FALSE,
                                        &size, &after, EC_TIMEOUTRXM);
                verify_end_ns = robot_ipc::monotonic_ns();
                if (size != (int)sizeof(after)) read_after = 0;
            }
        }
        const uint64_t end_ns = robot_ipc::monotonic_ns();
        g_arm_csp_sdo_end_ns.store(end_ns, std::memory_order_relaxed);
        g_arm_csp_sdo_phase.store(ARM_CSP_SDO_IDLE, std::memory_order_release);
        const bool ok = read_before > 0 && wrote > 0 && read_after > 0 &&
                        before == applied && after == wanted &&
                        !stop_is_requested() && wkc.load() == expectedWKC;
        printf("%s/S%u CSP OP Kp %d->%d read=%d write=%d verify=%d "
               "elapsed=%.2fms read=%.2fms write=%.2fms verify=%.2fms "
               "seq=%u start_ns=%llu end_ns=%llu WKC=%d/%d late>=1ms +%lu %s\n",
               JOINT_LABELS[j], slave, applied, wanted, read_before, wrote,
               read_after, (end_ns - start_ns) / 1e6,
               (read_end_ns - start_ns) / 1e6,
               write_start_ns ? (write_end_ns - write_start_ns) / 1e6 : 0.0,
               verify_start_ns ? (verify_end_ns - verify_start_ns) / 1e6 : 0.0,
               sdo_seq, (unsigned long long)start_ns, (unsigned long long)end_ns,
               wkc.load(), expectedWKC,
               g_cycle_late_over_1ms.load() - late_before, ok ? "OK" : "FAILED");
        if (!ok) stop_requested.store(1, std::memory_order_release);
        else g_arm_csp_kp_applied[j].store(wanted, std::memory_order_release);
        return;
    }
}
#endif /* !ARM_CSP_MBX_SLICED_PROBE */

#ifdef ARM_CSP_MBX_SLICED_PROBE
static sliced_coe::Engine g_arm_csp_engine;
static int g_arm_csp_sliced_joint = -1;
static int g_arm_csp_sliced_obj = 0; /* 0 Kp (0x60FB:01), 1 Kd (0x60FB:02) */
static int g_arm_csp_sliced_stage = 0; /* 0 idle, 1 read, 2 write, 3 verify */
// Freeze the gain transaction while commands may request a different gain.
static int g_arm_csp_sliced_target = 0;
static int g_arm_csp_sliced_previous = 0;
static uint64_t g_arm_csp_sliced_start_ns = 0;
static unsigned g_arm_csp_sliced_clean = 0;

/* PDO thread only. No printf, no allocation. */
static void arm_csp_sliced_note(int joint, int slave, int applied, int wanted,
                                int stage, int ok, const char *reason, const int *verify_readback)
{
    const unsigned w = g_arm_csp_sliced_log_write.load(std::memory_order_relaxed);
    ArmCspSlicedRecord &r = g_arm_csp_sliced_log[w % ARM_CSP_SLICED_LOG];
    r.start_ns = g_arm_csp_sliced_start_ns;
    r.end_ns = robot_ipc::monotonic_ns();
    r.datagrams = g_arm_csp_engine.datagrams();
    r.cycles = g_arm_csp_engine.cycles();
    r.abort_code = g_arm_csp_engine.abort_code();
    r.obj = g_arm_csp_sliced_obj;
    r.joint = joint; r.slave = slave; r.applied = applied; r.wanted = wanted;
    r.stage = stage; r.ok = ok; r.reason = reason;
    r.has_verify_readback = verify_readback != nullptr;
    r.verify_readback = verify_readback ? *verify_readback : 0;
    g_arm_csp_sliced_log_write.store(w + 1, std::memory_order_release);
}

static void arm_csp_sliced_finish(int joint, int slave, int applied, int wanted,
                                  int ok, const char *reason, const int *verify_readback = nullptr)
{
    arm_csp_sliced_note(joint, slave, applied, wanted, g_arm_csp_sliced_stage,
                        ok, reason, verify_readback);
    g_arm_csp_sliced_datagrams.fetch_add(g_arm_csp_engine.datagrams(),
                                         std::memory_order_relaxed);
    g_arm_csp_engine.reset();
    g_arm_csp_sliced_joint = -1;
    g_arm_csp_sliced_stage = 0;
    g_arm_csp_sdo_phase.store(ARM_CSP_SDO_IDLE, std::memory_order_release);
    g_arm_csp_sdo_end_ns.store(robot_ipc::monotonic_ns(), std::memory_order_relaxed);
    if (!ok) stop_requested.store(1, std::memory_order_release);
}

static std::atomic<int> *arm_csp_sliced_wanted(int obj)
{
    return obj ? g_arm_csp_kd_wanted : g_arm_csp_kp_wanted;
}
static std::atomic<int> *arm_csp_sliced_applied(int obj)
{
    return obj ? g_arm_csp_kd_applied : g_arm_csp_kp_applied;
}

/* Steps the sliced gain switch by at most ONE EtherCAT datagram. Called once
 * per PDO cycle from ecat_loop, after the process data has been published.
 * Every pending Kp change is served before any Kd change. */
static void service_arm_csp_gain_switch_sliced(void)
{
    if (stop_is_requested()) return;
    arm_csp_kd_init_once();

    const int wanted_now = g_arm_csp_sliced_target;
    const int applied_now = g_arm_csp_sliced_previous;

    const bool bus_ok = inOP.load(std::memory_order_acquire) &&
                        g_all_enabled.load(std::memory_order_acquire) &&
                        wkc.load(std::memory_order_acquire) == expectedWKC;
    if (!bus_ok) {
        if (g_arm_csp_sliced_joint >= 0)
            arm_csp_sliced_finish(g_arm_csp_sliced_joint,
                                  JOINT_SLAVES[g_arm_csp_sliced_joint],
                                  applied_now, wanted_now, 0,
                                  "bus left OP/enabled/full-WKC mid transfer");
        g_arm_csp_sliced_clean = 0;
        return;
    }
    if (g_arm_csp_sliced_clean < ARM_CSP_SLICED_CLEAN_CYCLES) ++g_arm_csp_sliced_clean;

    if (g_arm_csp_sliced_joint < 0) {
        if (g_arm_csp_sliced_clean < ARM_CSP_SLICED_CLEAN_CYCLES) return;
        for (int obj = 0; obj < 2 && g_arm_csp_sliced_joint < 0; ++obj) {
            const int max_value = obj ? ARM_CSP_KD_MAX : ARM_CSP_PROBE_KP;
            for (int j = 0; j < NUM_JOINTS; ++j) {
                const int wanted = arm_csp_sliced_wanted(obj)[j].load(std::memory_order_acquire);
                const int applied = arm_csp_sliced_applied(obj)[j].load(std::memory_order_acquire);
                if (applied == wanted) continue;
                const uint16_t slave = JOINT_SLAVES[j];
                g_arm_csp_sliced_obj = obj;
                g_arm_csp_sliced_target = wanted;
                g_arm_csp_sliced_previous = applied;
                g_arm_csp_sliced_start_ns = robot_ipc::monotonic_ns();
                if (wanted < 0 || wanted > max_value ||
                    applied < 0 || applied > max_value ||
                    slave != (uint16_t)(j < JOINTS_PER_ARM ? j + 2 : j + 3)) {
                    arm_csp_sliced_finish(j, slave, applied, wanted, 0,
                                          "gain switch precondition failed");
                    return;
                }
                g_arm_csp_sliced_joint = j;
                g_arm_csp_sliced_stage = 1;
                g_arm_csp_sdo_seq.fetch_add(1, std::memory_order_relaxed);
                g_arm_csp_sdo_slave.store(slave, std::memory_order_relaxed);
                g_arm_csp_sdo_target.store(wanted, std::memory_order_relaxed);
                g_arm_csp_sdo_start_ns.store(g_arm_csp_sliced_start_ns, std::memory_order_relaxed);
                g_arm_csp_sdo_phase_ns.store(g_arm_csp_sliced_start_ns, std::memory_order_relaxed);
                g_arm_csp_sdo_phase.store(ARM_CSP_SDO_READ, std::memory_order_release);
                g_arm_csp_engine.begin(sliced_coe::Op::Read, slave, KP_INDEX,
                                       obj ? KD_SUBINDEX : KP_SUBINDEX,
                                       0, ARM_CSP_SLICED_DATAGRAM_TIMEOUT_US);
                break;
            }
        }
        if (g_arm_csp_sliced_joint < 0) return; /* idle: nothing to switch */
    }

    const int obj = g_arm_csp_sliced_obj;
    const uint8_t subindex = obj ? KD_SUBINDEX : KP_SUBINDEX;
    const int j = g_arm_csp_sliced_joint;
    const uint16_t slave = JOINT_SLAVES[j];
    const int wanted = g_arm_csp_sliced_target;
    const int applied = g_arm_csp_sliced_previous;

    const uint64_t step_begin_ns = robot_ipc::monotonic_ns();
    g_arm_csp_engine.step();
    const uint64_t step_ns = robot_ipc::monotonic_ns() - step_begin_ns;
    if (step_ns > g_arm_csp_sliced_max_step_ns.load(std::memory_order_relaxed))
        g_arm_csp_sliced_max_step_ns.store(step_ns, std::memory_order_relaxed);
    if (g_arm_csp_engine.busy()) return;

    if (g_arm_csp_engine.failed()) {
        arm_csp_sliced_finish(j, slave, applied, wanted, 0, g_arm_csp_engine.reason());
        return;
    }

    switch (g_arm_csp_sliced_stage) {
    case 1: /* pre-read complete: the drive must still hold the tracked value */
        if (g_arm_csp_engine.value() != applied) {
            arm_csp_sliced_finish(j, slave, applied, wanted, 0,
                                  "drive gain differs from tracked value");
            return;
        }
        /* Set before the write, exactly as the blocking variant does, so the
         * PRE-OP cleanup still restores every axis that may have been touched. */
        (obj ? g_arm_csp_kd_may_have_changed : g_arm_csp_kp_may_have_changed)[j]
            .store(1, std::memory_order_release);
        g_arm_csp_sliced_stage = 2;
        g_arm_csp_sdo_phase_ns.store(robot_ipc::monotonic_ns(), std::memory_order_relaxed);
        g_arm_csp_sdo_phase.store(ARM_CSP_SDO_WRITE, std::memory_order_release);
        g_arm_csp_engine.begin(sliced_coe::Op::Write, slave, KP_INDEX, subindex,
                               (int16_t)wanted, ARM_CSP_SLICED_DATAGRAM_TIMEOUT_US);
        return;
    case 2: /* write acknowledged: read it back before trusting it */
        g_arm_csp_sliced_stage = 3;
        g_arm_csp_sdo_phase_ns.store(robot_ipc::monotonic_ns(), std::memory_order_relaxed);
        g_arm_csp_sdo_phase.store(ARM_CSP_SDO_VERIFY, std::memory_order_release);
        g_arm_csp_engine.begin(sliced_coe::Op::Read, slave, KP_INDEX, subindex,
                               0, ARM_CSP_SLICED_DATAGRAM_TIMEOUT_US);
        return;
    case 3: { /* verify against the value sent by this transaction */
        const int readback = g_arm_csp_engine.value();
        if (readback != wanted) {
            arm_csp_sliced_finish(j, slave, applied, wanted, 0,
                                  "verify readback mismatch", &readback);
            return;
        }
        arm_csp_sliced_applied(obj)[j].store(wanted, std::memory_order_release);
        arm_csp_sliced_finish(j, slave, applied, wanted, 1, "ok", &readback);
        return;
    }
    default:
        arm_csp_sliced_finish(j, slave, applied, wanted, 0, "invalid sliced stage");
        return;
    }
}

/* Command thread only: drain what the PDO thread recorded. */
static void drain_arm_csp_sliced_log(void)
{
    const unsigned w = g_arm_csp_sliced_log_write.load(std::memory_order_acquire);
    if (w - g_arm_csp_sliced_log_read > ARM_CSP_SLICED_LOG) {
        printf("ARM CSP sliced log overflow; %u records dropped.\n",
               w - g_arm_csp_sliced_log_read - ARM_CSP_SLICED_LOG);
        g_arm_csp_sliced_log_read = w - ARM_CSP_SLICED_LOG;
    }
    while (g_arm_csp_sliced_log_read != w) {
        const ArmCspSlicedRecord r =
            g_arm_csp_sliced_log[g_arm_csp_sliced_log_read % ARM_CSP_SLICED_LOG];
        ++g_arm_csp_sliced_log_read;
        printf("%s/S%d CSP sliced %s %d->%d stage=%d datagrams=%u cycles=%u "
               "elapsed=%.2fms abort=0x%08X max_step=%.3fms %s (%s)",
               r.joint >= 0 && r.joint < NUM_JOINTS ? JOINT_LABELS[r.joint] : "?",
               r.slave, r.obj ? "Kd" : "Kp", r.applied, r.wanted, r.stage,
               r.datagrams, r.cycles,
               (r.end_ns - r.start_ns) / 1e6, r.abort_code,
               g_arm_csp_sliced_max_step_ns.load(std::memory_order_relaxed) / 1e6,
               r.ok ? "OK" : "FAILED", r.reason ? r.reason : "none");
        if (r.has_verify_readback) printf(" verify_readback=%d", r.verify_readback);
        putchar('\n');
        fflush(stdout);
    }
}

/* PDO thread only. Appends one sample of the selected joint and runs the
 * move detector on its profile velocity. */
static void arm_csp_mt_record(int j, const ArmCspMotionSample &sample)
{
    static unsigned head = 0, start = 0, quiet = 0;
    static bool moving = false;
    static int last_joint = -1;
    if (j != last_joint) { moving = false; quiet = 0; last_joint = j; }
    if (g_arm_csp_mt_frozen.load(std::memory_order_acquire)) return;
    const double v = sample.ref_vel_deg_s;
    g_arm_csp_mt[head % ARM_CSP_MT_N] = sample;
    ++head;
    if (!moving) {
        if (std::fabs(v) > ARM_CSP_MT_START_DEG_S) {
            moving = true; quiet = 0;
            start = head > ARM_CSP_MT_PRE ? head - 1 - ARM_CSP_MT_PRE : 0;
        }
        return;
    }
    /* Settled only when the profile is quiet AND the setpoint has reached the
     * request (a clamped, stalled TiHu profile can be quiet while far away). */
    const bool at_request = std::llabs((long long)sample.requested_counts -
                                       (long long)sample.target_607a) < 50;
    quiet = (std::fabs(v) < ARM_CSP_MT_QUIET_DEG_S && at_request) ? quiet + 1 : 0;
    if (quiet >= ARM_CSP_MT_QUIET || head - start >= ARM_CSP_MT_N) {
        g_arm_csp_mt_start.store(head - start >= ARM_CSP_MT_N ? head - ARM_CSP_MT_N : start,
                                 std::memory_order_release);
        g_arm_csp_mt_end.store(head, std::memory_order_release);
        moving = false;
        g_arm_csp_mt_frozen.store(1, std::memory_order_release);
    }
}

/* PDO thread only, after this cycle's arm outputs are final. */
static void arm_csp_motion_trace_rt(uint64_t now_ns)
{
    const int j = g_arm_csp_mt_joint.load(std::memory_order_acquire);
    if (j < 0 || j >= NUM_JOINTS) return;
    const auto *in = (const inputs_t *)ec_slave[JOINT_SLAVES[j]].inputs;
    const auto *out = (const outputs_t *)ec_slave[JOINT_SLAVES[j]].outputs;
    if (!in || !out) return;
    ArmCspMotionSample m{};
    m.t_ns = now_ns;
    m.target_607a = out->position; m.actual_6064 = in->position;
    m.velocity_606c = in->velocity; m.velocity_60ff = out->velocity;
    m.torque_6077 = in->torque; m.torque_6071 = out->torque;
    m.ref_vel_deg_s = float(g_arm_csp_ref_vel_deg_s[j]);
    m.requested_counts = out->position;
    arm_csp_mt_record(j, m);
}

/* PDO thread only, after TiHu axis tj's 0x607A is final. */
static void tihu_motion_trace_rt(int tj, const tihu_inputs_t *in, const tihu_outputs_t *out,
                                 double ref_vel_rad_s, double requested_rad, bool clamped,
                                 uint64_t now_ns)
{
    if (g_arm_csp_mt_joint.load(std::memory_order_acquire) != NUM_JOINTS + tj) return;
    ArmCspMotionSample m{};
    m.t_ns = now_ns;
    m.target_607a = out->position; m.actual_6064 = in->position;
    m.velocity_606c = in->velocity; m.velocity_60ff = out->velocity;
    m.torque_6077 = in->torque; m.torque_6071 = out->torque;
    m.ref_vel_deg_s = float(ref_vel_rad_s * 180.0 / M_PI);
    m.requested_counts = int32_t(std::llround(requested_rad * TIHU_ENCODER_COUNTS_PER_RAD));
    m.flags = clamped ? 1 : 0;
    arm_csp_mt_record(NUM_JOINTS + tj, m);
}

/* Command thread only. */
static void dump_arm_csp_motion_trace(void)
{
    if (!g_arm_csp_mt_frozen.load(std::memory_order_acquire)) return;
    const int j = g_arm_csp_mt_joint.load(std::memory_order_acquire);
    const unsigned a = g_arm_csp_mt_start.load(std::memory_order_acquire);
    const unsigned b = g_arm_csp_mt_end.load(std::memory_order_acquire);
    static unsigned serial = 0;
    char path[96];
    const char *label = j >= 0 && j < NUM_JOINTS ? JOINT_LABELS[j] :
        j >= NUM_JOINTS && j < NUM_JOINTS + NUM_TIHU_JOINTS ? TIHU_LABELS[j - NUM_JOINTS] : "X";
    snprintf(path, sizeof(path), "/tmp/arm_csp_trace_%s_%ld_%u.csv",
             label, (long)time(nullptr), serial++);
    const int fd = open(path, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
    /* RT runs under sudo; hand the file to the invoking user so the sweep
     * tool can remove its /tmp copy (sticky /tmp only lets the owner). */
    if (fd >= 0) {
        const char *uid = getenv("SUDO_UID"), *gid = getenv("SUDO_GID");
        if (uid && gid && fchown(fd, (uid_t)strtoul(uid, nullptr, 10),
                                 (gid_t)strtoul(gid, nullptr, 10)) != 0) {
            /* Ownership is a convenience only; the trace is still written. */
        }
    }
    FILE *f = fd >= 0 ? fdopen(fd, "w") : nullptr;
    if (!f) {
        if (fd >= 0) close(fd);
        printf("CSP trace: cannot create %s\n", path);
    } else {
        fprintf(f, "t_ms,target_607a,actual_6064,velocity_606c,velocity_60ff,torque_6077,torque_6071,ref_vel_deg_s,requested,clamped\n");
        const uint64_t t0 = g_arm_csp_mt[a % ARM_CSP_MT_N].t_ns;
        for (unsigned i = a; i != b; ++i) {
            const ArmCspMotionSample &m = g_arm_csp_mt[i % ARM_CSP_MT_N];
            fprintf(f, "%.3f,%d,%d,%d,%d,%d,%d,%.5f,%d,%u\n", (m.t_ns - t0) / 1e6,
                    m.target_607a, m.actual_6064, m.velocity_606c, m.velocity_60ff,
                    m.torque_6077, m.torque_6071, m.ref_vel_deg_s,
                    m.requested_counts, unsigned(m.flags));
        }
        fclose(f);
        printf("CSP trace: %u cycles -> %s\n", b - a, path);
    }
    fflush(stdout);
    g_arm_csp_mt_frozen.store(0, std::memory_order_release);
}
#endif

static void print_arm_csp_wkc_flight_recorder(void)
{
    if (!g_arm_csp_wkc_gaps || !g_arm_csp_trace_count) return;
    printf("WKC gaps=%llu longest=%u final=%u limit=%d\n",
           (unsigned long long)g_arm_csp_wkc_gaps, g_arm_csp_wkc_peak,
           g_arm_csp_wkc_run, WKC_BAD_LIMIT);
    if (!g_arm_csp_wkc_run) return;
    const unsigned first_bad = (g_arm_csp_trace_next + ARM_CSP_TRACE_CYCLES -
                                g_arm_csp_wkc_run) % ARM_CSP_TRACE_CYCLES;
    const ArmCspPdoTrace &fault = g_arm_csp_trace[first_bad];
    const ec_processdata_diagt &pd = g_arm_csp_fault_process;
    printf("\nARM_CSP_WKC_FIRST_BAD cycle=%llu t_ns=%llu raw_wkc=%d/%d "
           "send_result=%d send_us=%.1f receive_us=%.1f "
           "SOEM_frames=%d valid_wkc=%d returned_wkc=%d\n",
           (unsigned long long)fault.cycle, (unsigned long long)fault.received_ns,
           fault.received_wkc, expectedWKC, fault.send_result,
           (fault.sent_ns - fault.begin_ns) / 1e3,
           (fault.received_ns - fault.sent_ns) / 1e3,
           pd.frame_count, pd.valid_wkc, pd.returned_wkc);
    for (int k = 0; k < pd.frame_count && k < EC_MAXBUF; ++k) {
        printf("  PDO frame[%d] idx=%d wait_wkc=%d rx_status=%d cmd=%d "
               "socket_send_rc=%d errno=%d\n",
               k, pd.frame_index[k], pd.wait_wkc[k], pd.rx_status[k],
               pd.rx_command[k], pd.send_rc[k], pd.send_errno[k]);
    }
    printf("  SOEM RX totals: frames=%llu other_index=%llu unclaimed_index=%llu "
           "non_ecat=%llu socket_error=%llu index_exhausted=%llu "
           "last_unclaimed_idx=%d status=%d\n",
           (unsigned long long)pd.rx_frames,
           (unsigned long long)pd.rx_other_index,
           (unsigned long long)pd.rx_unclaimed_index,
           (unsigned long long)pd.rx_non_ecat,
           (unsigned long long)pd.rx_socket_error,
           (unsigned long long)pd.index_exhausted,
           pd.last_unclaimed_index, pd.last_unclaimed_status);
    printf("  Last %u PDO cycles (relative to first bad; "
           "SDO phase 0=idle,1=read,2=write,3=verify):\n", g_arm_csp_trace_count);
    const unsigned first = (g_arm_csp_trace_next + ARM_CSP_TRACE_CYCLES -
                            g_arm_csp_trace_count) % ARM_CSP_TRACE_CYCLES;
    const ArmCspPdoTrace *prev = nullptr;
    for (unsigned n = 0; n < g_arm_csp_trace_count; ++n) {
        const ArmCspPdoTrace &t = g_arm_csp_trace[(first + n) % ARM_CSP_TRACE_CYCLES];
        const double relative_ms = ((int64_t)t.received_ns - (int64_t)fault.received_ns) / 1e6;
        const uint64_t phase_anchor = t.sdo_phase ? t.sdo_phase_ns : t.sdo_end_ns;
        const double sdo_age_ms = phase_anchor && t.received_ns >= phase_anchor ?
                                  (t.received_ns - phase_anchor) / 1e6 : -1.0;
        printf("    cycle=%llu dt=%+.3fms WKC=%d send=%d tx_us=%.1f rx_us=%.1f "
               "SDO=%u/S%d->%d phase=%d age_ms=%.3f "
               "rx+%llu other+%llu unclaimed+%llu sockerr+%llu exhausted+%llu\n",
               (unsigned long long)t.cycle, relative_ms, t.received_wkc,
               t.send_result, (t.sent_ns - t.begin_ns) / 1e3,
               (t.received_ns - t.sent_ns) / 1e3,
               t.sdo_seq, t.sdo_slave, t.sdo_target, t.sdo_phase, sdo_age_ms,
               (unsigned long long)(prev ? t.rx_frames - prev->rx_frames : 0),
               (unsigned long long)(prev ? t.rx_other_index - prev->rx_other_index : 0),
               (unsigned long long)(prev ? t.rx_unclaimed_index - prev->rx_unclaimed_index : 0),
               (unsigned long long)(prev ? t.rx_socket_error - prev->rx_socket_error : 0),
               (unsigned long long)(prev ? t.index_exhausted - prev->index_exhausted : 0));
        prev = &t;
    }
    fflush(stdout);
}
#endif

#ifdef ARM_CSP_L1_SWITCH_PROBE
static void service_l1_csp_gain_switch(void)
{
    const int wanted = g_l1_csp_kp_wanted.load(std::memory_order_acquire);
    const int applied = g_l1_csp_kp_applied.load(std::memory_order_acquire);
    if (wanted == applied || stop_is_requested()) return;
    if ((wanted != 0 && wanted != L1_CSP_PROBE_KP) ||
        (applied != 0 && applied != L1_CSP_PROBE_KP) ||
        !inOP.load(std::memory_order_acquire) ||
        !g_all_enabled.load(std::memory_order_acquire) ||
        wkc.load(std::memory_order_acquire) != expectedWKC || JOINT_SLAVES[0] != 2U) {
        printf("L1 CSP gain switch precondition failed; stopping.\n");
        stop_requested.store(1, std::memory_order_release);
        return;
    }
    const unsigned long late_before = g_cycle_late_over_1ms.load();
    const double start = now_sec();
    int16_t before = 0, after = 0;
    int size = sizeof(before);
    const int read_before = ec_SDOread(2U, KP_INDEX, KP_SUBINDEX, FALSE,
                                       &size, &before, EC_TIMEOUTRXM);
    int wrote = 0, read_after = 0;
    if (read_before > 0 && size == (int)sizeof(before) && before == applied &&
        !stop_is_requested() && wkc.load() == expectedWKC) {
        const int16_t value = (int16_t)wanted;
        g_l1_csp_kp_may_have_changed.store(1, std::memory_order_release);
        wrote = ec_SDOwrite(2U, KP_INDEX, KP_SUBINDEX, FALSE,
                            sizeof(value), &value, EC_TIMEOUTRXM);
        if (wrote > 0 && !stop_is_requested() && wkc.load() == expectedWKC) {
            size = sizeof(after);
            read_after = ec_SDOread(2U, KP_INDEX, KP_SUBINDEX, FALSE,
                                    &size, &after, EC_TIMEOUTRXM);
            if (size != (int)sizeof(after)) read_after = 0;
        }
    }
    const bool ok = read_before > 0 && wrote > 0 && read_after > 0 &&
                    before == applied && after == wanted &&
                    !stop_is_requested() && wkc.load() == expectedWKC;
    printf("L1 CSP OP Kp switch %d->%d read=%d write=%d verify=%d "
           "elapsed=%.2fms WKC=%d/%d late>=1ms +%lu %s\n",
           applied, wanted, read_before, wrote, read_after,
           (now_sec() - start) * 1000.0, wkc.load(), expectedWKC,
           g_cycle_late_over_1ms.load() - late_before, ok ? "OK" : "FAILED");
    if (!ok) {
        stop_requested.store(1, std::memory_order_release);
        return;
    }
    g_l1_csp_kp_applied.store(wanted, std::memory_order_release);
}
#endif

#ifdef ARM_GAIN_OP_ECHO_PROBE
/* Commissioning-only: exercise one OP mailbox download without changing its
 * value. The RT PDO owner continues to run; the probe has its own SOEM build
 * with protected frame-buffer status. This is not a gain-switch feature. */
static void probe_l1_op_gain_echo(void)
{
    const uint16_t slave = JOINT_SLAVES[0];
    if (ipc_cli_armed.load(std::memory_order_acquire) ||
        ipc_arm_request.load(std::memory_order_acquire) ||
        g_zero_force_enable || !g_all_enabled.load(std::memory_order_acquire) ||
        !inOP.load(std::memory_order_acquire) || stop_is_requested() ||
        wkc.load(std::memory_order_acquire) != expectedWKC || slave != 2U) {
        printf("gain echo L1 refused: require disarmed SHM, m=0, enabled servos, OP and good WKC.\n");
        return;
    }
    const unsigned long late_before =
        g_cycle_late_over_1ms.load(std::memory_order_acquire);
    const double start = now_sec();
    int16_t before = 0, after = 0;
    int size = sizeof(before);
    const int read_before = ec_SDOread(slave, KP_INDEX, KP_SUBINDEX, FALSE,
                                       &size, &before, EC_TIMEOUTRXM);
    int write_echo = 0, read_after = 0;
    if (read_before > 0 && size == (int)sizeof(before) &&
        !stop_is_requested() && wkc.load() == expectedWKC) {
        write_echo = ec_SDOwrite(slave, KP_INDEX, KP_SUBINDEX, FALSE,
                                  sizeof(before), &before, EC_TIMEOUTRXM);
        if (write_echo > 0 && !stop_is_requested() && wkc.load() == expectedWKC) {
            size = sizeof(after);
            read_after = ec_SDOread(slave, KP_INDEX, KP_SUBINDEX, FALSE,
                                    &size, &after, EC_TIMEOUTRXM);
            if (size != (int)sizeof(after)) read_after = 0;
        }
    }
    printf("L1 OP same-value 0x60FB:01: before=%d read=%d write=%d after=%d read=%d "
           "elapsed=%.2fms WKC=%d/%d late>=1ms +%lu%s\n",
           (int)before, read_before, write_echo, (int)after, read_after,
           (now_sec() - start) * 1000.0, wkc.load(), expectedWKC,
           g_cycle_late_over_1ms.load() - late_before,
           (read_before > 0 && write_echo > 0 && read_after > 0 &&
            before == after && wkc.load() == expectedWKC &&
            !stop_is_requested()) ? " ECHO_OK" : " FAILED");
    if (read_before <= 0 || write_echo <= 0 || read_after <= 0 ||
        before != after || wkc.load() != expectedWKC) {
        stop_requested.store(1, std::memory_order_release);
    }
}
#endif

/* ===================== 1 ms EtherCAT CSP 循环线程 ===================== */
// Called only between failed and subsequent exchanges. The restored PDO
// image holds the last bounded CSP references and arm gravity compensation.
// Do not advance them or repeat velocity feed-forward on missing feedback.
static void hold_wkc_gap(uint64_t now)
{
    for (uint16_t slave : JOINT_SLAVES) {
        auto *out = (outputs_t *)ec_slave[slave].outputs;
        out->velocity = 0;
    }
    // TiHu already sends zero velocity and torque in position mode.
    // Only a previously acknowledged, unexpired impedance equilibrium may
    // remain. Do not replay reset, force or an unconfirmed hand enable.
    const bool live = ipc_gate.state == robot_ipc::State::Active &&
                      now < ipc_gate.accepted.valid_until_ns &&
                      !g_dexhand_output_inhibit.load(std::memory_order_acquire);
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        const auto slave = DEXHAND_SLAVES[h];
        auto *out = (dexhand_outputs_t *)ec_slave[slave].outputs;
        const auto *in = (const dexhand_inputs_t *)ec_slave[slave].inputs;
        if (!live || !ipc_hand_pose.may_hold_impedance(h, now)) {
            *out = {};
            continue;
        }
        for (int f = 0; f < DEXHAND_FINGERS; ++f)
            if (out->finger[f].run_mode != DEXHAND_MODE_IMPEDANCE ||
                in->finger[f].run_mode != DEXHAND_MODE_IMPEDANCE)
                out->finger[f] = {};
    }
}

static void *ecat_loop(void *ptr)
{
    (void)ptr;
    set_realtime_priority();
    g_cycle_max_wake_late_ns.store(0, std::memory_order_relaxed);
    g_cycle_rebase_count.store(0, std::memory_order_relaxed);
    g_cycle_late_over_1ms.store(0, std::memory_order_relaxed);
    struct timespec next_cycle;
    unsigned bad_wkc_cycles = 0;
    char before_exchange[DEDICATED_MAPPED_BYTES];
    int tihu_follow_bad_cycles[NUM_TIHU_JOINTS] = {0};
    int tihu_current_bad_cycles[NUM_TIHU_JOINTS] = {0};
    int tihu_velocity_bad_cycles[NUM_TIHU_JOINTS] = {0};
    float tihu_velocity_bad_peak[NUM_TIHU_JOINTS] = {0.0f};
    int tihu_internal_limit_cycles[NUM_TIHU_JOINTS] = {0};
    int32_t tihu_accepted_position[NUM_TIHU_JOINTS] = {0};
    int tihu_accepted_position_valid[NUM_TIHU_JOINTS] = {0};
    double tihu_accepted_position_time[NUM_TIHU_JOINTS] = {0.0};
    int tihu_position_jump_cycles[NUM_TIHU_JOINTS] = {0};
    tihu_inputs_t tihu_jump_trace_input[NUM_TIHU_JOINTS]
                                         [TIHU_POSITION_JUMP_CONFIRM_CYCLES] = {};
    int32_t tihu_jump_trace_command[NUM_TIHU_JOINTS]
                                    [TIHU_POSITION_JUMP_CONFIRM_CYCLES] = {{0}};
    int32_t tihu_jump_trace_delta[NUM_TIHU_JOINTS]
                                  [TIHU_POSITION_JUMP_CONFIRM_CYCLES] = {{0}};
    double tihu_jump_trace_dt[NUM_TIHU_JOINTS]
                              [TIHU_POSITION_JUMP_CONFIRM_CYCLES] = {{0.0}};
    float tihu_request_snapshot[NUM_TIHU_JOINTS] = {0.0f};
    int tihu_target_enable_snapshot = 0;
    int commissioning_complete = 0;
    int startup_fault_recovery_complete = 0;
    int startup_fault_recovery_cycles = 0;
    int startup_fault_free_cycles = 0;
    int startup_fault_recovery_reported = 0;
    int startup_fault_recovery_saw_fault = 0;
    dexhand_command_snapshot_t dexhand_command_snapshot = {};
    dexhand_cycle_runtime_t dexhand_cycle_runtime = {};
    int dexhand_fault_cycles[NUM_DEXHANDS][DEXHAND_FINGERS] = {{0}};
    (void)read_dexhand_command(&dexhand_command_snapshot);
    int tihu_official_enable_cycle = 0;
    int tihu_official_last_phase = -1;
    int tihu_official_phase_grace_cycles = 0;
    int tihu_official_phase_rebase_used[NUM_TIHU_JOINTS] = {0};
    int32_t tihu_official_hold_counts[NUM_TIHU_JOINTS] = {0};
    int tihu_official_hold_valid[NUM_TIHU_JOINTS] = {0};
    /* 抱闸随 Operation Enabled 打开，而调试阶段的目标位置一直跟随实测，误差恒为 0，
     * 位置环因此始终不发力——外力矩在这几秒里可以自由推动关节（实测 T2 每次开机
     * 台阶式偏移）。一旦驱动器报 Operation Enabled 就锁住目标，让位置环从抱闸打开
     * 的同一刻起就保持。坐标重定仍由既有的每阶段一次重定机制处理：重定被接受时
     * 解锁一次，下个周期按新坐标重新锁。 */
    int tihu_official_hold_latched[NUM_TIHU_JOINTS] = {0};
#ifdef ARM_CSP_ALL_SWITCH_PROBE
    robot_ipc::AccelLimitedProfile tihu_motion[NUM_TIHU_JOINTS]{};
#endif

    /* Do not touch the SOEM socket until the startup thread releases PDO
     * ownership on a 1 ms boundary.  While the setup above runs, the startup
     * thread keeps transmitting the same disabled/zero TiHu PDO image. */
    g_ecat_thread_ready.store(1, std::memory_order_release);
    while (keep_running && !stop_is_requested() &&
           !g_ecat_thread_go.load(std::memory_order_acquire)) {
        const struct timespec handoff_wait = {0, 50000L};
        nanosleep(&handoff_wait, NULL);
    }
    if (!keep_running || stop_is_requested()) {
        g_ecat_thread_active.store(0, std::memory_order_release);
        return NULL;
    }

    clock_gettime(CLOCK_MONOTONIC, &next_cycle);
    g_ecat_thread_active.store(1, std::memory_order_release);

    while (keep_running && !stop_is_requested())
    {
        ipc_begin_ns = robot_ipc::monotonic_ns();
        if (ipc_last_period_ns) {
            const auto period = ipc_begin_ns - ipc_last_period_ns;
            ipc_feedback.max_period_ns = std::max(ipc_feedback.max_period_ns, period);
            if (period > 1500000ULL) ++ipc_feedback.overrun_count;
        }
        ipc_last_period_ns = ipc_begin_ns;
        ++ipc_feedback.cycle_count;
        double t_now = now_sec();

        if (bad_wkc_cycles) {
            const auto now = ipc_gate.running() ? ipc_poll_gate(false) : ipc_begin_ns;
            if (stop_is_requested()) break;
            hold_wkc_gap(now);
        }
        // SOEM copies a returned LRW into IOmap before validating the total
        // WKC. Save the exact pre-exchange image, including the input region
        // used by shutdown. Startup verifies this fixed mapping size.
        memcpy(before_exchange, IOmap, sizeof(before_exchange));
#ifdef ARM_CSP_ALL_SWITCH_PROBE
        const int pdo_send_result = ec_send_processdata();
        const uint64_t pdo_sent_ns = robot_ipc::monotonic_ns();
        const int pdo_received_wkc = ec_receive_processdata(EC_TIMEOUTRET);
        const uint64_t pdo_received_ns = robot_ipc::monotonic_ns();
        wkc = pdo_received_wkc;
        ArmCspPdoTrace &trace = g_arm_csp_trace[g_arm_csp_trace_next];
        trace.cycle = ipc_feedback.cycle_count;
        trace.begin_ns = ipc_begin_ns;
        trace.sent_ns = pdo_sent_ns;
        trace.received_ns = pdo_received_ns;
        trace.send_result = pdo_send_result;
        trace.received_wkc = pdo_received_wkc;
        trace.sdo_seq = g_arm_csp_sdo_seq.load(std::memory_order_relaxed);
        trace.sdo_phase = g_arm_csp_sdo_phase.load(std::memory_order_acquire);
        trace.sdo_slave = g_arm_csp_sdo_slave.load(std::memory_order_relaxed);
        trace.sdo_target = g_arm_csp_sdo_target.load(std::memory_order_relaxed);
        trace.sdo_start_ns = g_arm_csp_sdo_start_ns.load(std::memory_order_relaxed);
        trace.sdo_phase_ns = g_arm_csp_sdo_phase_ns.load(std::memory_order_relaxed);
        trace.sdo_end_ns = g_arm_csp_sdo_end_ns.load(std::memory_order_relaxed);
        trace.rx_frames = __atomic_load_n(&ecx_port.diag_rx_frames, __ATOMIC_RELAXED);
        trace.rx_other_index = __atomic_load_n(&ecx_port.diag_rx_other_index, __ATOMIC_RELAXED);
        trace.rx_unclaimed_index = __atomic_load_n(&ecx_port.diag_rx_unclaimed_index, __ATOMIC_RELAXED);
        trace.rx_socket_error = __atomic_load_n(&ecx_port.diag_rx_socket_error, __ATOMIC_RELAXED);
        trace.index_exhausted = __atomic_load_n(&ecx_port.diag_index_exhausted, __ATOMIC_RELAXED);
        g_arm_csp_trace_next = (g_arm_csp_trace_next + 1) % ARM_CSP_TRACE_CYCLES;
        if (g_arm_csp_trace_count < ARM_CSP_TRACE_CYCLES) ++g_arm_csp_trace_count;
#else
        ec_send_processdata();
        const int pdo_received_wkc = ec_receive_processdata(EC_TIMEOUTRET);
        wkc = pdo_received_wkc;
#endif

        if (pdo_received_wkc != expectedWKC) {
            memcpy(IOmap, before_exchange, sizeof(before_exchange));
            ++bad_wkc_cycles;
#ifdef ARM_CSP_ALL_SWITCH_PROBE
            if (bad_wkc_cycles == 1) {
                ecx_get_processdata_diag(&g_arm_csp_fault_process);
                ++g_arm_csp_wkc_gaps;
            }
            g_arm_csp_wkc_peak = std::max(g_arm_csp_wkc_peak, bad_wkc_cycles);
#endif
#ifdef ARM_CSP_MBX_SLICED_PROBE
            g_arm_csp_sliced_clean = 0;
#endif
            if (bad_wkc_cycles >= WKC_BAD_LIMIT) {
                ipc_feedback.ready = 0;
                ipc_stop(robot_ipc::Error::Wkc, "EtherCAT 连续工作计数异常");
                // The common exit publishes Stopped before shutdown PDOs.
                break;
            }
            // Never credit a gap as a fault-free commissioning sample.
            startup_fault_free_cycles = 0;
            if (!keep_running || stop_is_requested()) break;
            // No new feedback timestamp, command, interpolation, DC integral
            // or mailbox step. The next exchange keeps the normal cadence.
            sleep_next_period(&next_cycle);
            continue;
        }
        bad_wkc_cycles = 0;
        update_dc_clock_correction();

        publish_tihu_feedback();
        publish_arm_feedback();
        publish_dexhand_feedback();
        ipc_prepare(robot_ipc::monotonic_ns());
        if (stop_is_requested()) break;

        /* This stage is deliberately outside the normal arm/TiHu control
         * state machines.  A prior loss of cyclic PDO can leave 0x603F=0x7500
         * latched; the original official-startup branch rejected that Fault
         * before cia402_next_controlword() could emit a reset.  Here the only
         * nonzero control bit is Fault Reset, and every position target tracks
         * the feedback sampled in this same coherent PDO cycle. */
        if (!startup_fault_recovery_complete) {
            int fault_axis_count = 0;
            int recovery_io_valid = 1;

            for (int j = 0; j < NUM_JOINTS; ++j) {
                const uint16_t slave = JOINT_SLAVES[j];
                outputs_t *out = (outputs_t *)ec_slave[slave].outputs;
                inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
                if (!out || !in) {
                    recovery_io_valid = 0;
                    continue;
                }

                const int fault = (in->statusword & 0x0008U) != 0U;
                if (fault) ++fault_axis_count;
                out->controlword = fault ? 0x0080U : 0x0000U;
                out->mode_op = MODE_CSP;
                out->position = in->position;
                out->velocity = 0;
                out->torque = 0;
                g_cmd_pos_deg[j] = counts_to_deg(in->position);
                g_cmd_counts[j] = in->position;
                g_target_counts[j] = in->position;
                g_hold_raw[j] = in->position;
                g_hold_raw_valid[j] = 0;
                g_axis_enabled[j] = 0;
            }

            for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
                const uint16_t slave = TIHU_SLAVES[j];
                tihu_outputs_t *out =
                    (tihu_outputs_t *)ec_slave[slave].outputs;
                tihu_inputs_t *in =
                    (tihu_inputs_t *)ec_slave[slave].inputs;
                if (!out || !in) {
                    recovery_io_valid = 0;
                    continue;
                }

                const int fault = (in->statusword & 0x0008U) != 0U;
                if (fault) ++fault_axis_count;
                tihu_set_kp(out, 0.0f);
                tihu_set_kd(out, 0.0f);
                out->position = in->position;
                tihu_set_target_vel_rad_s(out, 0.0f);
                tihu_set_target_torque(out, 0.0f);
                out->mode_op = 0;
                out->reserved = 0;
                /* TiHu's documented reset command retains shutdown bits. */
                out->controlword = fault ? 0x0086U : 0x0000U;
                g_tihu_axis_enabled[j].store(0, std::memory_order_relaxed);
            }

            write_all_dexhands_disabled();
            g_all_enabled.store(0, std::memory_order_relaxed);
            g_tihu_all_enabled.store(0, std::memory_order_relaxed);

            if (!recovery_io_valid) {
                printf("\n启动故障恢复失败：一个或多个伺服PDO指针为空。\n");
                g_tihu_quick_stop.store(1, std::memory_order_relaxed);
                g_any_fault = 1;
                stop_requested.store(1, std::memory_order_relaxed);
            } else if (fault_axis_count > 0) {
                startup_fault_recovery_saw_fault = 1;
                startup_fault_free_cycles = 0;
                if (!startup_fault_recovery_reported) {
                    printf("\n启动故障恢复：检测到%d个轴带CiA402 Fault；"
                           "双臂发送0x0080、TiHu发送0x0086，"
                           "所有轴保持禁用并跟随反馈位置。\n",
                           fault_axis_count);
                    for (int j = 0; j < NUM_JOINTS; ++j) {
                        const inputs_t *in = (const inputs_t *)
                            ec_slave[JOINT_SLAVES[j]].inputs;
                        if (in && (in->statusword & 0x0008U)) {
                            printf("  %s/S%u sw=0x%04X\n", JOINT_LABELS[j],
                                   JOINT_SLAVES[j], in->statusword);
                        }
                    }
                    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
                        const tihu_inputs_t *in = (const tihu_inputs_t *)
                            ec_slave[TIHU_SLAVES[j]].inputs;
                        if (in && (in->statusword & 0x0008U)) {
                            printf("  %s/S%u sw=0x%04X\n", TIHU_LABELS[j],
                                   TIHU_SLAVES[j], in->statusword);
                        }
                    }
                    startup_fault_recovery_reported = 1;
                }
            } else {
                ++startup_fault_free_cycles;
                if (startup_fault_free_cycles >=
                    STARTUP_FAULT_FREE_CONFIRM_CYCLES) {
                    startup_fault_recovery_complete = 1;
                    if (startup_fault_recovery_saw_fault) {
                        printf("启动故障恢复完成：18轴已连续%dms无Fault；"
                               "现在从第1阶段开始执行TiHu官方启动流程。\n",
                               STARTUP_FAULT_FREE_CONFIRM_CYCLES);
                    } else {
                        printf("启动故障检查通过：18轴无锁存Fault；"
                               "现在开始TiHu官方启动流程。\n");
                    }
                }
            }

            ++startup_fault_recovery_cycles;
            if (!startup_fault_recovery_complete &&
                startup_fault_recovery_cycles >=
                    STARTUP_FAULT_RECOVERY_TIMEOUT_CYCLES) {
                printf("\n启动故障恢复超时：%dms后仍有轴处于Fault，"
                       "拒绝使能。当前状态：\n",
                       STARTUP_FAULT_RECOVERY_TIMEOUT_CYCLES);
                for (int j = 0; j < NUM_JOINTS; ++j) {
                    const inputs_t *in = (const inputs_t *)
                        ec_slave[JOINT_SLAVES[j]].inputs;
                    if (in && (in->statusword & 0x0008U)) {
                        printf("  %s/S%u sw=0x%04X\n", JOINT_LABELS[j],
                               JOINT_SLAVES[j], in->statusword);
                    }
                }
                for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
                    const tihu_inputs_t *in = (const tihu_inputs_t *)
                        ec_slave[TIHU_SLAVES[j]].inputs;
                    if (in && (in->statusword & 0x0008U)) {
                        printf("  %s/S%u sw=0x%04X\n", TIHU_LABELS[j],
                               TIHU_SLAVES[j], in->statusword);
                    }
                }
                g_tihu_quick_stop.store(1, std::memory_order_relaxed);
                g_any_fault = 1;
                stop_requested.store(1, std::memory_order_relaxed);
            }

            sleep_next_period(&next_cycle);
            continue;
        }

        int32_t ee_target_raw[NUM_JOINTS] = {0};
        int ee_target_valid = 0;

        const int tihu_official_startup_active =
            tihu_official_enable_cycle < TIHU_OFFICIAL_ENABLE_MASTER_CYCLES;
        const int tihu_official_phase = tihu_official_startup_active ?
            tihu_official_enable_cycle / TIHU_OFFICIAL_PHASE_MASTER_CYCLES :
            TIHU_OFFICIAL_ENABLE_PHASES;

        if (tihu_official_phase != tihu_official_last_phase) {
            if (tihu_official_last_phase >= 0 &&
                tihu_official_last_phase < TIHU_OFFICIAL_ENABLE_PHASES &&
                validate_tihu_official_phase(tihu_official_last_phase) != 0) {
                g_tihu_quick_stop = 1;
                stop_requested = 1;
                break;
            }
            if (tihu_official_startup_active) {
                g_tihu_official_phase_report.store(
                    tihu_official_phase, std::memory_order_release);
                tihu_official_phase_grace_cycles = 20;
                for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
                    tihu_official_phase_rebase_used[j] = 0;
                }
            } else {
                g_tihu_official_phase_report.store(
                    TIHU_OFFICIAL_ENABLE_PHASES, std::memory_order_release);
                /* The TiHu-only commissioning delay is 20 s.  Restart the
                 * arm gravity ramp here so enabling the arms cannot apply a
                 * fully-ramped feed-forward step in a single cycle. */
                g_gravity_t0_sec = now_sec();
                g_gravity_ff_ramp = 0.0;
            }
            tihu_official_last_phase = tihu_official_phase;
        }

        /* During the seven documented TiHu commissioning phases both arms are
         * deliberately disabled, so gravity, torque-bias and EE-admittance
         * results cannot be used.  Skipping these Pinocchio/control passes
         * keeps the commissioning PDO stream at the proven 1 kHz cadence.
         * On the first post-commissioning cycle the gravity ramp has already
         * been reset above, preventing a feed-forward step. */
        if (!tihu_official_startup_active)
        {
            update_gravity_ff_from_actual(t_now);
            zero_force_bias_update_sample();
            ee_target_valid = compute_ee_admittance_targets_raw(ee_target_raw);
        }

        int all_enabled = 1;
        int any_fault = 0;

        for (int j = 0; j < NUM_JOINTS; j++) {
            uint16_t slave = JOINT_SLAVES[j];
            outputs_t *out = (outputs_t *)ec_slave[slave].outputs;
            inputs_t  *in  = (inputs_t  *)ec_slave[slave].inputs;

            if (!out || !in) {
                all_enabled = 0;
                continue;
            }

            /* Keep both arms disabled throughout all seven TiHu startup
             * phases so their power stages cannot affect commissioning. */
            if (tihu_official_startup_active) {
                out->controlword = 0x0000;
                out->mode_op = MODE_CSP;
                out->position = in->position;
                out->velocity = 0;
                out->torque = 0;
                g_axis_enabled[j] = 0;
                all_enabled = 0;
                if (cia402_is_operation_enabled(in->statusword) ||
                    (in->statusword & 0x0008U)) {
                    printf("\n启动安全检查失败: %s/S%u sw=0x%04X，"
                           "TiHu官方阶段期间双臂必须disabled且无Fault。\n",
                           JOINT_LABELS[j], slave, in->statusword);
                    if (in->statusword & 0x0008U) any_fault = 1;
                    g_tihu_quick_stop = 1;
                    stop_requested = 1;
                }
                continue;
            }

            uint16_t sw = in->statusword;
            uint16_t cw = cia402_next_controlword(sw);

            if (commissioning_complete && !cia402_is_operation_enabled(sw)) {
                printf("\nCiA402 safety stop: %s/S%u left Operation-enabled (sw=0x%04X)\n",
                       JOINT_LABELS[j], slave, sw);
                g_tihu_quick_stop = 1;
                stop_requested = 1;
                if (sw & 0x0008) any_fault = 1;
                out->position = in->position;
                out->velocity = 0;
                out->torque = 0;
                out->controlword = 0x0002;
                out->mode_op = MODE_CSP;
                all_enabled = 0;
                continue;
            }

            if (sw & 0x0008) {
                any_fault = 1;
                g_tihu_quick_stop = 1;
                stop_requested = 1;
            }

            out->mode_op     = MODE_CSP;
            out->controlword = cw;
            out->velocity    = (ee_target_valid && EE_CSP_VELOCITY_FF_ENABLE) ? g_ee_target_velocity_raw[j] : 0;
            out->torque      = g_torque_ff_raw[j];

            if (!cia402_is_operation_enabled(sw)) {
                out->position = in->position;
                out->torque   = 0;
                g_cmd_pos_deg[j] = counts_to_deg(in->position);
                g_cmd_counts[j] = in->position;
                g_target_counts[j] = in->position;
                g_hold_raw[j] = in->position;
                g_hold_raw_valid[j] = 0;
                g_axis_enabled[j] = 0;
                all_enabled = 0;
                continue;
            }

            if (!g_axis_enabled[j]) {
                g_cmd_pos_deg[j] = counts_to_deg(in->position);
                g_cmd_counts[j] = in->position;
                g_target_counts[j] = in->position;
                g_hold_raw[j] = in->position;
                g_hold_raw_valid[j] = 1;
                g_axis_enabled[j] = 1;
            }

            if (joint_is_drag_mode(j)) {
                int32_t target_raw = in->position;
                if (g_ee_admit_enable && ee_target_valid) {
                    target_raw = ee_target_raw[j];
                } else {
                    target_raw = compute_zero_force_target_raw(j, in);
                }

                out->position = target_raw;
                out->torque   = ((GRAVITY_APPLY_MASK >> j) & 0x01) ? g_torque_ff_raw[j] : 0;
                g_cmd_pos_deg[j] = counts_to_deg(target_raw);
                g_cmd_counts[j] = target_raw;
                g_target_counts[j] = target_raw;
            } else {
                int32_t target_raw = g_hold_raw_valid[j] ? g_hold_raw[j] : in->position;

                out->position = target_raw;
                out->torque   = ((GRAVITY_APPLY_MASK >> j) & 0x01) ? g_torque_ff_raw[j] : 0;
                g_cmd_pos_deg[j] = counts_to_deg(target_raw);
                g_cmd_counts[j] = target_raw;
                g_target_counts[j] = target_raw;
            }
            ipc_apply_arm(j, in, out);
        }
#ifdef ARM_CSP_MBX_SLICED_PROBE
        arm_csp_motion_trace_rt(robot_ipc::monotonic_ns());
#endif

        (void)read_tihu_command(tihu_request_snapshot, &tihu_target_enable_snapshot);
        int tihu_all_enabled = 1;
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            uint16_t slave = TIHU_SLAVES[j];
            tihu_outputs_t *out = (tihu_outputs_t *)ec_slave[slave].outputs;
            tihu_inputs_t  *in  = (tihu_inputs_t  *)ec_slave[slave].inputs;
            if (!out || !in) {
                tihu_all_enabled = 0;
                all_enabled = 0;
                continue;
            }

            float actual_pos_rad = tihu_actual_pos_rad(in);
            const float actual_current_a = tihu_actual_current_a(in);
            const int32_t velocity_raw = in->velocity;
            float position_diff_vel_rad_s = 0.0f;
            int position_sample_accepted = 1;
            const double position_dt_sec = tihu_accepted_position_valid[j] ?
                t_now - tihu_accepted_position_time[j] : 0.0;
            if (!tihu_accepted_position_valid[j] ||
                position_dt_sec < 0.0002 || position_dt_sec > 0.0500) {
                tihu_accepted_position[j] = in->position;
                tihu_accepted_position_valid[j] = 1;
                tihu_accepted_position_time[j] = t_now;
                tihu_position_jump_cycles[j] = 0;
            } else {
                const int32_t delta_counts = tihu_position_delta_counts(
                    in->position, tihu_accepted_position[j]);
                const int64_t max_plausible_delta = (int64_t)ceil(
                    TIHU_EMERGENCY_MAX_VEL_RAD_S *
                    TIHU_ENCODER_COUNTS_PER_RAD * position_dt_sec) +
                    TIHU_POSITION_JUMP_MARGIN_COUNTS;
                if (llabs((long long)delta_counts) > max_plausible_delta) {
                    if (tihu_official_startup_active &&
                        tihu_official_phase_grace_cycles > 0 &&
                        !tihu_official_phase_rebase_used[j]) {
                        printf("\n[TiHu startup coordinate rebase] phase %d: "
                               "%s/S%u %+d -> %+d (delta=%+d, 0x606C_raw=%+d)\n",
                               tihu_official_phase + 1, TIHU_LABELS[j], slave,
                               tihu_accepted_position[j], in->position,
                               delta_counts, velocity_raw);
                        tihu_accepted_position[j] = in->position;
                        tihu_accepted_position_time[j] = t_now;
                        tihu_position_jump_cycles[j] = 0;
                        tihu_official_phase_rebase_used[j] = 1;
                        /* 坐标换了，锁存的目标已经指向旧坐标；解锁让它按新坐标
                         * 重新锁，否则下一周期会以重定量为幅度跳一下。 */
                        tihu_official_hold_latched[j] = 0;
                    } else
                    {
                        const int trace_index = std::min(
                            tihu_position_jump_cycles[j],
                            TIHU_POSITION_JUMP_CONFIRM_CYCLES - 1);
                        tihu_jump_trace_input[j][trace_index] = *in;
                        tihu_jump_trace_command[j][trace_index] = out->position;
                        tihu_jump_trace_delta[j][trace_index] = delta_counts;
                        tihu_jump_trace_dt[j][trace_index] = position_dt_sec;
                        position_sample_accepted = 0;
                        ++tihu_position_jump_cycles[j];
                        actual_pos_rad = (float)(
                            (double)tihu_accepted_position[j] /
                            TIHU_ENCODER_COUNTS_PER_RAD);
                        if (tihu_position_jump_cycles[j] >=
                            TIHU_POSITION_JUMP_CONFIRM_CYCLES) {
                            if (!g_tihu_quick_stop) {
                                const double velocity_out_deg_s =
                                    tihu_606c_to_output_deg_s(j, velocity_raw);
                                printf("\nTiHu position-feedback discontinuity stop: "
                                       "%s/S%u accepted=%+d sample=%+d delta=%+d "
                                       "dt=%.3fms 0x606C_raw=%+d "
                                       "606C_out=%+.3fdeg/s, %d bad samples\n",
                                       TIHU_LABELS[j], slave,
                                       tihu_accepted_position[j], in->position,
                                       delta_counts, position_dt_sec * 1000.0,
                                       velocity_raw, velocity_out_deg_s,
                                       tihu_position_jump_cycles[j]);
                                if (tihu_official_startup_active) {
                                    printf("  startup context: phase=%d/%d "
                                           "phase_cycle=%d/%d mode=%d cw=0x%04X\n",
                                           tihu_official_phase + 1,
                                           TIHU_OFFICIAL_ENABLE_PHASES,
                                           tihu_official_enable_cycle %
                                               TIHU_OFFICIAL_PHASE_MASTER_CYCLES,
                                           TIHU_OFFICIAL_PHASE_MASTER_CYCLES,
                                           (int)TIHU_OFFICIAL_MODES[
                                               tihu_official_phase],
                                           TIHU_OFFICIAL_CONTROLWORDS[
                                               tihu_official_phase]);
                                }
                                printf("  rejected-frame trace (PDO bytes are "
                                       "6041/6064/606C/6077/6061/pad):\n");
                                for (int n = 0;
                                     n < TIHU_POSITION_JUMP_CONFIRM_CYCLES;
                                     ++n) {
                                    const tihu_inputs_t *trace =
                                        &tihu_jump_trace_input[j][n];
                                    printf("    #%d dt=%.3fms sw=0x%04X pos=%+d "
                                           "delta=%+d 606C=%+d "
                                           "606C_out=%+.3fdeg/s iq=%+d mode=%d "
                                           "last607A=%+d PDO=",
                                           n + 1,
                                           tihu_jump_trace_dt[j][n] * 1000.0,
                                           trace->statusword, trace->position,
                                           tihu_jump_trace_delta[j][n],
                                           trace->velocity,
                                           tihu_606c_to_output_deg_s(
                                               j, trace->velocity),
                                           trace->torque,
                                           (int)trace->mode_display,
                                           tihu_jump_trace_command[j][n]);
                                    const uint8_t *raw =
                                        (const uint8_t *)trace;
                                    for (size_t b = 0; b < sizeof(*trace); ++b) {
                                        printf("%02X%s", raw[b],
                                               b + 1 == sizeof(*trace) ? "" : " ");
                                    }
                                    printf("\n");
                                }
                            }
                            g_tihu_quick_stop = 1;
                            stop_requested = 1;
                        }
                    }
                } else {
                    position_diff_vel_rad_s = (float)(
                        (double)delta_counts / TIHU_ENCODER_COUNTS_PER_RAD /
                        position_dt_sec);
                    tihu_accepted_position[j] = in->position;
                    tihu_accepted_position_time[j] = t_now;
                    tihu_position_jump_cycles[j] = 0;
                }
            }
            /* Never expose a rejected position sample to the command mailbox
             * or the CSP lead limiter. */
            g_tihu_feedback_position_counts[j].store(
                tihu_accepted_position[j], std::memory_order_relaxed);
            g_tihu_feedback_pos_rad[j].store(actual_pos_rad,
                                             std::memory_order_relaxed);
            g_tihu_feedback_valid[j].store(position_sample_accepted,
                                           std::memory_order_relaxed);
            g_tihu_feedback_posdiff_vel_deg_s[j].store(
                position_diff_vel_rad_s * (float)(180.0 / M_PI),
                std::memory_order_relaxed);
            /* 0x606C's engineering unit is not established by the position
             * scale documentation.  Use measured delta(0x6064)/delta(t) for
             * motion safety and keep 0x606C raw as a diagnostic channel. */
            const float safety_vel_rad_s = position_diff_vel_rad_s;
            const int feedback_valid = std::isfinite(actual_pos_rad) &&
                                       std::isfinite(safety_vel_rad_s) &&
                                       std::isfinite(actual_current_a);
            const float abs_vel_rad_s = fabsf(safety_vel_rad_s);
            if (!feedback_valid) {
                if (!g_tihu_quick_stop) {
                    printf("\nTiHu safety stop: %s/S%u non-finite feedback "
                           "pos=%g diff_rad_s=%g 606C_raw=%+d current=%g\n",
                           TIHU_LABELS[j], slave, actual_pos_rad,
                           safety_vel_rad_s, velocity_raw, actual_current_a);
                }
                g_tihu_quick_stop = 1;
                stop_requested = 1;
            } else if (abs_vel_rad_s > TIHU_EMERGENCY_MAX_VEL_RAD_S) {
                if (!g_tihu_quick_stop) {
                    printf("\nTiHu emergency velocity stop: %s/S%u "
                           "dpos_vel=%+.3frad/s 0x606C_raw=%+d > %.3frad/s\n",
                           TIHU_LABELS[j], slave, safety_vel_rad_s, velocity_raw,
                           TIHU_EMERGENCY_MAX_VEL_RAD_S);
                }
                g_tihu_quick_stop = 1;
                stop_requested = 1;
            } else if (abs_vel_rad_s > TIHU_MAX_VEL_RAD_S) {
                ++tihu_velocity_bad_cycles[j];
                if (abs_vel_rad_s > tihu_velocity_bad_peak[j]) {
                    tihu_velocity_bad_peak[j] = abs_vel_rad_s;
                }
                if (tihu_velocity_bad_cycles[j] >= TIHU_VEL_CONFIRM_CYCLES) {
                    if (!g_tihu_quick_stop) {
                        printf("\nTiHu confirmed velocity stop: %s/S%u "
                               "dpos_vel=%+.3frad/s peak=%.3frad/s 0x606C_raw=%+d, "
                               ">%0.3frad/s for %d cycles\n",
                               TIHU_LABELS[j], slave, safety_vel_rad_s,
                               tihu_velocity_bad_peak[j], velocity_raw,
                               TIHU_MAX_VEL_RAD_S,
                               tihu_velocity_bad_cycles[j]);
                    }
                    g_tihu_quick_stop = 1;
                    stop_requested = 1;
                }
            } else {
                tihu_velocity_bad_cycles[j] = 0;
                tihu_velocity_bad_peak[j] = 0.0f;
            }

            if (tihu_official_startup_active) {
                out->controlword = g_tihu_quick_stop ? 0x0002 :
                    TIHU_OFFICIAL_CONTROLWORDS[tihu_official_phase];
                /* Dual-encoder variants can change the 0x6064 coordinate at
                 * a CiA402 phase boundary.  Keep 0x607A coincident with every
                 * accepted position throughout commissioning, then retain
                 * the final phase-7 sample as the immutable startup hold. */
                if (feedback_valid && position_sample_accepted &&
                    !tihu_official_hold_latched[j]) {
                    tihu_official_hold_counts[j] =
                        tihu_accepted_position[j];
                    tihu_official_hold_valid[j] = 1;
                    /* 使能即抱闸打开：就在这一刻定住目标，不再跟随。 */
                    if (g_tihu_brake_hold && cia402_is_operation_enabled(in->statusword)) {
                        tihu_official_hold_latched[j] = 1;
                        g_tihu_latch_counts[j].store(tihu_official_hold_counts[j],
                                                     std::memory_order_relaxed);
                        g_tihu_latch_valid[j].store(1, std::memory_order_relaxed);
                    }
                }
                out->position = tihu_official_hold_valid[j] ?
                    tihu_official_hold_counts[j] :
                    tihu_accepted_position[j];
                out->velocity = 0;
                out->torque = 0;
                out->mode_op = TIHU_OFFICIAL_MODES[tihu_official_phase];
                out->reserved = 0;
                g_tihu_axis_enabled[j] = 0;
                tihu_all_enabled = 0;
                all_enabled = 0;
                continue;
            }

            uint16_t sw = in->statusword;
            uint16_t cw = g_tihu_quick_stop ? 0x0002 : tihu_next_controlword(sw);
            if (commissioning_complete && !cia402_is_operation_enabled(sw)) {
                printf("\nCiA402 safety stop: %s/S%u left Operation-enabled (sw=0x%04X)\n",
                       TIHU_LABELS[j], slave, sw);
                g_tihu_quick_stop = 1;
                stop_requested = 1;
                if (sw & 0x0008) any_fault = 1;
                tihu_set_kp(out, 0.0f);
                tihu_set_kd(out, 0.0f);
                tihu_set_target_pos_rad(out, std::isfinite(actual_pos_rad) ? actual_pos_rad : 0.0f);
                tihu_set_target_vel_rad_s(out, 0.0f);
                tihu_set_target_torque(out, 0.0f);
                out->controlword = 0x0002;
                tihu_all_enabled = 0;
                all_enabled = 0;
                continue;
            }
            if (sw & 0x0008) {
                any_fault = 1;
                g_tihu_quick_stop = 1;
                stop_requested = 1;
            }

            out->controlword = cw;
            tihu_set_target_vel_rad_s(out, 0.0f);
            tihu_set_target_torque(out, 0.0f);

            if (!feedback_valid || !cia402_is_operation_enabled(sw)) {
#ifdef ARM_CSP_ALL_SWITCH_PROBE
                tihu_motion[j].reset();
#endif
                tihu_set_kp(out, 0.0f);
                tihu_set_kd(out, 0.0f);
                tihu_set_target_pos_rad(out, feedback_valid ? actual_pos_rad : 0.0f);
                g_tihu_axis_enabled[j] = 0;
                tihu_all_enabled = 0;
                all_enabled = 0;
                continue;
            }

            if (!g_tihu_axis_enabled[j].load(std::memory_order_relaxed)) {
                const float startup_hold_rad = tihu_official_hold_valid[j] ?
                    (float)((double)tihu_official_hold_counts[j] /
                            TIHU_ENCODER_COUNTS_PER_RAD) : actual_pos_rad;
                g_tihu_zero_rad[j] = startup_hold_rad;
                g_tihu_cmd_rad[j] = startup_hold_rad;
#ifdef ARM_CSP_ALL_SWITCH_PROBE
                tihu_motion[j].reset();
#endif
                g_tihu_axis_enabled[j] = 1;
            }

            float cmd_rad = g_tihu_cmd_rad[j].load(std::memory_order_relaxed);
            const float follow_err_deg = fabsf(cmd_rad - actual_pos_rad) * (float)(180.0 / M_PI);
            // Compare against the same float endpoints as the 10 degree lead clamp.
            // Recomputing the gap in degrees can round a saturated command down.
            const float follow_limit_rad = TIHU_MAX_FOLLOW_ERR_DEG[j] * (float)(M_PI / 180.0);
            if (cmd_rad >= actual_pos_rad + follow_limit_rad ||
                cmd_rad <= actual_pos_rad - follow_limit_rad) {
                ++tihu_follow_bad_cycles[j];
            } else {
                tihu_follow_bad_cycles[j] = 0;
            }
            if (tihu_joint_motion_safety_configured(j) &&
                fabsf(actual_current_a) > TIHU_MAX_CURRENT_A[j]) {
                ++tihu_current_bad_cycles[j];
            } else {
                tihu_current_bad_cycles[j] = 0;
            }
            if (tihu_follow_bad_cycles[j] >= TIHU_SAFETY_CONFIRM_CYCLES ||
                tihu_current_bad_cycles[j] >= TIHU_SAFETY_CONFIRM_CYCLES) {
                printf("\nTiHu safety stop: %s/S%u follow=%.3fdeg current=%.3fA\n",
                       TIHU_LABELS[j], slave, follow_err_deg, actual_current_a);
                g_tihu_quick_stop = 1;
                stop_requested = 1;
            }

            /* Commands are stored as offsets from the immutable startup hold
             * point.  The dedicated commissioning build only publishes such
             * offsets after converting a calibrated mechanical target. */
            float offset_deg = tihu_target_enable_snapshot ? tihu_request_snapshot[j] : 0.0f;
            offset_deg = std::max(-TIHU_MAX_OFFSET_DEG[j],
                                  std::min(TIHU_MAX_OFFSET_DEG[j], offset_deg));
            float requested_rad = g_tihu_zero_rad[j].load(std::memory_order_relaxed) +
                                  offset_deg * (float)(M_PI / 180.0);
            if (tihu_target_enable_snapshot) {
                const int32_t requested_raw = (int32_t)llround(
                    (double)requested_rad * TIHU_ENCODER_COUNTS_PER_RAD);
                const double requested_mech_deg =
                    tihu_raw_to_mech_deg(j, requested_raw);
                if (!std::isfinite(requested_mech_deg) ||
                    requested_mech_deg < (double)TIHU_MANUAL_MIN_MECH_DEG[j] - TIHU_MANUAL_HOLD_MARGIN_DEG ||
                    requested_mech_deg > (double)TIHU_MANUAL_MAX_MECH_DEG[j] + TIHU_MANUAL_HOLD_MARGIN_DEG) {
                    if (!g_tihu_quick_stop) {
                        printf("\nTiHu command safety stop: %s/S%u requested mechanical "
                               "angle=%gdeg outside [%.1f, %.1f]deg\n",
                               TIHU_LABELS[j], slave, requested_mech_deg,
                               TIHU_MANUAL_MIN_MECH_DEG[j],
                               TIHU_MANUAL_MAX_MECH_DEG[j]);
                    }
                    g_tihu_quick_stop = 1;
                    stop_requested = 1;
                    requested_rad = actual_pos_rad;
                }
            }
            if (g_tihu_soft_limit_valid[j]) {
                const double margin = TIHU_SOFT_LIMIT_MARGIN_DEG *
                    TIHU_ENCODER_COUNTS_PER_REV / 360.0;
                const double lo = (g_tihu_soft_min_counts[j] + margin) / TIHU_ENCODER_COUNTS_PER_RAD;
                const double hi = (g_tihu_soft_max_counts[j] - margin) / TIHU_ENCODER_COUNTS_PER_RAD;
                if (lo < hi) {
                    const float limited = (float)std::max(lo, std::min(hi, (double)requested_rad));
                    if (limited != requested_rad &&
                        g_tihu_soft_limit_reported[j].exchange(1, std::memory_order_relaxed) == 0) {
                        printf("\n%s/S%u 目标被驱动软限位夹住：请求%+.3fdeg -> %+.3fdeg"
                               "（0x607D 窗口内留%.2fdeg余量，不停机）\n",
                               TIHU_LABELS[j], slave, requested_rad * 180.0 / M_PI,
                               limited * 180.0 / M_PI, TIHU_SOFT_LIMIT_MARGIN_DEG);
                    }
                    requested_rad = limited;
                }
            }
            const float target_err_deg = fabsf(requested_rad - actual_pos_rad) *
                (float)(180.0 / M_PI);
            if (tihu_target_enable_snapshot &&
                (sw & 0x0800U) != 0U &&
                target_err_deg > TIHU_INTERNAL_LIMIT_TARGET_ERR_DEG) {
                ++tihu_internal_limit_cycles[j];
                if (tihu_internal_limit_cycles[j] >=
                    TIHU_INTERNAL_LIMIT_CONFIRM_CYCLES) {
                    if (!g_tihu_quick_stop) {
                        printf("\nTiHu internal-limit stop: %s/S%u sw=0x%04X "
                               "target_error=%.3fdeg, bit11 held for %dms\n",
                               TIHU_LABELS[j], slave, sw, target_err_deg,
                               TIHU_INTERNAL_LIMIT_CONFIRM_CYCLES);
                    }
                    g_tihu_quick_stop = 1;
                    stop_requested = 1;
                    requested_rad = actual_pos_rad;
                }
            } else {
                tihu_internal_limit_cycles[j] = 0;
            }
            if (tihu_target_enable_snapshot && tihu_joint_motion_safety_configured(j)) {
                requested_rad = std::max(TIHU_ABS_MIN_RAD[j],
                                         std::min(TIHU_ABS_MAX_RAD[j], requested_rad));
            }
#ifdef ARM_CSP_ALL_SWITCH_PROBE
            // Only the ABI5 sliced position stream gets the higher body ceiling.
            // Retain the original slow path during capture, manual operation and release.
            bool body_stream = false;
#ifdef ARM_CSP_MBX_SLICED_PROBE
            body_stream = tihu_target_enable_snapshot && !g_tihu_quick_stop &&
                ipc_gate.state == robot_ipc::State::Active && ipc_gate.accepted.arm_mode == 2;
#endif
            if (!body_stream && std::abs(tihu_motion[j].velocity) > TIHU_MAX_SPEED_DEG_S[j] * (M_PI / 180.0))
                tihu_motion[j].reset();
            // AccelLimitedProfile uses a/v as gain. At 20/s, 0.8 degrees of lead allow 16 deg/s.
            cmd_rad = (float)tihu_motion[j].advance(
                cmd_rad, requested_rad,
                (body_stream ? 16.0 : TIHU_MAX_SPEED_DEG_S[j]) * (M_PI / 180.0),
                (body_stream ? 320.0 : 4.0) * (M_PI / 180.0), EC_DT_SEC);
#else
            const float max_step_rad = TIHU_MAX_SPEED_DEG_S[j] * (float)(M_PI / 180.0) * (float)EC_DT_SEC;
            const float delta = requested_rad - cmd_rad;
            if (delta > max_step_rad) cmd_rad += max_step_rad;
            else if (delta < -max_step_rad) cmd_rad -= max_step_rad;
            else cmd_rad = requested_rad;
#endif
            /* A time-only ramp can keep advancing while static friction holds
             * the mechanism, accumulating several degrees of error.  When it
             * breaks free the drive then chases that stored error abruptly.
             * Bound the CSP setpoint around measured 0x6064, matching the
             * proven TiHu positioning controller in deadzone_mp_tihu.c. */
#ifdef ARM_CSP_MBX_SLICED_PROBE
            const float max_lead_rad = body_lead_mdeg(body_stream,
                g_tihu_lead_mdeg.load(std::memory_order_relaxed)) / 1000.0f *
                (float)(M_PI / 180.0);
#else
            const float max_lead_rad = TIHU_MAX_CMD_LEAD_DEG[j] *
                (float)(M_PI / 180.0);
#endif
#ifdef ARM_CSP_ALL_SWITCH_PROBE
            const float before_lead_clamp = cmd_rad;
#endif
            cmd_rad = std::max(actual_pos_rad - max_lead_rad,
                               std::min(actual_pos_rad + max_lead_rad, cmd_rad));
#ifdef ARM_CSP_ALL_SWITCH_PROBE
            const bool tihu_clamped = cmd_rad != before_lead_clamp;
#ifdef ARM_CSP_MBX_SLICED_PROBE
            if (tihu_clamped && g_tihu_clamp_reset.load(std::memory_order_relaxed))
                tihu_motion[j].reset();
#else
            if (tihu_clamped) tihu_motion[j].reset();
#endif
#endif
            g_tihu_cmd_rad[j].store(cmd_rad, std::memory_order_relaxed);

            tihu_set_kp(out, g_tihu_quick_stop ? 0.0f : TIHU_KP[j]);
            tihu_set_kd(out, g_tihu_quick_stop ? 0.0f : TIHU_KD[j]);
            tihu_set_target_pos_rad(out, g_tihu_quick_stop ? actual_pos_rad : cmd_rad);
#ifdef ARM_CSP_MBX_SLICED_PROBE
            tihu_motion_trace_rt(j, in, out, tihu_motion[j].velocity, requested_rad,
                                 tihu_clamped, robot_ipc::monotonic_ns());
#endif
        }

        if (tihu_official_startup_active) {
            ++tihu_official_enable_cycle;
            if (tihu_official_phase_grace_cycles > 0) {
                --tihu_official_phase_grace_cycles;
            }
        }

        (void)read_dexhand_command(&dexhand_command_snapshot);
        ipc_override_hand(&dexhand_command_snapshot);
        update_dexhand_cycle_command(t_now, &dexhand_command_snapshot,
                                     &dexhand_cycle_runtime,
                                     ipc_gate.state == robot_ipc::State::Active && ipc_hand_pose.manages_feedback());
        if (!dexhand_all_feedback_valid() ||
            !apply_dexhand_outputs(&dexhand_command_snapshot,
                                   dexhand_fault_cycles)) {
            all_enabled = 0;
        }

        g_all_enabled = all_enabled;
        g_tihu_all_enabled = tihu_all_enabled;
        if (all_enabled) commissioning_complete = 1;

        if (any_fault && !g_any_fault) {
            g_any_fault = 1;
            printf("\n检测到 CiA402 Fault；停止循环后读取 0x603F，避免在 1ms 实时线程内执行 SDO。\n");
        }

        ipc_publish(robot_ipc::monotonic_ns());
#ifdef ARM_CSP_MBX_SLICED_PROBE
        /* One mailbox datagram at most, on the cycle's remaining budget. Kept
         * inside the max_work_ns/work_overrun_count accounting on purpose: if
         * it costs a cycle, that must show up in the existing counters. */
        service_arm_csp_gain_switch_sliced();
#endif
        const auto ipc_end_ns = robot_ipc::monotonic_ns();
        ipc_feedback.max_work_ns = std::max(ipc_feedback.max_work_ns, ipc_end_ns - ipc_begin_ns);
        if (ipc_end_ns - ipc_begin_ns > 1000000ULL) ++ipc_feedback.work_overrun_count;
        sleep_next_period(&next_cycle);
    }
#ifdef ARM_CSP_ALL_SWITCH_PROBE
    g_arm_csp_wkc_run = bad_wkc_cycles;
#endif
    ipc_feedback.ready = 0;
    ipc_publish(robot_ipc::monotonic_ns(), true);

    /* Coordinated stop: first freeze healthy axes at measured position long
     * enough to decelerate, then repeatedly transmit quick-stop/shutdown.
     * Repetition matters when the stop was caused by a transient bad frame. */
    int32_t arm_stop_hold[NUM_JOINTS] = {0};
    float tihu_stop_hold[NUM_TIHU_JOINTS] = {0.0f};
    for (int j = 0; j < NUM_JOINTS; ++j) {
        inputs_t *in = (inputs_t *)ec_slave[JOINT_SLAVES[j]].inputs;
        arm_stop_hold[j] = in ? in->position : g_cmd_counts[j];
    }
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        tihu_inputs_t *in = (tihu_inputs_t *)ec_slave[TIHU_SLAVES[j]].inputs;
        const float actual_pos_rad = tihu_actual_pos_rad(in);
        tihu_stop_hold[j] = (in && std::isfinite(actual_pos_rad)) ?
                            actual_pos_rad : g_tihu_cmd_rad[j].load();
    }

    const int decel_hold_cycles =
        (commissioning_complete && !g_tihu_quick_stop.load()) ? 100 : 0;
    struct timespec stop_cycle;
    clock_gettime(CLOCK_MONOTONIC, &stop_cycle);
    for (int cycle = 0; cycle < decel_hold_cycles; ++cycle) {
        for (int j = 0; j < NUM_JOINTS; ++j) {
            uint16_t slave = JOINT_SLAVES[j];
            outputs_t *out = (outputs_t *)ec_slave[slave].outputs;
            inputs_t  *in  = (inputs_t  *)ec_slave[slave].inputs;
            if (out && in) {
                const int valid = cia402_is_operation_enabled(in->statusword) &&
                                  !(in->statusword & 0x0008);
                out->position = arm_stop_hold[j];
                out->velocity = 0;
                out->torque = valid ? g_torque_ff_raw[j] : 0;
                out->controlword = valid ? 0x000F : 0x0002;
                out->mode_op = MODE_CSP;
            }
        }
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            uint16_t slave = TIHU_SLAVES[j];
            tihu_outputs_t *out = (tihu_outputs_t *)ec_slave[slave].outputs;
            tihu_inputs_t  *in  = (tihu_inputs_t  *)ec_slave[slave].inputs;
            if (out && in) {
                const int valid = std::isfinite(tihu_actual_pos_rad(in)) &&
                                  cia402_is_operation_enabled(in->statusword) &&
                                  !(in->statusword & 0x0008);
                tihu_set_kp(out, valid ? TIHU_KP[j] : 0.0f);
                tihu_set_kd(out, valid ? TIHU_KD[j] : 0.0f);
                tihu_set_target_pos_rad(out, tihu_stop_hold[j]);
                tihu_set_target_vel_rad_s(out, 0.0f);
                tihu_set_target_torque(out, 0.0f);
                out->controlword = valid ? 0x001F : 0x0002;
            }
        }
        write_all_dexhands_disabled();
        ec_send_processdata();
        wkc = receive_processdata_synced(EC_TIMEOUTRET);
        sleep_next_period(&stop_cycle);
    }

    /* Match the validated TiHu stop sequence. */
    for (int cycle = 0; cycle < 200; ++cycle) {
        int all_tihu_safe = 1;
        for (int j = 0; j < NUM_JOINTS; ++j) {
            uint16_t slave = JOINT_SLAVES[j];
            outputs_t *out = (outputs_t *)ec_slave[slave].outputs;
            inputs_t  *in  = (inputs_t  *)ec_slave[slave].inputs;
            if (out && in) {
                out->position = arm_stop_hold[j];
                out->velocity = 0;
                out->torque = 0;
                out->controlword = 0x0006;
                out->mode_op = MODE_CSP;
            }
        }
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            uint16_t slave = TIHU_SLAVES[j];
            tihu_outputs_t *out = (tihu_outputs_t *)ec_slave[slave].outputs;
            tihu_inputs_t  *in  = (tihu_inputs_t  *)ec_slave[slave].inputs;
            if (out && in) {
                tihu_set_kp(out, 0.0f);
                tihu_set_kd(out, 0.0f);
                tihu_set_target_pos_rad(out, tihu_stop_hold[j]);
                tihu_set_target_vel_rad_s(out, 0.0f);
                tihu_set_target_torque(out, 0.0f);
                out->controlword = 0x0002;
                if (cia402_is_operation_enabled(in->statusword)) all_tihu_safe = 0;
            }
        }
        write_all_dexhands_disabled();
        ec_send_processdata();
        wkc = receive_processdata_synced(EC_TIMEOUTRET);
        if (cycle >= 20 && all_tihu_safe) break;
        sleep_next_period(&stop_cycle);
    }
    for (int cycle = 0; cycle < 200; ++cycle) {
        for (int j = 0; j < NUM_JOINTS; ++j) {
            outputs_t *out = (outputs_t *)ec_slave[JOINT_SLAVES[j]].outputs;
            inputs_t *in = (inputs_t *)ec_slave[JOINT_SLAVES[j]].inputs;
            if (out && in) {
                out->position = in->position;
                out->velocity = 0;
                out->torque = 0;
                out->controlword = 0x0006;
                out->mode_op = MODE_CSP;
            }
        }
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            tihu_outputs_t *out =
                (tihu_outputs_t *)ec_slave[TIHU_SLAVES[j]].outputs;
            tihu_inputs_t *in =
                (tihu_inputs_t *)ec_slave[TIHU_SLAVES[j]].inputs;
            if (out && in) {
                const float actual_pos_rad = tihu_actual_pos_rad(in);
                tihu_set_kp(out, 0.0f);
                tihu_set_kd(out, 0.0f);
                tihu_set_target_pos_rad(out,
                    std::isfinite(actual_pos_rad) ? actual_pos_rad : 0.0f);
                tihu_set_target_vel_rad_s(out, 0.0f);
                tihu_set_target_torque(out, 0.0f);
                out->controlword = 0x0006;
            }
        }
        write_all_dexhands_disabled();
        ec_send_processdata();
        wkc = receive_processdata_synced(EC_TIMEOUTRET);
        sleep_next_period(&stop_cycle);
    }
    for (int cycle = 0; cycle < 100; ++cycle) {
        for (int j = 0; j < NUM_JOINTS; ++j) {
            outputs_t *out = (outputs_t *)ec_slave[JOINT_SLAVES[j]].outputs;
            if (out) memset(out, 0, sizeof(*out));
        }
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            tihu_outputs_t *out =
                (tihu_outputs_t *)ec_slave[TIHU_SLAVES[j]].outputs;
            if (out) memset(out, 0, sizeof(*out));
        }
        write_all_dexhands_disabled();
        ec_send_processdata();
        wkc = receive_processdata_synced(EC_TIMEOUTRET);
        sleep_next_period(&stop_cycle);
    }
    g_ecat_thread_active.store(0, std::memory_order_release);
    return NULL;
}

/* ===================== 已有机械零位只读加载 ===================== */
static int load_tihu_mech_zero_file(void)
{
    FILE *file = fopen(TIHU_MECH_ZERO_FILE, "r");
    if (!file) {
        if (errno != ENOENT) {
            printf("TiHu机械零位文件读取失败: %s: %s\n",
                   TIHU_MECH_ZERO_FILE, strerror(errno));
            return -1;
        }
        printf("TiHu机械零位文件不存在；mech_deg暂未标定。\n");
        return 0;
    }

    int32_t zero_count[NUM_TIHU_JOINTS] = {0};
    int valid[NUM_TIHU_JOINTS] = {0};
    int sign[NUM_TIHU_JOINTS] = {1, 1, 1, 1};
    unsigned int seen[NUM_TIHU_JOINTS] = {0};
    double encoder_counts = 0.0;
    int current_axis = -1;
    char line[256];

    while (fgets(line, sizeof(line), file)) {
        int axis = 0;
        if (sscanf(line, " encoder_counts_per_rev: %lf", &encoder_counts) == 1) {
            continue;
        }
        if (sscanf(line, " - axis: %d", &axis) == 1) {
            current_axis = (axis >= 1 && axis <= NUM_TIHU_JOINTS) ? axis - 1 : -1;
            continue;
        }
        if (current_axis < 0) continue;

        long long zero_value = 0;
        int int_value = 0;
        if (sscanf(line, " zero_count: %lld", &zero_value) == 1) {
            if (zero_value < INT32_MIN || zero_value > INT32_MAX) {
                fclose(file);
                printf("TiHu机械零位文件错误：T%d zero_count越界。\n",
                       current_axis + 1);
                return -1;
            }
            zero_count[current_axis] = (int32_t)zero_value;
            seen[current_axis] |= 0x01U;
        } else if (sscanf(line, " valid: %d", &int_value) == 1) {
            valid[current_axis] = int_value ? 1 : 0;
            seen[current_axis] |= 0x02U;
        } else if (sscanf(line, " sign: %d", &int_value) == 1) {
            if (int_value != -1 && int_value != 1) {
                fclose(file);
                printf("TiHu机械零位文件错误：T%d sign必须为-1或+1。\n",
                       current_axis + 1);
                return -1;
            }
            sign[current_axis] = int_value;
            seen[current_axis] |= 0x04U;
        }
    }
    fclose(file);

    if (fabs(encoder_counts - TIHU_ENCODER_COUNTS_PER_REV) > 0.5) {
        printf("TiHu机械零位文件错误：encoder_counts_per_rev=%.3f，期望%.0f。\n",
               encoder_counts, TIHU_ENCODER_COUNTS_PER_REV);
        return -1;
    }
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        if (seen[j] != 0x07U) {
            printf("TiHu机械零位文件不完整：T%d缺少zero_count/valid/sign。\n", j + 1);
            return -1;
        }
    }

    int valid_count = 0;
    RT_DEBUG("TiHu软件机械零位已加载:");
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        g_tihu_mech_zero_count[j].store(zero_count[j], std::memory_order_relaxed);
        g_tihu_mech_zero_valid[j].store(valid[j], std::memory_order_relaxed);
        g_tihu_mech_sign[j].store(sign[j], std::memory_order_relaxed);
        if (valid[j]) ++valid_count;
        RT_DEBUG(" T%d=%s%d(sign=%+d)", j + 1,
               valid[j] ? "" : "INVALID/", zero_count[j], sign[j]);
    }
    RT_DEBUG("\n");
    printf("TiHu机械零位：%d/4轴有效。\n", valid_count);
    return valid_count;
}

static void process_command_line(char *line)
{
    while (*line == ' ' || *line == '\t' || *line == '\n' || *line == '\r') ++line;
#ifdef ARM_GAIN_OP_ECHO_PROBE
    if (command_is_exact(line, "gain echo L1")) { probe_l1_op_gain_echo(); return; }
#endif
    if (*line == '\0' || ipc_cli(line)) return;
    // ipc_cli permits these manual operations only while SHM is disarmed.
    if (command_is_exact(line, "hand reset")) { request_dexhand_reset(); return; }
    if (strncmp(line, "hand clearerr", 13) == 0) {
        int h = 0, f = 0;
        if (!dexhand_parse_target(line + 13, &h, &f)) {
            printf("用法: hand clearerr <left|right> <thumb|index|middle|ring|little>"
                   "（向该指发送厂家 0x0099 清除错误 %d ms；仅未接管且双手空闲时可用）\n",
                   DEXHAND_CLEAR_ERROR_MS);
            return;
        }
        if (ipc_cli_armed.load() || ipc_gate.state != robot_ipc::State::Disarmed) {
            printf("拒绝清除错误：SHM 已接管/正在接管；请先停止发布或 q 后重试。\n");
            return;
        }
        if (stop_requested.load() || g_dexhand_output_inhibit.load() ||
            g_dexhand_reset_request.load() || g_dexhand_reset_active.load() ||
            g_dexhand_cycle_phase.load() != 0 || !dexhand_all_feedback_valid()) {
            printf("拒绝清除错误：停机已请求、双手输出被抑制、复位/周期进行中或反馈无效。\n");
            return;
        }
        if (g_dexhand_clear_mask.load()) {
            printf("已有清除错误请求正在执行。\n");
            return;
        }
        dexhand_clear_errors(1U << (h * DEXHAND_FINGERS + f), "手动清除错误");
        return;
    }
    if (command_is_exact(line, "hand status") || command_is_exact(line, "hand reset status")) {
        print_dexhand_hand_status(); return;
    }
    if (command_is_exact(line, "tb")) {
        zero_force_bias_start(0);
        printf("开始力矩偏置标定：请保持机械臂静止1.5秒，完成后手动 m 1。\n");
        return;
    }
    if (command_is_exact(line, "m 0") || command_is_exact(line, "m 1")) {
        const int zf_en = command_is_exact(line, "m 1");
        if (zf_en != 0) {
#if ZERO_FORCE_BIAS_ENABLE
            if (!g_zero_force_torque_bias_valid) {
                printf("Zero-force torque bias 尚未有效。请保持机械臂静止，先输入 tb；标定完成后再 m 1。\n");
                return;
            }
#endif
            g_zero_force_enable = 1;
            g_ee_admit_enable = 0;
            g_ee_home_valid = 0;
            g_ee_last_pos_valid = 0;
            for (int jj = 0; jj < NUM_JOINTS; ++jj) {
                g_ee_target_valid[jj] = 0;
                g_ee_return_qdot_deg_s[jj] = 0.0;
                g_ee_target_velocity_raw[jj] = 0;
            }
        } else {
            g_zero_force_enable = 0;
        }
        for (int jj = 0; jj < NUM_JOINTS; ++jj) {
            g_zero_force_target_valid[jj] = 0;
            g_zero_force_ext_raw[jj] = 0.0;
            g_zero_force_ext_raw_filt[jj] = 0.0;
            g_zero_force_cmd_vel_deg_s[jj] = 0.0;
            zero_force_startup_vel_state_reset(jj);
        }
        printf("Joint zero-force admittance enable=%d%s\n", g_zero_force_enable,
               g_zero_force_enable ? "，EE admittance 已关闭，已使用 torque bias 扣零" : "");
        return;
    }
}

#ifdef ARM_CSP_MBX_SLICED_PROBE
/* Console thread only, polled every ~10 ms beside the keyboard. */
static void auto_start_service(void)
{
    if (stop_is_requested() || !keep_running) return;
    static int reset_stage = 0; /* 0 idle, 1 requested, 2 finished */
    static bool armed_once = false;
    static int seen_releases = 0;
    /* A graceful release ends the session on purpose, so auto-arm must be able
     * to take over again when the publisher comes back. The hand reset is not
     * repeated: its feedback gate stays satisfied across a release. */
    const int releases = ipc_release_count.load(std::memory_order_relaxed) +
                         ipc_command_loss_count.load(std::memory_order_relaxed);
    if (releases != seen_releases) {
        seen_releases = releases;
        armed_once = false;
    }
    if (g_auto_hand_reset && reset_stage == 0 &&
        g_zero_force_torque_bias_valid && !g_zero_force_bias_collecting &&
        dexhand_all_feedback_valid() && !g_dexhand_output_inhibit.load() &&
        !g_dexhand_reset_ready.load() && !g_dexhand_reset_request.load() &&
        !g_dexhand_reset_active.load() && g_dexhand_cycle_phase.load() == 0) {
        printf("\nAUTO START: 自动执行 hand reset（手指会运动；拒绝条件与手动输入完全相同）。\n");
        request_dexhand_reset();
        reset_stage = g_dexhand_reset_request.load() ? 1 : 2;
        if (reset_stage == 2) printf("AUTO START: 自动复位被拒绝，请查看上面的原因后手动处理。\n");
        return;
    }
    if (reset_stage == 1 && !g_dexhand_reset_request.load() && !g_dexhand_reset_active.load()) {
        reset_stage = 2;
        printf("AUTO START: 自动复位结束，reset_ready=%d。\n", g_dexhand_reset_ready.load());
    }
    if (!g_auto_shm_arm || armed_once || ipc_cli_armed.load()) return;
    if (!g_dexhand_reset_ready.load()) return;
    /* Arm only once a publisher is actually streaming, so the Waiting window
     * closes on its next packet instead of timing out into a stop. */
    robot_ipc::Command c{};
    if (!ipc_mapping.get()->command.read(c)) return;
    const uint64_t now = robot_ipc::monotonic_ns();
    if (c.enable != 1 || !c.writer || !c.sample || !c.received_ns ||
        c.session != ipc_mapping.get()->session || c.received_ns > now ||
        now - c.received_ns > robot_ipc::TIMEOUT_NS) return;
    armed_once = true;
    if (!ipc_cli_armed.exchange(1)) ipc_arm_request.store(1);
    printf("\nAUTO START: 检测到新鲜的48轴指令流，自动执行 shm arm%s。\n",
           seen_releases > 0 ? "（会话结束后重新接管）" : "");
}
#endif

static void *command_loop(void *)
{
    RtConsoleLine line;
    bool eof = false;
    printf("控制台就绪：h 帮助，p 简要状态，q 全身停机。\n");
    fflush(stdout);
    while (keep_running && !stop_is_requested()) {
        for (int h=0; h<2; ++h) {
            if (const char* reason=ipc_hand_notice[h].exchange(nullptr,std::memory_order_acquire))
                printf("【手部】%s手已暂停输出，%s。\n",h ? "右" : "左",reason);
        }
#ifdef ARM_CSP_ALL_SWITCH_PROBE
#ifdef ARM_CSP_MBX_SLICED_PROBE
        /* The switch itself runs in the PDO thread; this thread only reports. */
        drain_arm_csp_sliced_log();
        dump_arm_csp_motion_trace();
        auto_start_service();
#else
        service_all_arm_csp_gain_switch();
#endif
        if (stop_is_requested()) break;
#endif
#ifdef ARM_CSP_L1_SWITCH_PROBE
        service_l1_csp_gain_switch();
        if (stop_is_requested()) break;
#endif
        fd_set reads;
        FD_ZERO(&reads); FD_SET(STDIN_FILENO, &reads);
        timeval timeout{0, 0};
        if (eof || select(STDIN_FILENO + 1, &reads, nullptr, nullptr, &timeout) <= 0) {
            osal_usleep(10000); continue;
        }
        char chunk[128];
        const ssize_t n = read(STDIN_FILENO, chunk, sizeof(chunk));
        if (n <= 0) {
            if (n == 0 || (errno != EINTR && errno != EAGAIN)) eof = true;
            continue;
        }
        for (ssize_t i = 0; i < n && !stop_is_requested(); ++i) {
            const auto result = line.push(chunk[i]);
            if (result == RtConsoleLine::Result::Complete) process_command_line(line.text);
            if (result == RtConsoleLine::Result::Rejected) printf("命令过长或含NUL，整行已忽略。\n");
        }
        fflush(stdout);
    }
    return nullptr;
}

static void run_hold_free_monitor(void)
{
    printf("运行就绪：零力默认关闭，TiHu保持启动姿态，双手待机；hand reset 后可 shm arm。\n");
    fflush(stdout);
    while (!stop_is_requested() && keep_running) osal_usleep(100000);
}

/* ===================== 主流程 ===================== */
static int dual_arm_enddrag_test(char *ifname, const char *urdf_path)
{
    int i;
    double wait_start = 0.0;
    int exit_code = 0;
    int ecat_thread_started = 0;
    int check_thread_started = 0;
    int command_thread_started = 0;
    int thread_rc = 0;
    int mapped_bytes = 0;
    int prewarm_bad_wkc = 0;
    int op_state_ok = 1;
    int op_request_wkc = 0;
    int op_request_retried = 0;
    int aggregate_op_reached = 0;
    int tihu_need_individual_op_retry = 0;
    int main_reported_tihu_phase = -1;
    double main_tihu_phase_report_time = 0.0;
    struct timespec transition_cycle;

    float initial_tihu_offsets[NUM_TIHU_JOINTS] = {0.0f};
    signal_stop_requested = 0;
    stop_requested.store(0);
    keep_running.store(1);
    g_ecat_thread_ready.store(0, std::memory_order_relaxed);
    g_ecat_thread_go.store(0, std::memory_order_relaxed);
    g_ecat_thread_active.store(0, std::memory_order_relaxed);
    g_tihu_official_phase_report.store(-1, std::memory_order_relaxed);
    g_tihu_quick_stop.store(0);
    g_tihu_all_enabled.store(0);
    g_tihu_command_seq.store(0);
    g_tihu_feedback_seq.store(0);
    for (i = 0; i < NUM_TIHU_JOINTS; ++i) {
        g_tihu_axis_enabled[i].store(0);
        g_tihu_zero_rad[i].store(0.0f);
        g_tihu_cmd_rad[i].store(0.0f);
        g_tihu_request_offset_deg[i].store(0.0f);
        g_tihu_feedback_pos_rad[i].store(0.0f);
        g_tihu_feedback_current_a[i].store(0.0f);
        g_tihu_feedback_valid[i].store(0);
        g_tihu_feedback_position_counts[i].store(0);
        g_tihu_feedback_velocity_counts[i].store(0);
        g_tihu_feedback_posdiff_vel_deg_s[i].store(0.0f);
        g_tihu_mech_zero_count[i].store(0);
        g_tihu_mech_zero_valid[i].store(0);
        g_tihu_mech_sign[i].store(1);
    }
    publish_tihu_command(initial_tihu_offsets, 0);
    load_tihu_mech_zero_file();

    g_arm_position_ready.store(0, std::memory_order_relaxed);
    g_arm_position_command_seq.store(0, std::memory_order_relaxed);
    for (i = 0; i < NUM_JOINTS; ++i) {
        g_arm_position_request_deg[i].store(0.0, std::memory_order_relaxed);
        g_arm_position_cmd_deg[i].store(0.0, std::memory_order_relaxed);
        g_arm_feedback_position[i].store(0, std::memory_order_relaxed);
        g_arm_position_velocity_bad_cycles[i] = 0;
    }
    dexhand_command_snapshot_t initial_hand_command = {};
    g_dexhand_command_seq.store(0, std::memory_order_relaxed);
    g_dexhand_cycle_request.store(0, std::memory_order_relaxed);
    g_dexhand_cycle_active.store(0, std::memory_order_relaxed);
    g_dexhand_cycle_phase.store(0, std::memory_order_relaxed);
    g_dexhand_reset_request.store(0, std::memory_order_relaxed);
    g_dexhand_reset_ready.store(0, std::memory_order_relaxed);
    g_dexhand_reset_active.store(0, std::memory_order_relaxed);
    g_dexhand_output_inhibit.store(0, std::memory_order_relaxed);
    g_dexhand_left_middle_warning.store(0, std::memory_order_relaxed);
    g_dexhand_motion_result.store(0, std::memory_order_relaxed);
    g_dexhand_moving_axes.store(0, std::memory_order_relaxed);
    g_dexhand_tracking_axes.store(0, std::memory_order_relaxed);
    g_dexhand_cycle_completed_halves.store(0, std::memory_order_relaxed);
    for (int h = 0; h < NUM_DEXHANDS; ++h) {
        g_dexhand_feedback_valid[h].store(0, std::memory_order_relaxed);
        g_dexhand_feedback_side[h].store(0, std::memory_order_relaxed);
        g_dexhand_feedback_frame[h].store(0, std::memory_order_relaxed);
        for (int f = 0; f < DEXHAND_FINGERS; ++f) {
            initial_hand_command.plan_ms[h][f] = 1000U;
            initial_hand_command.stop_force[h][f] = 0U;
            initial_hand_command.enabled[h][f] = 0;
            g_dexhand_feedback_state[h][f].store(0, std::memory_order_relaxed);
            g_dexhand_feedback_mode[h][f].store(0, std::memory_order_relaxed);
            for (int a = 0; a < DEXHAND_AXES_PER_FINGER; ++a) {
                g_dexhand_feedback_cdeg[h][f][a].store(
                    0, std::memory_order_relaxed);
                g_dexhand_cycle_target_cdeg[h][f][a].store(
                    0, std::memory_order_relaxed);
            }
        }
    }
    publish_dexhand_command(&initial_hand_command);

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = signal_handler;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    printf("RT SHM：双臂14轴零力/柔性控制 + TiHu4轴 + 双手30通道，网口=%s，周期=%.1fms。\n",
           ifname, EC_CYCLETIME_US / 1000.0);
    printf("启动约28秒；不会自动写抱闸0x2018。须支撑机构并确认急停、机械限位。\n");
    printf("TiHu机械目标包络±30deg，额定电流阈值未配置；双手复位需显式hand reset。\n");

#if USE_PINOCCHIO_GRAVITY_FF
    if (urdf_path && urdf_path[0] != '\0') {
        g_pin_urdf_path = urdf_path;
    }
    if (init_pinocchio_gravity_model(g_pin_urdf_path) != 0) {
        printf("Pinocchio 初始化失败，退出。\n");
        return 1;
    }
    g_gravity_t0_sec = now_sec();
#endif


    if (!ipc_configure_limits()) {
        printf("SHM preflight failed: need URDF joint limits and calibrated TiHu zeros.\n");
        return 1;
    }
    if (!ec_init(ifname)) {
        printf("ec_init(%s) 失败\n", ifname);
        return 1;
    }

    if (ec_config_init(FALSE) <= 0) {
        printf("未找到 EtherCAT 从站\n");
        ec_close();
        return 1;
    }

    ecx_context.manualstatechange = 1;
    ec_slave[0].state = EC_STATE_PRE_OP;
    ec_writestate(0);
    if (ec_statecheck(0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 4) != EC_STATE_PRE_OP) {
        printf("EtherCAT 从站未全部进入 PRE-OP，拒绝写 PDO。\n");
        ec_readstate();
        for (i = 1; i <= ec_slavecount; ++i) {
            if (ec_slave[i].state != EC_STATE_PRE_OP) {
                printf("  Slave %d state=0x%02X AL=0x%04X (%s)\n",
                       i, ec_slave[i].state, ec_slave[i].ALstatuscode,
                       ec_ALstatuscode2string(ec_slave[i].ALstatuscode));
            }
        }
        ec_close();
        return 1;
    }

    if (discover_x2_x3_x4_servos() != 0) {
        ec_close();
        return 1;
    }
    if (verify_dedicated_x2_x3_x4_topology() != 0) {
        ec_close();
        return 1;
    }

    printf("找到 %d 个从站。\n", ec_slavecount);
    for (i = 0; i < NUM_JOINTS; i++) {
        if (JOINT_SLAVES[i] > ec_slavecount) {
            printf("配置错误: %s 对应 Slave %u，但总线只有 %d 个从站。\n",
                   JOINT_LABELS[i], JOINT_SLAVES[i], ec_slavecount);
            ec_close();
            return 1;
        }
    }

    for (i = 0; i < NUM_TIHU_JOINTS; ++i) {
        if (TIHU_SLAVES[i] == 0 || TIHU_SLAVES[i] > ec_slavecount) {
            printf("配置错误: %s 对应 Slave %u，但总线只有 %d 个从站。\n",
                   TIHU_LABELS[i], TIHU_SLAVES[i], ec_slavecount);
            ec_close();
            return 1;
        }
        for (int a = 0; a < NUM_JOINTS; ++a) {
            if (TIHU_SLAVES[i] == JOINT_SLAVES[a]) {
                printf("配置错误: %s 与 %s 重复使用 Slave %u。\n",
                       TIHU_LABELS[i], JOINT_LABELS[a], TIHU_SLAVES[i]);
                ec_close();
                return 1;
            }
        }
        for (int k = 0; k < i; ++k) {
            if (TIHU_SLAVES[i] == TIHU_SLAVES[k]) {
                printf("配置错误: %s 与 %s 重复使用 Slave %u。\n",
                       TIHU_LABELS[i], TIHU_LABELS[k], TIHU_SLAVES[i]);
                ec_close();
                return 1;
            }
        }
    }

    for (i = 0; i < NUM_TIHU_JOINTS; ++i) {
        const uint16_t slave = TIHU_SLAVES[i];
        RT_DEBUG("  TiHu candidate %s/S%u: name='%s' vendor=0x%08X product=0x%08X revision=0x%08X\n",
               TIHU_LABELS[i], slave, ec_slave[slave].name,
               ec_slave[slave].eep_man, ec_slave[slave].eep_id, ec_slave[slave].eep_rev);
    }

    for (i = 0; i < NUM_DEXHANDS; ++i) {
        const uint16_t slave = DEXHAND_SLAVES[i];
        if (slave == 0 || slave > ec_slavecount) {
            printf("配置错误: %s 对应 Slave %u，但总线只有 %d 个从站。\n",
                   DEXHAND_LABELS[i], slave, ec_slavecount);
            ec_close();
            return 1;
        }
        for (int a = 0; a < NUM_JOINTS; ++a) {
            if (slave == JOINT_SLAVES[a]) {
                printf("配置错误: %s 与 %s 重复使用 Slave %u。\n",
                       DEXHAND_LABELS[i], JOINT_LABELS[a], slave);
                ec_close();
                return 1;
            }
        }
        for (int t = 0; t < NUM_TIHU_JOINTS; ++t) {
            if (slave == TIHU_SLAVES[t]) {
                printf("配置错误: %s 与 %s 重复使用 Slave %u。\n",
                       DEXHAND_LABELS[i], TIHU_LABELS[t], slave);
                ec_close();
                return 1;
            }
        }
        if (i > 0 && slave == DEXHAND_SLAVES[0]) {
            printf("配置错误: 两只 DexHand 重复使用 Slave %u。\n", slave);
            ec_close();
            return 1;
        }
        RT_DEBUG("  DexHand candidate %s/S%u: name='%s' vendor=0x%08X "
               "product=0x%08X revision=0x%08X\n",
               DEXHAND_LABELS[i], slave, ec_slave[slave].name,
               ec_slave[slave].eep_man, ec_slave[slave].eep_id,
               ec_slave[slave].eep_rev);
    }

    if (configure_all_pdo() != 0) { ec_close(); return 1; }
    if (configure_custom_kp_kd() != 0) { ec_close(); return 1; }
    if (prepare_all_tihu_brakes_preop() != 0) { ec_close(); return 1; }
    if (configure_all_tihu_pdo() != 0) { ec_close(); return 1; }

    if (pin_dexhand_factory_pdo_layout_for_soem() != 0) {
        printf("DexHand厂家固定PDO校验失败，退出。\n");
        ec_close();
        return 1;
    }
    mapped_bytes = ec_config_map(&IOmap);
    restore_dexhand_configindex_after_map();
    if (mapped_bytes <= 0 || mapped_bytes > (int)sizeof(IOmap)) {
        printf("EtherCAT IOmap 大小异常: %d bytes (buffer=%zu)，退出。\n",
               mapped_bytes, sizeof(IOmap));
        ec_close();
        return 1;
    }
    printf("EtherCAT IOmap = %d/%zu bytes\n", mapped_bytes, sizeof(IOmap));
    if (verify_default_pdo_sizes() != 0) {
        printf("双臂 PDO 大小与自研关节默认结构不匹配，退出。\n");
        ec_close();
        return 1;
    }
    if (verify_tihu_pdo_sizes() != 0) {
        printf("TiHu PDO 大小与所选控制结构不匹配，退出。\n");
        ec_close();
        return 1;
    }
    if (verify_dexhand_pdo_sizes() != 0) {
        printf("DexHand PDO 大小与附件协议的104B/176B结构不匹配，退出。\n");
        ec_close();
        return 1;
    }
    /* The four-axis vendor test succeeds when TiHu is the first/only DC
     * device behind CU1128.  With both PIC32 arms present, SOEM otherwise
     * chooses the first arm servo as its reference clock; on this branched
     * CU1128 topology all TiHu drives then reject SAFE-OP->OP with AL 0x002D
     * (no Sync0/Sync1 received).  Exclude every non-TiHu ESC from SOEM's DC
     * topology so T1 is the reference.  The arms have already proven able to
     * run their 1 ms zero-force CSP loop in FreeRun. */
    RT_DEBUG("DC reference isolation: exclude CU1128/PIC32 nodes; TiHu T1 must be first DC reference.\n");
    for (int slave = 1; slave <= ec_slavecount; ++slave) {
        int is_tihu = 0;
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            if (TIHU_SLAVES[j] == (uint16_t)slave) {
                is_tihu = 1;
                break;
            }
        }
        if (!is_tihu) ec_slave[slave].hasdc = FALSE;
    }
    ec_configdc();
    if (!ec_slave[0].hasdc || ec_slave[0].DCnext != TIHU_SLAVES[0]) {
        printf("DC reference isolation failed: hasdc=%u firstDC=S%u expected=T1/S%u。\n",
               (unsigned)ec_slave[0].hasdc, ec_slave[0].DCnext, TIHU_SLAVES[0]);
        ec_close();
        return 1;
    }
    printf("DC reference confirmed: T1/S%u (X4), TiHu Sync0=1 ms。\n",
           TIHU_SLAVES[0]);

    for (i = 0; i < NUM_JOINTS; i++) {
        uint16_t slave = JOINT_SLAVES[i];
        RT_DEBUG("  %s / Slave %u: self-developed joint, 1 ms FreeRun (DC sync0 disabled%s)\n",
               JOINT_LABELS[i], slave,
               DUAL_ARM_TIHU_OFFICIAL_CSP_STARTUP ? ", excluded from DC reference" : "");
    }
    for (i = 0; i < NUM_TIHU_JOINTS; ++i) {
        uint16_t slave = TIHU_SLAVES[i];
        if (ec_slave[slave].hasdc) {
            ec_dcsync0(slave, TRUE, TIHU_DC_CYCLETIME_NS, 0);
            RT_DEBUG("  %s / Slave %u: DC sync0 enabled, cycle=%.1f ms%s\n",
                   TIHU_LABELS[i], slave, TIHU_DC_CYCLETIME_NS / 1000000.0,
                   DUAL_ARM_TIHU_OFFICIAL_CSP_STARTUP ? " (official csp_test.c)" : "");
        } else {
            printf("  %s / Slave %u: no DC support, skip dcsync0\n", TIHU_LABELS[i], slave);
        }
    }

    {
        int dc_registers_ok = 1;
        RT_DEBUG("读取TiHu DC寄存器，确认1 ms Sync0配置...\n");
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            const uint16_t slave = TIHU_SLAVES[j];
            uint32_t cycle0_le = 0;
            uint8_t activation = 0;
            const int cycle_wkc = ec_FPRD(ec_slave[slave].configadr,
                                           ECT_REG_DCCYCLE0,
                                           sizeof(cycle0_le), &cycle0_le,
                                           EC_TIMEOUTRET);
            const int activation_wkc = ec_FPRD(ec_slave[slave].configadr,
                                                ECT_REG_DCSYNCACT,
                                                sizeof(activation), &activation,
                                                EC_TIMEOUTRET);
            const uint32_t cycle0 = etohl(cycle0_le);
            printf("  %s/S%u cycle0=%u ns ACT=0x%02X WKC=%d/%d\n",
                   TIHU_LABELS[j], slave, (unsigned)cycle0, activation,
                   cycle_wkc, activation_wkc);
            if (cycle_wkc <= 0 || activation_wkc <= 0 ||
                cycle0 != (uint32_t)TIHU_DC_CYCLETIME_NS ||
                (activation & 0x03U) != 0x03U) {
                dc_registers_ok = 0;
            }
        }
        if (!dc_registers_ok) {
            printf("TiHu 1 ms Sync0寄存器校验失败，拒绝继续。\n");
            for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
                ec_dcsync0(TIHU_SLAVES[j], FALSE, 0, 0);
            }
            ec_close();
            return 1;
        }
        reset_dc_clock_correction();
    }

    ec_slave[0].state = EC_STATE_SAFE_OP;
    ec_writestate(0);
    uint16_t safeop_state =
        ec_statecheck(0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4);
    if (safeop_state != EC_STATE_SAFE_OP) {
        ec_readstate();
        if (retry_clean_dexhands_to_safeop()) {
            /* Refresh the aggregate state after the per-slave recovery. */
            ec_slave[0].state = EC_STATE_SAFE_OP;
            ec_writestate(0);
            safeop_state =
                ec_statecheck(0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 2);
        }
    }
    if (safeop_state != EC_STATE_SAFE_OP) {
        printf("EtherCAT 从站未全部进入 SAFE-OP，退出。\n");
        ec_readstate();
        for (i = 1; i <= ec_slavecount; ++i) {
            if (ec_slave[i].state != EC_STATE_SAFE_OP) {
                printf("  Slave %d state=0x%02X AL=0x%04X (%s)\n",
                       i, ec_slave[i].state, ec_slave[i].ALstatuscode,
                       ec_ALstatuscode2string(ec_slave[i].ALstatuscode));
            }
        }
        exit_code = 1;
        goto cleanup_no_threads;
    }

    expectedWKC = (ec_group[0].outputsWKC * 2) + ec_group[0].inputsWKC;
    printf("expectedWKC = %d\n", expectedWKC);
    if (mapped_bytes != DEDICATED_MAPPED_BYTES ||
        expectedWKC != DEDICATED_EXPECTED_WKC) {
        printf("专用拓扑过程映像/WKC错误：IOmap=%d（期望%d），"
               "WKC=%d（期望%d）。\n",
               mapped_bytes, DEDICATED_MAPPED_BYTES,
               expectedWKC, DEDICATED_EXPECTED_WKC);
        exit_code = 1;
        goto cleanup_no_threads;
    }

    for (i = 0; i < NUM_JOINTS; i++) {
        uint16_t slave = JOINT_SLAVES[i];
        outputs_t *out = (outputs_t *)ec_slave[slave].outputs;
        inputs_t  *in  = (inputs_t  *)ec_slave[slave].inputs;
        if (!out || !in) {
            printf("%s / Slave %u: PDO 指针为空\n", JOINT_LABELS[i], slave);
            exit_code = 1;
            goto cleanup_no_threads;
        }
        memset(out, 0, sizeof(outputs_t));
        out->controlword = 0x0000;
        out->mode_op     = MODE_CSP;
        out->position    = in->position;
        out->velocity    = 0;
        out->torque      = 0;

        g_start_counts[i] = in->position;
        g_cmd_pos_deg[i]  = counts_to_deg(in->position);
        g_cmd_counts[i]   = in->position;
        g_target_counts[i] = in->position;
    }
    for (i = 0; i < NUM_TIHU_JOINTS; ++i) {
        uint16_t slave = TIHU_SLAVES[i];
        tihu_outputs_t *out = (tihu_outputs_t *)ec_slave[slave].outputs;
        tihu_inputs_t  *in  = (tihu_inputs_t  *)ec_slave[slave].inputs;
        if (!out || !in) {
            printf("%s / Slave %u: TiHu PDO 指针为空\n", TIHU_LABELS[i], slave);
            exit_code = 1;
            goto cleanup_no_threads;
        }
        memset(out, 0, sizeof(*out));
        out->controlword = 0x0000;
        g_tihu_axis_enabled[i] = 0;
    }

    for (i = 0; i < NUM_DEXHANDS; ++i) {
        const uint16_t slave = DEXHAND_SLAVES[i];
        if (!ec_slave[slave].outputs || !ec_slave[slave].inputs) {
            printf("%s / Slave %u: DexHand PDO 指针为空\n",
                   DEXHAND_LABELS[i], slave);
            exit_code = 1;
            goto cleanup_no_threads;
        }
    }
    write_all_dexhands_disabled();

    /* Prepare the realtime thread while the bus is still in SAFE-OP.  It
     * performs mlock/scheduler/CPU-affinity setup, announces ready, and then
     * waits without touching SOEM.  The startup thread remains the sole PDO
     * owner throughout the following prewarm and OP transition. */
    thread_rc = pthread_create(&thread_ecat, NULL, ecat_loop, NULL);
    if (thread_rc != 0) {
        printf("创建 EtherCAT 实时线程失败: %s\n", strerror(thread_rc));
        exit_code = 1;
        goto cleanup_no_threads;
    }
    ecat_thread_started = 1;

    printf("DC / PDO 预热...\n");
    clock_gettime(CLOCK_MONOTONIC, &transition_cycle);
    for (i = 0; i < DC_STABILIZE_CYCLES; i++) {
        ec_send_processdata();
        wkc = receive_processdata_synced(EC_CYCLETIME_US);
        if (wkc < expectedWKC) {
            if (++prewarm_bad_wkc >= 100) {
                printf("PDO 预热失败: WKC %d/%d 连续异常 %d 次。\n",
                       wkc.load(), expectedWKC, prewarm_bad_wkc);
                exit_code = 1;
                goto cleanup_no_threads;
            }
        } else {
            prewarm_bad_wkc = 0;
        }
        for (int j = 0; j < NUM_JOINTS; j++) {
            uint16_t slave = JOINT_SLAVES[j];
            outputs_t *out = (outputs_t *)ec_slave[slave].outputs;
            inputs_t  *in  = (inputs_t  *)ec_slave[slave].inputs;
            if (out && in) {
                out->mode_op     = MODE_CSP;
                out->controlword = 0x0000;
                out->position    = in->position;
                out->velocity    = 0;
                out->torque      = 0;
            }
        }
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            tihu_outputs_t *out = (tihu_outputs_t *)ec_slave[TIHU_SLAVES[j]].outputs;
            tihu_inputs_t  *in  = (tihu_inputs_t  *)ec_slave[TIHU_SLAVES[j]].inputs;
            if (out && in) {
                /* Proven mixed CSP startup keeps TiHu PDO bytes zero until
                 * the EtherCAT application has acknowledged OP. */
                memset(out, 0, sizeof(*out));
            }
        }
        sleep_next_period(&transition_cycle);
    }
    printf("预热完成\n");

    if (!g_ecat_thread_ready.load(std::memory_order_acquire)) {
        printf("实时线程在PDO预热期间仍未就绪，禁止请求OP。\n");
        exit_code = 1;
        goto cleanup;
    }

    printf("请求 OP 状态...\n");
    ec_slave[0].state = EC_STATE_OPERATIONAL;
    /* csp_shareMm broadcasts OP before its first transition PDO frame. */
    op_request_wkc = ec_writestate(0);
    RT_DEBUG("OP 状态广播 WKC=%d（从站数=%d）\n", op_request_wkc, ec_slavecount);
    if (op_request_wkc <= 0) {
        printf("OP 状态广播失败，退出。\n");
        exit_code = 1;
        goto cleanup_no_threads;
    }

    /* Keep process data at the exact 1 ms DC cadence.  Do not call
     * ec_statecheck here: when OP has not arrived it unconditionally sleeps
     * 1 ms internally, which doubles this loop to about 2 ms after the
     * absolute-period sleep and prevents the DC servos from accepting OP. */
    clock_gettime(CLOCK_MONOTONIC, &transition_cycle);
    prewarm_bad_wkc = 0;
    for (int op_cycle = 0; op_cycle < ETHERCAT_OP_WAIT_CYCLES; ++op_cycle) {
        for (int j = 0; j < NUM_JOINTS; j++) {
            uint16_t slave = JOINT_SLAVES[j];
            outputs_t *out = (outputs_t *)ec_slave[slave].outputs;
            inputs_t  *in  = (inputs_t  *)ec_slave[slave].inputs;
            if (out && in) {
                out->controlword = 0x0000;
                out->mode_op     = MODE_CSP;
                out->position    = in->position;
                out->velocity    = 0;
                out->torque      = 0;
            }
        }
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            tihu_outputs_t *out = (tihu_outputs_t *)ec_slave[TIHU_SLAVES[j]].outputs;
            tihu_inputs_t  *in  = (tihu_inputs_t  *)ec_slave[TIHU_SLAVES[j]].inputs;
            if (out && in) {
                memset(out, 0, sizeof(*out));
            }
        }
        ec_send_processdata();
        wkc = receive_processdata_synced(EC_CYCLETIME_US);
        if (wkc < expectedWKC) {
            if (++prewarm_bad_wkc >= 100) {
                printf("OP 过渡 PDO 失败: WKC %d/%d 连续异常 %d 次。\n",
                       wkc.load(), expectedWKC, prewarm_bad_wkc);
                exit_code = 1;
                goto cleanup_no_threads;
            }
        } else {
            prewarm_bad_wkc = 0;
        }
        if (!op_request_retried && op_cycle == 100) {
            ec_slave[0].state = EC_STATE_OPERATIONAL;
            op_request_wkc = ec_writestate(0);
            op_request_retried = 1;
            printf("保持 1ms PDO 100 周期后重发一次 OP 请求，WKC=%d。\n",
                   op_request_wkc);
        }
        if ((op_cycle % 10) == 0) {
            uint16_t aggregate_state = 0;
            const int state_wkc = ec_BRD(0, ECT_REG_ALSTAT,
                                         sizeof(aggregate_state), &aggregate_state,
                                         EC_TIMEOUTRET);
            if (state_wkc > 0 &&
                (etohs(aggregate_state) & 0x000F) == EC_STATE_OPERATIONAL) {
                aggregate_op_reached = 1;
                sleep_next_period(&transition_cycle);
                break;
            }
        }
        sleep_next_period(&transition_cycle);
    }

    if (!aggregate_op_reached) {
        printf("OP等待超时：聚合AL状态未确认全部%d个从站进入OP。\n",
               DEDICATED_TOTAL_SLAVES);
        exit_code = 1;
        goto cleanup;
    }

    /* We have just woken on the boundary following the last startup PDO.
     * Release the already-prepared realtime thread now; its first operation
     * is the next PDO exchange, so there is no ec_readstate/printf/pthread
     * creation hole in the 1 kHz stream. */
    inOP = TRUE;
    g_ecat_thread_go.store(1, std::memory_order_release);
    for (int wait_cycle = 0;
         wait_cycle < 1000 &&
         !g_ecat_thread_active.load(std::memory_order_acquire) &&
         !stop_is_requested();
         ++wait_cycle) {
        const struct timespec active_wait = {0, 50000L};
        nanosleep(&active_wait, NULL);
    }
    if (!g_ecat_thread_active.load(std::memory_order_acquire)) {
        printf("实时线程未能接管1 kHz PDO循环。\n");
        exit_code = 1;
        goto cleanup;
    }
    printf("全部%d个从站已进入OP；实时线程已在周期边界无缝接管1 kHz PDO。\n",
           DEDICATED_TOTAL_SLAVES);

    for (i = 0; i < NUM_TIHU_JOINTS; ++i) {
        if (!tihu_joint_motion_safety_configured(i)) continue;
        tihu_inputs_t *in = (tihu_inputs_t *)ec_slave[TIHU_SLAVES[i]].inputs;
        const float actual_pos_rad = tihu_actual_pos_rad(in);
        const float actual_current_a = tihu_actual_current_a(in);
        if (!in || !std::isfinite(actual_pos_rad) || !std::isfinite(actual_current_a) ||
            actual_pos_rad < TIHU_ABS_MIN_RAD[i] || actual_pos_rad > TIHU_ABS_MAX_RAD[i] ||
            fabsf(actual_current_a) > TIHU_MAX_CURRENT_A[i]) {
            printf("%s/S%u 启动反馈超出安全范围: pos=%.6frad current=%.3fA\n",
                   TIHU_LABELS[i], TIHU_SLAVES[i],
                   actual_pos_rad, actual_current_a);
            exit_code = 1;
            goto cleanup_no_threads;
        }
    }


    printf("等待双臂14轴与TiHu4轴 CIA402 Operation enabled，并检查双手PDO...\n");
    wait_start = now_sec();
    while (!g_all_enabled && !stop_is_requested()) {
        const int reported_phase =
            g_tihu_official_phase_report.load(std::memory_order_acquire);
        if (reported_phase != main_reported_tihu_phase && reported_phase >= 0) {
            const double report_now = now_sec();
            if (main_reported_tihu_phase >= 0 && main_tihu_phase_report_time > 0.0) {
                RT_DEBUG("  上一阶段实耗 %.3f s；RT rebases=%lu, >=1ms=%lu\n",
                       report_now - main_tihu_phase_report_time,
                       g_cycle_rebase_count.load(std::memory_order_relaxed),
                       g_cycle_late_over_1ms.load(std::memory_order_relaxed));
            }
            if (reported_phase < TIHU_OFFICIAL_ENABLE_PHASES) {
                printf("[TiHu official CSP] phase %d/%d: mode=%d cw=0x%04X, "
                       "4000 x 1 ms\n",
                       reported_phase + 1, TIHU_OFFICIAL_ENABLE_PHASES,
                       (int)TIHU_OFFICIAL_MODES[reported_phase],
                       TIHU_OFFICIAL_CONTROLWORDS[reported_phase]);
            } else {
                printf("TiHu官方七阶段完成；开始使能双臂14轴。\n");
            }
            main_reported_tihu_phase = reported_phase;
            main_tihu_phase_report_time = report_now;
        }
        if (now_sec() - wait_start > CIA402_ENABLE_WAIT_SEC) {
            printf("等待使能超时：elapsed=%.3fs, WKC=%d/%d, DCdelta=%+lldns, "
                   "toff=%+lldns, max_late=%.1fus, rebases=%lu, >=1ms=%lu。\n",
                   now_sec() - wait_start, wkc.load(), expectedWKC,
                   (long long)g_dc_delta_ns.load(std::memory_order_relaxed),
                   (long long)g_dc_offset_ns.load(std::memory_order_relaxed),
                   g_cycle_max_wake_late_ns.load(std::memory_order_relaxed) / 1000.0,
                   g_cycle_rebase_count.load(std::memory_order_relaxed),
                   g_cycle_late_over_1ms.load(std::memory_order_relaxed));
            printf("当前状态：\n");
            for (int j = 0; j < NUM_JOINTS; j++) {
                uint16_t slave = JOINT_SLAVES[j];
                inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
                if (in) {
                    printf("  %s/S%u sw=0x%04X state=%s mode_display=%d\n",
                           JOINT_LABELS[j], slave, in->statusword,
                           cia402_state_name(in->statusword), in->mode_display);
                }
            }
            for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
                tihu_inputs_t *in = (tihu_inputs_t *)ec_slave[TIHU_SLAVES[j]].inputs;
                if (in) {
                    printf("  %s/S%u sw=0x%04X state=%s pos=%.4f rad vel=%.4f rad/s\n",
                           TIHU_LABELS[j], TIHU_SLAVES[j], in->statusword,
                           cia402_state_name(in->statusword),
                           tihu_actual_pos_rad(in), tihu_606c_to_output_deg_s(j, in->velocity) * robot_ipc::RAD);
                }
            }
            exit_code = 1;
            goto cleanup;
        }
        osal_usleep(10000);
    }

    if (stop_is_requested()) goto cleanup;

    printf("双臂14轴与TiHu4轴全部Operation-enabled，双手PDO有效且保持禁用；"
           "WKC=%d/%d，DCdelta=%+lldns，toff=%+lldns，max_late=%.1fus，"
           "rebases=%lu，>=1ms=%lu。\n",
           wkc.load(), expectedWKC,
           (long long)g_dc_delta_ns.load(std::memory_order_relaxed),
           (long long)g_dc_offset_ns.load(std::memory_order_relaxed),
           g_cycle_max_wake_late_ns.load(std::memory_order_relaxed) / 1000.0,
           g_cycle_rebase_count.load(std::memory_order_relaxed),
           g_cycle_late_over_1ms.load(std::memory_order_relaxed));

    osal_usleep(200000);

    for (i = 0; i < NUM_JOINTS; i++) {
        uint16_t slave = JOINT_SLAVES[i];
        inputs_t *in = (inputs_t *)ec_slave[slave].inputs;
        if (in) {
            g_start_counts[i] = in->position;
            g_hold_raw[i] = in->position;
            g_hold_raw_valid[i] = 1;
        }
    }
    if (g_tihu_brake_hold) {
        printf("TiHu 使能即锁目标（抱闸打开同刻起位置环保持）；锁存后位移:");
        for (i = 0; i < NUM_TIHU_JOINTS; ++i) {
            tihu_inputs_t *in = (tihu_inputs_t *)ec_slave[TIHU_SLAVES[i]].inputs;
            if (!in || !g_tihu_latch_valid[i].load(std::memory_order_relaxed)) {
                printf(" %s=未锁", TIHU_LABELS[i]);
                continue;
            }
            const double moved_deg =
                (double)(in->position - g_tihu_latch_counts[i].load(std::memory_order_relaxed)) /
                TIHU_ENCODER_COUNTS_PER_RAD * 180.0 / M_PI;
            printf(" %s=%+.3fdeg", TIHU_LABELS[i], moved_deg);
        }
        printf("（这就是抱闸空窗被外力推动的量；接近 0 表示空窗已消除）\n");
    }
    printf("TiHu 启动保持绝对位置已记录（不是机械零位）:");
    for (i = 0; i < NUM_TIHU_JOINTS; ++i) {
        tihu_inputs_t *in = (tihu_inputs_t *)ec_slave[TIHU_SLAVES[i]].inputs;
        if (in) {
            printf(" %s=%.3fdeg", TIHU_LABELS[i],
                   g_tihu_zero_rad[i].load() * 180.0 / M_PI);
        }
    }
    printf("\n");

    /* 安全启动：进入 OP 后关闭末端回中，也不立即开启全轴零力。
     * 先让 0x607A 跟随当前位置，并在重力 ramp 稳定后自动采集 tq_fb 零偏。
     * 标定完成后手动输入 m 1 开启纯关节零力拖动；如需要自动开启，可输入 tb 1。
     */
    g_ee_admit_enable = 0;
    g_ee_home_valid = 0;
    g_ee_last_pos_valid = 0;
    g_zero_force_enable = 0;
    for (int jj = 0; jj < NUM_JOINTS; ++jj) {
        g_ee_target_valid[jj] = 0;
        g_ee_return_qdot_deg_s[jj] = 0.0;
        g_ee_target_velocity_raw[jj] = 0;
        g_zero_force_target_valid[jj] = 0;
        g_zero_force_ext_raw[jj] = 0.0;
        g_zero_force_ext_raw_filt[jj] = 0.0;
        g_zero_force_cmd_vel_deg_s[jj] = 0.0;
        zero_force_startup_vel_state_reset(jj);
    }
#if DUAL_ARM_DEXHAND_ARM_POSITION_CONTROL
    printf("安全启动：双臂和TiHu保持实测姿态，双手保持禁用；"
           "只响应显式aj/tj/hand位置命令。\n");
#elif ZERO_FORCE_AUTO_BIAS_ON_START
    zero_force_bias_start(ZERO_FORCE_AUTO_ENABLE_AFTER_BIAS);
    printf("安全启动：m=0, e=0，不回 home；正在等待 gravity ramp 稳定后自动标定 torque bias。标定完成后输入 m 1 开启纯零力拖动。\n");
#else
    printf("安全启动：m=0, e=0，不回 home；请静止输入 tb 标定 torque bias，再输入 m 1 开启纯零力拖动。\n");
#endif

    thread_rc = pthread_create(&thread_cmd, NULL, command_loop, NULL);
    if (thread_rc != 0) {
        printf("创建命令线程失败: %s\n", strerror(thread_rc));
        exit_code = 1;
        goto cleanup;
    }
    command_thread_started = 1;

    run_hold_free_monitor();

cleanup:
    keep_running = 0;
    stop_requested = 1;
    if (ecat_thread_started) {
        pthread_join(thread_ecat, NULL);
        ecat_thread_started = 0;
    }
    if (check_thread_started) {
        pthread_join(thread_check, NULL);
        check_thread_started = 0;
    }
    if (command_thread_started) {
        pthread_join(thread_cmd, NULL);
        command_thread_started = 0;
    }
#ifdef ARM_CSP_ALL_SWITCH_PROBE
#ifdef ARM_CSP_MBX_SLICED_PROBE
    /* Both threads are joined; flush whatever the PDO thread recorded last. */
    drain_arm_csp_sliced_log();
    printf("ARM CSP sliced totals: datagrams=%llu max_step=%.3fms "
           "(one datagram per 1 ms cycle; idle cycles cost nothing)\n",
           (unsigned long long)g_arm_csp_sliced_datagrams.load(std::memory_order_relaxed),
           g_arm_csp_sliced_max_step_ns.load(std::memory_order_relaxed) / 1e6);
#endif
    print_arm_csp_wkc_flight_recorder();
#endif
    if (g_tihu_quick_stop || g_any_fault) exit_code = 1;
    if (g_tihu_quick_stop || g_any_fault) print_fault_codes_once();
    ipc_print_hand_guard_summary(); // non-RT, after all control/CLI threads joined
    printf("Arm 606C shadow (active): cycles=%llu above_10deg_s=%llu first_rt_ns=%llu peak_deg_s=%.3f axis=%s\n",
           (unsigned long long)ipc_speed_stats.cycles, (unsigned long long)ipc_speed_stats.above_ten,
           (unsigned long long)ipc_speed_stats.first_ns, ipc_speed_stats.peak_rad_s / robot_ipc::RAD,
           ipc_speed_stats.peak_rad_s ? robot_ipc::NAMES[ipc_speed_stats.peak_joint] : "none");

cleanup_no_threads:
    /* Some startup failures can occur after the realtime thread has been
     * prepared but before it owns PDOs.  Wake and join it before closing the
     * SOEM socket; on the normal cleanup path ecat_thread_started is already
     * cleared, so this remains a no-op. */
    if (ecat_thread_started) {
        keep_running = 0;
        stop_requested = 1;
        g_ecat_thread_go.store(1, std::memory_order_release);
        pthread_join(thread_ecat, NULL);
        ecat_thread_started = 0;
    }
    inOP = FALSE;
    for (i = 0; i < NUM_JOINTS; i++) {
        uint16_t slave = JOINT_SLAVES[i];
        if (slave <= ec_slavecount && ec_slave[slave].hasdc) {
            ec_dcsync0(slave, FALSE, 0, 0);
        }
    }
    for (i = 0; i < NUM_TIHU_JOINTS; ++i) {
        uint16_t slave = TIHU_SLAVES[i];
        if (slave <= ec_slavecount && ec_slave[slave].hasdc) {
            ec_dcsync0(slave, FALSE, 0, 0);
        }
    }
    for (i = 0; i < NUM_DEXHANDS; ++i) {
        const uint16_t slave = DEXHAND_SLAVES[i];
        if (slave <= ec_slavecount && ec_slave[slave].hasdc) {
            ec_dcsync0(slave, FALSE, 0, 0);
        }
    }

    ec_slave[0].state = EC_STATE_SAFE_OP;
    ec_writestate(0);
    ec_statecheck(0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4);

    ec_slave[0].state = EC_STATE_PRE_OP;
    ec_writestate(0);
    ec_statecheck(0, EC_STATE_PRE_OP, EC_TIMEOUTSTATE * 4);

#ifdef ARM_CSP_ALL_SWITCH_PROBE
    for (int j = 0; j < NUM_JOINTS; ++j) {
        if (!g_arm_csp_kp_may_have_changed[j].load(std::memory_order_acquire)) continue;
        const uint16_t slave = JOINT_SLAVES[j];
        if (slave > ec_slavecount ||
            ec_slave[slave].eep_man != ARM_EEPROM_VENDOR_ID ||
            ec_slave[slave].eep_id != ARM_EEPROM_PRODUCT_CODE ||
            ec_slave[slave].state != EC_STATE_PRE_OP) {
            printf("%s CSP cleanup cannot verify PRE-OP identity/state; check 0x60FB:01 before next use.\n",
                   JOINT_LABELS[j]);
            exit_code = 1; continue;
        }
        int16_t zero = 0, check = INT16_MIN;
        int size = sizeof(check);
        const int wrote = ec_SDOwrite(slave, KP_INDEX, KP_SUBINDEX, FALSE,
                                      sizeof(zero), &zero, EC_TIMEOUTRXM);
        const int read = wrote > 0 ? ec_SDOread(slave, KP_INDEX, KP_SUBINDEX,
                                                FALSE, &size, &check, EC_TIMEOUTRXM) : 0;
        const bool ok = wrote > 0 && read > 0 && size == (int)sizeof(check) && check == 0;
        printf("%s CSP cleanup Kp=0: write=%d read=%d value=%d %s\n",
               JOINT_LABELS[j], wrote, read, (int)check, ok ? "OK" : "FAILED");
        if (!ok) exit_code = 1;
    }
#ifdef ARM_CSP_MBX_SLICED_PROBE
    for (int j = 0; j < NUM_JOINTS; ++j) {
        if (!g_arm_csp_kd_may_have_changed[j].load(std::memory_order_acquire)) continue;
        const uint16_t slave = JOINT_SLAVES[j];
        if (slave > ec_slavecount ||
            ec_slave[slave].eep_man != ARM_EEPROM_VENDOR_ID ||
            ec_slave[slave].eep_id != ARM_EEPROM_PRODUCT_CODE ||
            ec_slave[slave].state != EC_STATE_PRE_OP) {
            printf("%s CSP cleanup cannot verify PRE-OP identity/state; check 0x60FB:02 before next use.\n",
                   JOINT_LABELS[j]);
            exit_code = 1; continue;
        }
        const int16_t drag = drag_kd_for_joint(j);
        int16_t check = INT16_MIN;
        int size = sizeof(check);
        const int wrote = ec_SDOwrite(slave, KD_INDEX, KD_SUBINDEX, FALSE,
                                      sizeof(drag), &drag, EC_TIMEOUTRXM);
        const int read = wrote > 0 ? ec_SDOread(slave, KD_INDEX, KD_SUBINDEX,
                                                FALSE, &size, &check, EC_TIMEOUTRXM) : 0;
        const bool ok = wrote > 0 && read > 0 && size == (int)sizeof(check) && check == drag;
        printf("%s CSP cleanup Kd=%d(drag): write=%d read=%d value=%d %s\n",
               JOINT_LABELS[j], (int)drag, wrote, read, (int)check, ok ? "OK" : "FAILED");
        if (!ok) exit_code = 1;
    }
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        if (!g_tihu_pid_written[j]) continue;
        static const uint16_t idx[4] = {0x60FB, 0x60FB, 0x60F9, 0x60F9};
        static const uint8_t sub[4] = {0x01, 0x02, 0x01, 0x02};
        const uint16_t slave = TIHU_SLAVES[j];
        if (slave > ec_slavecount ||
            ec_slave[slave].eep_man != TIHU_EEPROM_VENDOR_ID ||
            ec_slave[slave].eep_id != TIHU_EEPROM_PRODUCT_CODE ||
            ec_slave[slave].state != EC_STATE_PRE_OP) {
            printf("%s TiHu PID cleanup cannot verify PRE-OP identity/state; restore 0x60FB/0x60F9 to %d/%d/%d/%d manually.\n",
                   TIHU_LABELS[j], g_tihu_csp_pid_readback[j][0], g_tihu_csp_pid_readback[j][1],
                   g_tihu_csp_pid_readback[j][2], g_tihu_csp_pid_readback[j][3]);
            exit_code = 1; continue;
        }
        int16_t back[4] = {0};
        bool ok = true;
        for (int k = 0; k < 4; ++k) {
            const bool one = write_single_sdo_i16(slave, idx[k], sub[k], g_tihu_csp_pid_readback[j][k]) == 0 &&
                             read_single_sdo_i16(slave, idx[k], sub[k], &back[k]) == 0 &&
                             back[k] == g_tihu_csp_pid_readback[j][k];
            ok = ok && one;
        }
        printf("%s TiHu PID cleanup restore %d/%d/%d/%d readback=%d/%d/%d/%d %s\n",
               TIHU_LABELS[j], g_tihu_csp_pid_readback[j][0], g_tihu_csp_pid_readback[j][1],
               g_tihu_csp_pid_readback[j][2], g_tihu_csp_pid_readback[j][3],
               back[0], back[1], back[2], back[3], ok ? "OK" : "FAILED");
        if (!ok) exit_code = 1;
    }
#endif
#endif

#ifdef ARM_CSP_L1_SWITCH_PROBE
    if (g_l1_csp_kp_may_have_changed.load(std::memory_order_acquire) &&
        ec_slavecount >= 2 && JOINT_SLAVES[0] == 2U &&
        ec_slave[2].eep_man == ARM_EEPROM_VENDOR_ID &&
        ec_slave[2].eep_id == ARM_EEPROM_PRODUCT_CODE &&
        ec_slave[2].state == EC_STATE_PRE_OP) {
        int16_t zero = 0, check = INT16_MIN;
        int size = sizeof(check);
        const int wrote = ec_SDOwrite(2U, KP_INDEX, KP_SUBINDEX, FALSE,
                                      sizeof(zero), &zero, EC_TIMEOUTRXM);
        const int read = wrote > 0 ? ec_SDOread(2U, KP_INDEX, KP_SUBINDEX,
                                                FALSE, &size, &check, EC_TIMEOUTRXM) : 0;
        printf("L1 CSP cleanup Kp=0: write=%d read=%d value=%d %s\n",
               wrote, read, (int)check,
               (wrote > 0 && read > 0 && size == (int)sizeof(check) && check == 0) ?
                   "OK" : "FAILED; check drive before next use");
        if (wrote <= 0 || read <= 0 || size != (int)sizeof(check) || check != 0)
            exit_code = 1;
    } else if (g_l1_csp_kp_may_have_changed.load(std::memory_order_acquire)) {
        printf("L1 CSP cleanup unable to verify PRE-OP identity/state; check 0x60FB:01 before next use.\n");
        exit_code = 1;
    }
#endif

    ec_close();
    printf("已退出。\n");
    return exit_code;
}

static void print_usage(const char *program)
{
    printf("Usage: %s --hardware <ethercat-interface> [--urdf path] [--shm /name] "
           "[--hand-control-mode position|impedance] "
           "[--hand-stiffness-raw 0..65535] [--hand-vendor-direct] [--hand-position-poses | --hand-profiles DIR] "
           "[--hand-zero-frame-tolerant] [--verbose]\n"
           "不加 --hardware 不连接硬件；请从 SOEM-demo 根目录启动以加载 TiHu 标定。\n"
           "默认SHM: %s；hand reset -> 上游发布新指令 -> shm arm。\n"
           "手模式默认position(0x22)；impedance(0x33)仅用于受控标定，且必须显式给刚度。\n"
           "手刚度默认0；非零值按文档乘0.001，厂家GUI的20对应raw=20000。\n"
           "--hand-vendor-direct仅用于0x33/raw=0对照：直接下发合法目标，不施加手目标\n"
           "斜坡/反馈领先钳制/跟踪误差停机；保留复位、协议限位、故障与通信保护。\n"
           "--hand-zero-frame-tolerant仅供上述对照测试：单指全零时保持原目标/反馈，\n"
           "最长3帧且不超过20ms；真实故障、连续%d次WKC异常和持续丢反馈仍停机。\n"
           "arm_mode=0: 零力；arm_mode=1: 软件Kp/Kd柔性位置控制。\n"
           "--right-arm-pdo 发布同周期右臂编码器和原始 0x6077 遥测。\n"
           "输入 h 查看命令；默认简要日志，--verbose 显示启动明细。\n",
           program, robot_ipc::DEFAULT_SHM, WKC_BAD_LIMIT);
}

int main(int argc, char *argv[])
{
    if (argc == 2 && (strcmp(argv[1], "--help") == 0 || strcmp(argv[1], "-h") == 0)) {
        print_usage(argv[0]); return 0;
    }
    if (argc < 3 || strcmp(argv[1], "--hardware") != 0 || argv[2][0] == '-') {
        print_usage(argv[0]); return 1;
    }
    std::string shm_name = robot_ipc::DEFAULT_SHM;
    bool right_arm_pdo = false;
    const char *urdf_path = g_pin_urdf_path;
    bool have_urdf = false, have_shm = false, have_hand_stiffness = false;
    bool have_hand_mode = false, have_vendor_direct = false;
    bool have_zero_frame_tolerant = false;
    for (int i = 3; i < argc; ++i) {
        if (strcmp(argv[i], "--verbose") == 0) { rt_verbose = true; continue; }
        if (strcmp(argv[i], "--auto-hand-reset") == 0 ||
            strcmp(argv[i], "--auto-shm-arm") == 0 ||
            strcmp(argv[i], "--auto-start") == 0) {
#ifdef ARM_CSP_MBX_SLICED_PROBE
            const bool both = strcmp(argv[i], "--auto-start") == 0;
            g_auto_hand_reset |= both || strcmp(argv[i], "--auto-hand-reset") == 0;
            g_auto_shm_arm |= both || strcmp(argv[i], "--auto-shm-arm") == 0;
            continue;
#else
            fprintf(stderr, "%s在本构建中不可用（回滚版 robot_rt_shm_legacy_soft 没有驱动CSP功能）。\n", argv[i]);
            return 1;
#endif
        }
        if (strcmp(argv[i], "--no-hand-reset-home") == 0) {
            g_dexhand_reset_home = false;
            continue;
        }
        if (strcmp(argv[i], "--stop-on-command-loss") == 0) {
            ipc_keep_alive_on_command_loss = false;
            continue;
        }
        if (strcmp(argv[i], "--right-arm-pdo") == 0) {
            right_arm_pdo = true;
            continue;
        }
        if (strcmp(argv[i], "--no-shm-release") == 0) {
            ipc_allow_release = false;
            continue;
        }
        if (strcmp(argv[i], "--no-tihu-brake-hold") == 0) {
            g_tihu_brake_hold = false;
            continue;
        }
        if (strcmp(argv[i], "--hand-lead-deg") == 0) {
            char *end = nullptr;
            const double deg = ++i < argc ? strtod(argv[i], &end) : 0.0;
            if (!end || *end != '\0' || !(deg >= 0.5) ||
                !(deg <= DEXHAND_CMD_ERROR_STOP_DEG - 1.0)) {
                fprintf(stderr, "--hand-lead-deg需要0.5..%.1f度（须低于%.1f度的跟踪误差停机阈值）。\n",
                        DEXHAND_CMD_ERROR_STOP_DEG - 1.0, (double)DEXHAND_CMD_ERROR_STOP_DEG);
                return 1;
            }
            g_dexhand_cmd_lead_deg = deg;
            continue;
        }
        if (strcmp(argv[i], "--shm-arm-wait") == 0) {
#ifdef ARM_CSP_MBX_SLICED_PROBE
            char *end = nullptr;
            const double sec = ++i < argc ? strtod(argv[i], &end) : 0.0;
            if (!end || *end != '\0' || !(sec >= 0.5) || !(sec <= 600.0)) {
                fprintf(stderr, "--shm-arm-wait需要0.5..600秒，例如 --shm-arm-wait 120。\n");
                return 1;
            }
            g_shm_arm_wait_ns = uint64_t(llround(sec * 1e9));
            continue;
#else
            fprintf(stderr, "--shm-arm-wait在本构建中不可用（回滚版 robot_rt_shm_legacy_soft 没有驱动CSP功能）。\n");
            return 1;
#endif
        }
        if (strcmp(argv[i], "--hand-limit-state-strict") == 0) {
#ifdef ARM_CSP_MBX_SLICED_PROBE
            g_dexhand_limit_state_strict = true;
            continue;
#else
            fprintf(stderr, "--hand-limit-state-strict在本构建中不可用（回滚版 robot_rt_shm_legacy_soft 没有驱动CSP功能）。\n");
            return 1;
#endif
        }
        if (strcmp(argv[i], "--no-csp-defaults") == 0) {
#ifdef ARM_CSP_MBX_SLICED_PROBE
            g_csp_tuned_defaults = false;
            continue;
#else
            fprintf(stderr, "--no-csp-defaults在本构建中不可用（回滚版 robot_rt_shm_legacy_soft 没有驱动CSP功能）。\n");
            return 1;
#endif
        }
        if (strcmp(argv[i], "--hand-vendor-direct") == 0) {
            if (have_vendor_direct) {
                fprintf(stderr, "--hand-vendor-direct只能指定一次。\n"); return 1;
            }
            g_dexhand_vendor_direct = have_vendor_direct = true;
            continue;
        }
        if (strcmp(argv[i], "--hand-profiles") == 0) {
            if (g_dexhand_position_poses || ++i>=argc || !hand_profiles.load(argv[i])) {
                fprintf(stderr,"V18 --hand-profiles 需要可选模式参数目录，模式由 Orin 请求。\n");
                return 1;
            }
            g_dexhand_position_poses=true;
            continue;
        }
        if (strcmp(argv[i], "--hand-position-poses") == 0) {
            if (g_dexhand_position_poses) {
                fprintf(stderr, "--hand-position-poses只能指定一次。\n"); return 1;
            }
            g_dexhand_position_poses = true;
            continue;
        }
        if (strcmp(argv[i], "--tihu-csp-pid") == 0) {
#ifdef ARM_CSP_MBX_SLICED_PROBE
            int v[4] = {0};
            int axis = -1; // -1: all four
            char extra = 0;
            const char *spec = ++i < argc ? argv[i] : "";
            if (spec[0] == 'T' && spec[1] >= '1' && spec[1] <= '4' && spec[2] == '=') {
                axis = spec[1] - '1';
                spec += 3;
            }
            if (sscanf(spec, "%d/%d/%d/%d%c", &v[0], &v[1], &v[2], &v[3], &extra) != 4) {
                fprintf(stderr, "--tihu-csp-pid格式为 [T1..T4=]P/D/VP/VI，例如 T3=1000/500/600/400。\n");
                return 1;
            }
            for (int k = 0; k < 4; ++k) {
                if (v[k] < 0 || v[k] > TIHU_PID_MAX[k]) {
                    fprintf(stderr, "--tihu-csp-pid 第%d项超出0..%d。\n", k + 1, TIHU_PID_MAX[k]);
                    return 1;
                }
            }
            for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
                if (axis >= 0 && j != axis) continue;
                if (g_tihu_pid_override_axis[j]) {
                    fprintf(stderr, "--tihu-csp-pid 对 %s 重复指定。\n", TIHU_LABELS[j]);
                    return 1;
                }
                g_tihu_pid_override_axis[j] = true;
                for (int k = 0; k < 4; ++k) g_tihu_pid_override_value[j][k] = int16_t(v[k]);
            }
            g_tihu_pid_override = true;
            continue;
#else
            fprintf(stderr, "--tihu-csp-pid在本构建中不可用（回滚版 robot_rt_shm_legacy_soft 没有驱动CSP功能）。\n");
            return 1;
#endif
        }
        if (strcmp(argv[i], "--hand-zero-frame-tolerant") == 0) {
            if (have_zero_frame_tolerant) {
                fprintf(stderr, "--hand-zero-frame-tolerant只能指定一次。\n"); return 1;
            }
            g_dexhand_zero_frame_tolerant = have_zero_frame_tolerant = true;
            continue;
        }
        if (strcmp(argv[i], "--shm") == 0) {
            if (have_shm || ++i >= argc || argv[i][0] != '/') {
                fprintf(stderr, "--shm 需要唯一的 /name。\n"); return 1;
            }
            shm_name = argv[i]; have_shm = true; continue;
        }
        if (strcmp(argv[i], "--hand-stiffness-raw") == 0) {
            if (have_hand_stiffness || ++i >= argc) {
                fprintf(stderr, "--hand-stiffness-raw 需要唯一的0..65535整数。\n");
                return 1;
            }
            char *end = nullptr;
            errno = 0;
            const unsigned long value = strtoul(argv[i], &end, 10);
            if (errno || !argv[i][0] || !end || *end || value > UINT16_MAX) {
                fprintf(stderr, "--hand-stiffness-raw 必须为0..65535整数。\n");
                return 1;
            }
            g_dexhand_stiffness_raw = static_cast<uint16_t>(value);
            have_hand_stiffness = true;
            continue;
        }
        if (strcmp(argv[i], "--hand-control-mode") == 0) {
            if (have_hand_mode || ++i >= argc) {
                fprintf(stderr, "--hand-control-mode 需要唯一的position或impedance。\n");
                return 1;
            }
            if (strcmp(argv[i], "position") == 0)
                g_dexhand_shm_control_mode = DEXHAND_MODE_POSITION;
            else if (strcmp(argv[i], "impedance") == 0)
                g_dexhand_shm_control_mode = DEXHAND_MODE_IMPEDANCE;
            else {
                fprintf(stderr, "--hand-control-mode 只能是position或impedance。\n");
                return 1;
            }
            have_hand_mode = true;
            continue;
        }
        if (strcmp(argv[i], "--urdf") == 0) {
            if (++i >= argc || argv[i][0] == '-') {
                fprintf(stderr, "--urdf 缺少路径。\n"); return 1;
            }
        } else if (argv[i][0] == '-') {
            fprintf(stderr, "未知参数: %s\n", argv[i]); return 1;
        }
        if (have_urdf) { fprintf(stderr, "只能指定一个URDF路径。\n"); return 1; }
        urdf_path = argv[i]; have_urdf = true;
    }
    if (hand_profiles.mask && (have_hand_mode || have_hand_stiffness)) {
        fprintf(stderr,"Do not mix --hand-profiles with legacy mode or stiffness flags.\n"); return 1;
    }
    if (g_dexhand_position_poses && (g_dexhand_vendor_direct || g_dexhand_zero_frame_tolerant ||
        g_dexhand_shm_control_mode != DEXHAND_MODE_POSITION || g_dexhand_stiffness_raw != 0)) {
        fprintf(stderr, "--hand-position-poses requires position/raw=0; no vendor-direct or zero-frame-tolerant.\n");
        return 1;
    }
    if (g_dexhand_shm_control_mode == DEXHAND_MODE_IMPEDANCE &&
        !have_hand_stiffness) {
        fprintf(stderr, "impedance模式必须显式指定--hand-stiffness-raw，避免意外采用未知系统默认刚度。\n");
        return 1;
    }
    if (g_dexhand_vendor_direct &&
        (g_dexhand_shm_control_mode != DEXHAND_MODE_IMPEDANCE ||
         !have_hand_stiffness || g_dexhand_stiffness_raw != 0)) {
        fprintf(stderr, "--hand-vendor-direct需要impedance模式且显式指定--hand-stiffness-raw 0。\n");
        return 1;
    }
    if (g_dexhand_zero_frame_tolerant && !g_dexhand_vendor_direct) {
        fprintf(stderr, "--hand-zero-frame-tolerant只能与--hand-vendor-direct同时使用。\n");
        return 1;
    }
    ipc_hand_guard.use_test_hold_budget(g_dexhand_zero_frame_tolerant);
#ifdef ARM_CSP_MBX_SLICED_PROBE
    if (g_csp_tuned_defaults) {
        for (int j = 0; j < NUM_JOINTS; ++j) {
            if (ARM_CSP_TUNED_KD[j] < 0 || ARM_CSP_TUNED_KD[j] > ARM_CSP_KD_MAX) {
                fprintf(stderr, "内部默认Kd超出上限：%s=%d\n", JOINT_LABELS[j], ARM_CSP_TUNED_KD[j]);
                return 1;
            }
            g_arm_csp_kd_request[j].store(ARM_CSP_TUNED_KD[j], std::memory_order_release);
            g_arm_csp_kd_custom[j].store(true, std::memory_order_release);
            g_arm_csp_vff_permille[j].store(ARM_CSP_TUNED_VFF_PERMILLE, std::memory_order_release);
            g_arm_csp_ref_ff_permille[j].store(ARM_CSP_TUNED_FF_PERMILLE[j], std::memory_order_release);
            g_arm_csp_ref_ff_custom[j].store(true, std::memory_order_release);
        }
        g_tihu_lead_mdeg.store(TIHU_TUNED_LEAD_MDEG, std::memory_order_release);
        g_tihu_clamp_reset.store(TIHU_TUNED_CLAMP_RESET, std::memory_order_release);
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
            if (TIHU_TUNED_PID[j][0] == 0 || g_tihu_pid_override_axis[j]) continue; // explicit option wins
            g_tihu_pid_override_axis[j] = true;
            for (int k = 0; k < 4; ++k)
                g_tihu_pid_override_value[j][k] = TIHU_TUNED_PID[j][k];
            g_tihu_pid_override = true;
        }
        printf("CSP TUNED DEFAULTS (2026-09-17): arm drive-position Kd");
        for (int j = 0; j < NUM_JOINTS; ++j) printf(" %s=%d", JOINT_LABELS[j], ARM_CSP_TUNED_KD[j]);
        printf("; vff=%.1f; ff", ARM_CSP_TUNED_VFF_PERMILLE / 1000.0);
        for (int j = 0; j < NUM_JOINTS; ++j) printf(" %s=%.1f", JOINT_LABELS[j], ARM_CSP_TUNED_FF_PERMILLE[j] / 1000.0);
        printf("\nCSP TUNED DEFAULTS: TiHu lead=%.1fdeg reset-on-clamp=%s",
               TIHU_TUNED_LEAD_MDEG / 1000.0, TIHU_TUNED_CLAMP_RESET ? "on" : "off");
        for (int j = 0; j < NUM_TIHU_JOINTS; ++j)
            if (TIHU_TUNED_PID[j][0] != 0)
                printf("; %s PID %d/%d/%d/%d", TIHU_LABELS[j], TIHU_TUNED_PID[j][0],
                       TIHU_TUNED_PID[j][1], TIHU_TUNED_PID[j][2], TIHU_TUNED_PID[j][3]);
        printf("（PRE-OP写入，退出回写）。Use --no-csp-defaults for the untuned baseline.\n");
    } else {
        printf("CSP TUNED DEFAULTS disabled (--no-csp-defaults): drag Kd, vff=0, EE-return ff, TiHu lead 0.5/reset on, no PID write unless --tihu-csp-pid.\n");
    }
#endif
#ifdef ARM_CSP_MBX_SLICED_PROBE
    // Arm-debug candidate: do not let single-finger zero blocks keep
    // interrupting arm tuning. Opt-in through the same explicit flag.
    if (g_dexhand_zero_frame_tolerant) ipc_hand_guard.use_arm_debug_tolerance();
#endif
    // Validate all options before creating SHM or entering hardware startup.
    if(!hand_profiles.mask) printf("DexHand SHM control: mode=%s(0x%02X) stiffness raw=%u coefficient=%.3f%s\n",
           g_dexhand_shm_control_mode == DEXHAND_MODE_IMPEDANCE ? "impedance" : "position",
           static_cast<unsigned>(g_dexhand_shm_control_mode),
           static_cast<unsigned>(g_dexhand_stiffness_raw),
           g_dexhand_stiffness_raw * 0.001,
           g_dexhand_stiffness_raw ? " (commissioning override)" : " (legacy default)");
    if (g_dexhand_position_poses)
        printf("S600 等待 Orin 选模式，可用模式掩码 %u (1=position,2=impedance,4=force)\n",hand_profiles.mask);
    if (!g_dexhand_vendor_direct && !g_dexhand_position_poses)
        printf("DexHand 下发角超前限幅 %.1f 度，跟踪误差停机阈值 %.1f 度"
               "（超前量须大于手指自身约 1 度的位置环死区，否则手指会停在半路不再前进）。\n",
               g_dexhand_cmd_lead_deg, (double)DEXHAND_CMD_ERROR_STOP_DEG);
    if (g_dexhand_vendor_direct)
        printf("DexHand vendor comparison: direct 0x33/default-stiffness targets; no hand command ramp, feedback-lead clamp or tracking-error stop.\n");
#ifdef ARM_CSP_MBX_SLICED_PROBE
#ifdef ARM_CSP_MBX_SLICED_PROBE
    if (g_auto_hand_reset || g_auto_shm_arm)
        printf("AUTO START: 由RT自动执行 %s%s%s；%s拒绝条件、急停与其余保护不变。\n",
               g_auto_hand_reset ? "hand reset" : "",
               (g_auto_hand_reset && g_auto_shm_arm) ? " 与 " : "",
               g_auto_shm_arm ? "shm arm（等检测到新鲜48轴指令流后）" : "",
               g_auto_hand_reset ? "自动复位时手指会运动，" : "");
    if (g_shm_arm_wait_ns != robot_ipc::ARM_WAIT_NS) {
        ipc_gate.arm_wait_ns = g_shm_arm_wait_ns;
        printf("SHM ARM WAIT: %.1fs（默认0.5s）。可先 shm arm 再启动桥接/GUI；首包仍须新鲜、"
               "同一writer且与实测角差<1°(手<5°)，超时仍按协调停机处理。\n",
               g_shm_arm_wait_ns / 1e9);
    }
#endif
    printf("HAND RESET HOME: %s\n", g_dexhand_reset_home ?
           "复位完成后自动把手指送回 0 度（带故障的手指跳过；该段运动失败只回待机，不停机）；"
           "--no-hand-reset-home 关闭。" :
           "--no-hand-reset-home：复位后停在厂家初始位姿，不再送回 0 度。");
    printf("HAND 0x0002 POLICY: %s\n", g_dexhand_limit_state_strict ?
           "--hand-limit-state-strict：任一 0x0002 仍按故障停机。" :
           "按厂家说明，三轴反馈在范围内时 0x0002 视为警告（打印一次）；"
           "角度真的越界、其他故障码、指令范围与运行期保护不变。");
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j)
        if (g_tihu_pid_override_axis[j])
            printf("TiHu CSP PID OVERRIDE %s: PRE-OP write 0x60FB:01/02 0x60F9:01/02 = %d/%d/%d/%d; "
                   "startup values restored in exit PRE-OP cleanup.\n", TIHU_LABELS[j],
                   g_tihu_pid_override_value[j][0], g_tihu_pid_override_value[j][1],
                   g_tihu_pid_override_value[j][2], g_tihu_pid_override_value[j][3]);
#endif
    if (g_dexhand_zero_frame_tolerant && ipc_hand_guard.arm_debug_tolerance())
        printf("DexHand zero-frame tolerance ARM-DEBUG: freeze one affected finger for <=%u frames/%.0fms, no rearm/rate limit/frame-gap stop; "
               "real faults, several zero fingers, mode loss and holds over budget still stop.\n",
               robot_ipc::HandFeedbackGuard::ARM_DEBUG_ZERO_FRAMES,
               robot_ipc::HandFeedbackGuard::ARM_DEBUG_HOLD_NS / 1e6);
    else if (g_dexhand_zero_frame_tolerant)
        printf("DexHand zero-frame tolerance TEST: freeze one affected finger for <=3 frames/20ms; never publish zero as measured pose.\n");
    try {
        ipc_mapping.open(shm_name, true);
        if (right_arm_pdo)
            ipc_right_arm_pdo.open(shm_name + robot_ipc::RIGHT_ARM_PDO_SUFFIX, true);
#ifdef ARM_CSP_ALL_SWITCH_PROBE
        __atomic_store_n(&ipc_mapping.get()->reserved[2], g_arm_csp_profile.load(), __ATOMIC_RELEASE);
#endif
        if (g_dexhand_position_poses) ipc_mapping.get()->reserved[1] = hand_profiles.mask ? (robot_ipc::STREAM_TAG | hand_profiles.mask) : robot_ipc::HAND_POSE_TAG;
        if (ipc_allow_release) {
            // Tells the bridge/GUI that this receiver honours an explicit release.
            robot_ipc::advertise_simulation_restart(*ipc_mapping.get());
            printf("SHM RELEASE: 支持发布端正常释放（停止发布时交还控制权、RT不退出）；"
                   "--no-shm-release 可关闭并恢复原有停机行为。\n");
        }
        if (ipc_keep_alive_on_command_loss) {
            printf("COMMAND LOSS KEEP-ALIVE: 发布端关闭/超时只结束会话并冻结各轴，RT 不退出，"
                   "可再次接管；硬件故障、反馈异常、手部故障仍按原有停机处理。"
                   "--stop-on-command-loss 恢复原有协调停机。\n");
        }
        const int result = dual_arm_enddrag_test(argv[2], urdf_path);
        ipc_right_arm_pdo.close();
        ipc_mapping.close();
        ipc_first_stop.finish(g_dexhand_stop_cause);
        return result;
    } catch (const std::exception& e) {
        fprintf(stderr, "RT SHM startup failed: %s\n", e.what()); return 1;
    }
}

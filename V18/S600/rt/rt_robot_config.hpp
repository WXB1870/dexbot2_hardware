#pragma once
// Fixed robot profile: PDO layouts, topology, calibration and control parameters.
// Included once by robot_rt_shm.cpp after its system/SOEM headers.
#pragma pack(push, 1)
typedef struct
{
    uint16_t statusword;     /* 0x6041 */
    int32_t  position;       /* 0x6064: actual position = Deg * 65536 */
    int32_t  velocity;       /* 0x606C */
    int16_t  torque;         /* 0x6077 */
    int8_t   mode_display;   /* 0x6061 */
    uint8_t  reserved[5];    /* CU1128/PIC32 default PDO: 144 input bits */
} inputs_t;

typedef struct
{
    uint16_t controlword;    /* 0x6040 */
    int32_t  position;       /* 0x607A: target position = Deg * 65536 */
    int32_t  velocity;       /* 0x60FF */
    int16_t  torque;         /* 0x6071 */
    int8_t   mode_op;        /* 0x6060 */
    uint8_t  reserved;       /* CU1128/PIC32 default PDO: 112 output bits */
} outputs_t;

/* TiHu PDO profile.  The dedicated X2/X3/X4 position-hold target uses the
 * standard CSP 14B/14B profile proven by csp_shareMm.c and csp_trajYaml.c.
 * The legacy whole-body target retains its 22B/14B floating-point PT mode. */
typedef struct
{
    uint16_t statusword;     /* 0x6041 */
    int32_t  position;       /* 0x6064, 262144 counts/rev */
    int32_t  velocity;       /* 0x606C, drive velocity unit; do not assume position counts/s */
    int16_t  torque;         /* 0x6077, current-like feedback */
    int8_t   mode_display;   /* 0x6061 */
    uint8_t  reserved;
} tihu_inputs_t;

typedef struct
{
    uint16_t controlword;    /* 0x6040 */
    int32_t  position;       /* 0x607A */
    int32_t  velocity;       /* 0x60FF */
    int16_t  torque;         /* 0x6071 */
    int8_t   mode_op;        /* 0x6060 */
    uint8_t  reserved;
} tihu_outputs_t;

/* DexHand Pro default PDO layout, taken from the supplied communication
 * definition and vendor IgH sample.  The vendor sample consumes 166 bytes of
 * its 176-byte TxPDO; keep the documented ten-byte tail in the SOEM image so
 * neighboring slaves can never be overrun. */
typedef struct
{
    uint16_t state;
    uint16_t run_mode;
    int16_t  tip_pitch;
    int16_t  joint_pitch;
    int16_t  joint_yaw;
    int16_t  tip_velocity;
    int16_t  joint_pitch_velocity;
    int16_t  joint_yaw_velocity;
    int16_t  tip_force_raw;
    int16_t  joint_pitch_force_raw;
    int16_t  joint_yaw_force_raw;
    int16_t  tip_pwm;
    int16_t  joint_pitch_pwm;
    int16_t  joint_yaw_pwm;
    uint16_t reserved[2];
} dexhand_finger_input_t;

typedef struct
{
    dexhand_finger_input_t finger[5];
    uint16_t side_feedback;
    uint16_t txpdo_frame_count;
    uint16_t reserve;
    uint8_t  vendor_tail[10];
} dexhand_inputs_t;

typedef struct
{
    uint16_t run_mode;
    int16_t  tip_pitch;
    int16_t  joint_pitch;
    int16_t  joint_yaw;
    uint16_t plan_time_ms;
    uint16_t tip_stiffness;
    uint16_t joint_pitch_stiffness;
    uint16_t joint_yaw_stiffness;
    uint16_t stop_force;
    uint16_t reserve;
} dexhand_finger_output_t;

typedef struct
{
    dexhand_finger_output_t finger[5];
    uint16_t side_command;
    uint16_t reserve;
} dexhand_outputs_t;
#pragma pack(pop)

static_assert(sizeof(tihu_outputs_t) == 14, "TiHu CSP RxPDO must be 14 bytes");
static_assert(sizeof(tihu_inputs_t) == 14, "TiHu CSP TxPDO must be 14 bytes");

static_assert(sizeof(dexhand_finger_input_t) == 32,
              "DexHand finger TxPDO slice must be 32 bytes");
static_assert(sizeof(dexhand_inputs_t) == 176,
              "DexHand TxPDO must be 176 bytes");
static_assert(sizeof(dexhand_finger_output_t) == 20,
              "DexHand finger RxPDO slice must be 20 bytes");
static_assert(sizeof(dexhand_outputs_t) == 104,
              "DexHand RxPDO must be 104 bytes");

/* ===================== 用户配置区 ===================== */
#define NUM_JOINTS              14
#define JOINTS_PER_ARM          7
/* The dedicated X2/X3/X4 variant discovers these indexes in PRE-OP.  The
 * legacy defaults are retained for the original whole-body target. */
static uint16_t JOINT_SLAVES[NUM_JOINTS] = {
    2, 3, 4, 5, 6, 7, 8,
    9, 10, 11, 12, 13, 14, 15
};
static const char *JOINT_LABELS[NUM_JOINTS] = {
    "L1", "L2", "L3", "L4", "L5", "L6", "L7",
    "R1", "R2", "R3", "R4", "R5", "R6", "R7"
};

/* Four TiHu modules are expected after the existing slave-17 CU1128.
 * Override without rebuilding with:
 *   --tihu-slaves 18,19,20,21
 * Physical order: two torso joints, neck yaw, neck pitch. */
#define NUM_TIHU_JOINTS         4
#define MODE_TIHU_PT            ((int8_t)-1)
#define MODE_TIHU_CSP           ((int8_t)0x08)
static uint16_t TIHU_SLAVES[NUM_TIHU_JOINTS] = {18, 19, 20, 21};
static const char *TIHU_LABELS[NUM_TIHU_JOINTS] = {
    "T1", "T2", "T3", "T4"
};

#define NUM_DEXHANDS                2
#define DEXHAND_FINGERS             5
#define DEXHAND_AXES_PER_FINGER     3
#define DEXHAND_MODE_DISABLE        0x0000U
#define DEXHAND_MODE_POSITION       0x0022U
#define DEXHAND_MODE_IMPEDANCE      0x0033U
#define DEXHAND_MODE_RESET          0x0055U
/* 厂家 2026-09-18 确认：清除错误为 0x0099（其上位机源码里的 0x88 不是现行值）。 */
#define DEXHAND_MODE_CLEAR_ERROR    0x0099U
#define DEXHAND_VENDOR_ID           0xE00004D8U
#define DEXHAND_PRODUCT_CODE        0x00009252U
#define DEXHAND_OUTPUT_BYTES        104
#define DEXHAND_INPUT_BYTES         176
#define DEXHAND_MAX_SPEED_DEG_S     5.0
#define DEXHAND_FAULT_CONFIRM_CYCLES 1
#define DEXHAND_CYCLE_TOTAL_RANGE_CDEG 1000
#define DEXHAND_CYCLE_HALF_RANGE_CDEG   500
#define DEXHAND_CYCLE_HALF_PERIOD_MS   2500U
#define DEXHAND_CYCLE_ARM_TIMEOUT_MS   1500U
#define DEXHAND_CYCLE_MODE_CONFIRM_CYCLES 20
#define DEXHAND_CYCLE_HALF_COUNT         4
#define DEXHAND_RESET_MIN_SEC            5.0
#define DEXHAND_RESET_TIMEOUT_SEC       60.0
#define DEXHAND_FEEDBACK_TIMEOUT_SEC     0.100
#define DEXHAND_OBSERVATION_MARGIN_CDEG  100
/* Vendor GUI manual, section 2.5: zero selects the system-default stiffness
 * in impedance mode. Keep the original zero for position commands as well;
 * there is no evidence that zero causes rejection of a position PDO. */
#define DEXHAND_POSITION_STIFFNESS_RAW    0U
/* A measured startup pose may lie slightly outside the documented command
 * range.  Accept it only when its +/-5 deg motion window still intersects the
 * legal range; every transmitted endpoint remains strictly legal. */
#define DEXHAND_FEEDBACK_RECOVERY_RANGE_CDEG \
    DEXHAND_CYCLE_HALF_RANGE_CDEG
/* The supplied documentation defines the range but not the safe meaning of
 * zero.  Keep the legacy value until stop-force calibration is available. */
#define DEXHAND_CYCLE_STOP_FORCE       0U
/* 接管期间下发角与实测角的最大超前量。
 * 厂家手指自身的位置环有约 1 度死区：实测命令 12 度时手指停在 1.17 度不再动，
 * 正是“超前量 1 度 == 死区”造成的死锁——指令永远只能停在实测角前 1 度，手指
 * 认为已到位，实测角不再增长，指令也就再不能前进。超前量必须明显大于该死区。
 * 速度另有独立限制（下发角本身按 5 度/秒爬升，并由 plan_time 规划），因此放宽
 * 超前量不会让手指变快。 */
#define DEXHAND_CMD_LEAD_DEG           3.0
/* 跟踪误差停机阈值：必须高于超前量，否则正常跟踪就会触发停机。 */
#define DEXHAND_CMD_ERROR_STOP_DEG     8.0
static double g_dexhand_cmd_lead_deg = DEXHAND_CMD_LEAD_DEG;
static uint16_t DEXHAND_SLAVES[NUM_DEXHANDS] = {9, 17};
static const char *DEXHAND_LABELS[NUM_DEXHANDS] = {"LeftHand", "RightHand"};
static const char *DEXHAND_FINGER_LABELS[DEXHAND_FINGERS] = {
    "Thumb", "Index", "Middle", "Ring", "Little"
};
/* Console argument spelling: parsing and the hints that tell the operator what
 * to type must use exactly the same words. */
static const char *DEXHAND_FINGER_ARGS[DEXHAND_FINGERS] = {
    "thumb", "index", "middle", "ring", "little"
};
static const char *DEXHAND_SIDE_ARGS[2] = {"left", "right"};
/* 厂家 TxPDO「手指状态」位定义（2026-09-18 收到的通信协议文档 1.1.1 节）。
 * 仅用于把状态字译成可读原因，不改变任何故障判定。 */
static const char *DEXHAND_STATE_BITS[13] = {
    "通信异常", "位置超限", "速度超限", "电流超限", "力矩超限", "温度超限",
    "三维霍尔异常", "指尖霍尔异常", "电机霍尔异常", "电机1堵转", "电机2堵转",
    "电机3堵转", "侧摆霍尔异常"
};

/* Writes "位置超限+力矩超限" into out; "正常" when the word is zero and
 * "未知位0x..." when the vendor's reserved bits 13..15 appear. A cause that no
 * longer fits is dropped whole and the text ends with "…": these names are
 * multi-byte, so a partial copy would print a broken character. */
static void dexhand_state_text(uint16_t state, char *out, size_t size)
{
    if (!size) return;
    out[0] = '\0';
    if (state == 0) { snprintf(out, size, "正常"); return; }
    size_t used = 0;
    bool dropped = false;
    auto append = [&](const char *text) {
        const size_t need = strlen(text) + (used ? 1 : 0);
        if (used + need + 1 > size) { dropped = true; return; }
        if (used) out[used++] = '+';
        memcpy(out + used, text, strlen(text));
        used += strlen(text);
        out[used] = '\0';
    };
    for (int bit = 0; bit < 13; ++bit)
        if (state & (1U << bit)) append(DEXHAND_STATE_BITS[bit]);
    const uint16_t reserved = state & 0xE000U;
    if (reserved) {
        char unknown[24];
        snprintf(unknown, sizeof(unknown), "未知位0x%04X", reserved);
        append(unknown);
    }
    if (dropped && used + 4 <= size) memcpy(out + used, "…", 4);
}

/* Parses "<left|right> <thumb|index|middle|ring|little>" for the console
 * recovery commands. Returns 1 and fills hand/finger, or 0 for anything else. */
static int dexhand_parse_target(const char *text, int *hand, int *finger)
{
    if (!text || !hand || !finger) return 0;
    char side[8] = {0}, name[10] = {0}, extra = 0;
    if (sscanf(text, " %7s %9s %c", side, name, &extra) != 2) return 0;
    if (strcmp(side, DEXHAND_SIDE_ARGS[0]) == 0) *hand = 0;
    else if (strcmp(side, DEXHAND_SIDE_ARGS[1]) == 0) *hand = 1;
    else return 0;
    for (int f = 0; f < DEXHAND_FINGERS; ++f)
        if (strcmp(name, DEXHAND_FINGER_ARGS[f]) == 0) { *finger = f; return 1; }
    return 0;
}

static const int DEXHAND_AXIS_MIN_CDEG[DEXHAND_AXES_PER_FINGER] = {
    0, 0, -1500
};
static const int DEXHAND_AXIS_MAX_CDEG[DEXHAND_AXES_PER_FINGER] = {
    6000, 7500, 1500
};

#define ARM_POSITION_HOLD_KP               300
#define ARM_POSITION_HOLD_KD                20
#define ARM_POSITION_TARGET_MIN_DEG       (-120.0)
#define ARM_POSITION_TARGET_MAX_DEG       (+120.0)
#define ARM_POSITION_TARGET_SPEED_DEG_S      0.5
#define ARM_POSITION_MAX_CMD_LEAD_DEG         0.5
#define ARM_POSITION_MAX_FEEDBACK_VEL_DEG_S  10.0
#define ARM_POSITION_VEL_CONFIRM_CYCLES        5

#define DEDICATED_TOTAL_SLAVES 23
#define DEDICATED_MAPPED_BYTES 1120
#define DEDICATED_EXPECTED_WKC 60

/* Initial values copied from the repository's no-load TiHu PT example.  They
 * are NOT certified for a loaded torso/neck; tune with mechanical support
 * after checking direction, hard stops, brake behavior and rated current. */
static const float TIHU_KP[NUM_TIHU_JOINTS] = {15.0f, 15.0f, 15.0f, 15.0f};
static const float TIHU_KD[NUM_TIHU_JOINTS] = {0.5f, 0.5f, 0.5f, 0.5f};
#define TIHU_CSP_POSITION_KP 3000
#define TIHU_CSP_POSITION_KD 800
#define TIHU_CSP_VELOCITY_KP 300
#define TIHU_CSP_VELOCITY_KI 200
/* Mechanical commands are absolute in the calibrated frame.  A move from
 * -30 deg to +30 deg can be 60 deg away from the immutable startup hold, so
 * keep the internal startup-relative envelope wide enough while the stricter
 * mechanical-coordinate check remains authoritative. */
static const float TIHU_MAX_OFFSET_DEG[NUM_TIHU_JOINTS] = {61.0f, 61.0f, 61.0f, 61.0f};
static const float TIHU_MAX_SPEED_DEG_S[NUM_TIHU_JOINTS] = {2.0f, 2.0f, 2.0f, 2.0f};
static const float TIHU_MAX_CMD_LEAD_DEG[NUM_TIHU_JOINTS] = {0.5f, 0.5f, 0.5f, 0.5f};
/* 必须与 ipc_protocol.hpp 里 Limits 的躯干/颈部包络一致。两者都是 ±30 时，停在
 * -33 度的 T2 会在接管的第一个周期直接触发下面那条 safety stop。放宽到 ±40 后，
 * 真正的保护仍由驱动软限位 0x607D（带余量、夹住时打印且不停机）和上面的
 * TIHU_MAX_OFFSET_DEG 承担，这两层都没有改动。 */
static const float TIHU_MANUAL_MIN_MECH_DEG[NUM_TIHU_JOINTS] = {-70.0f, -60.0f, -30.0f, -30.0f};
static const float TIHU_MANUAL_MAX_MECH_DEG[NUM_TIHU_JOINTS] = {+1.0f, +60.0f, +30.0f, +30.0f};
/* Typed tj targets remain strictly inside the envelope above.  An axis that was
 * already acquired just outside that commissioning envelope (encoder noise,
 * following error or startup-coordinate rebase) may keep its existing target
 * by at most one command-lead window.  This prevents an unrelated single-axis
 * command from being rejected without allowing the operator to request an
 * out-of-range target. */
#define TIHU_MANUAL_HOLD_MARGIN_DEG 0.5
#define TIHU_INTERNAL_LIMIT_CONFIRM_CYCLES 500
#define TIHU_INTERNAL_LIMIT_TARGET_ERR_DEG 0.25f

#define TIHU_ENCODER_COUNTS_PER_REV 262144.0
#define TIHU_ENCODER_COUNTS_PER_RAD (TIHU_ENCODER_COUNTS_PER_REV / (2.0 * M_PI))

static inline float tihu_actual_pos_rad(const tihu_inputs_t *in)
{
    return in ? (float)((double)in->position / TIHU_ENCODER_COUNTS_PER_RAD) : NAN;
}

static inline float tihu_actual_vel_rad_s(const tihu_inputs_t *in)
{
    return in ? (float)((double)in->velocity / TIHU_ENCODER_COUNTS_PER_RAD) : NAN;
}

static inline float tihu_actual_current_a(const tihu_inputs_t *in)
{
    return in ? (float)in->torque * 0.001f : NAN;
}

static inline void tihu_set_kp(tihu_outputs_t *out, float value)
{
    (void)out;
    (void)value; /* CSP gains are configured once through 0x60FB. */
}

static inline void tihu_set_kd(tihu_outputs_t *out, float value)
{
    (void)out;
    (void)value;
}

static inline void tihu_set_target_pos_rad(tihu_outputs_t *out, float value)
{
    out->position = (int32_t)llround((double)value * TIHU_ENCODER_COUNTS_PER_RAD);
    out->mode_op = MODE_TIHU_CSP;
}

static inline void tihu_set_target_vel_rad_s(tihu_outputs_t *out, float value)
{
    out->velocity = (int32_t)llround((double)value * TIHU_ENCODER_COUNTS_PER_RAD);
}

static inline void tihu_set_target_torque(tihu_outputs_t *out, float value)
{
    /* Position-hold build never commands feed-forward torque. */
    out->torque = (int16_t)llround((double)value);
}

/* MUST be filled from the mechanism drawing and motor rating before `tj`
 * motion is accepted.  Limits are in the drive's absolute actual_pos frame;
 * current limits are absolute phase/current feedback thresholds in ampere. */
static const float TIHU_ABS_MIN_RAD[NUM_TIHU_JOINTS] = {NAN, NAN, NAN, NAN};
static const float TIHU_ABS_MAX_RAD[NUM_TIHU_JOINTS] = {NAN, NAN, NAN, NAN};
static const float TIHU_MAX_CURRENT_A[NUM_TIHU_JOINTS] = {NAN, NAN, NAN, NAN};
static const float TIHU_MAX_FOLLOW_ERR_DEG[NUM_TIHU_JOINTS] = {5.f, 5.f, 5.f, 5.f};

/* Optional Pinocchio mapping.  Fill these only after the complete torso/neck
 * URDF is available.  drive_zero_rad is the actual_pos reading at URDF q=0. */
/* T1/T2 是两级串联的躯干俯仰（实机约定：负角向前、正角向后），它们决定手臂基座
 * 相对重力的姿态，必须送进模型，否则弯腰时重力补偿一直按直立计算。
 * T3/T4 是颈部，不在手臂的运动链上，对手臂重力补偿没有影响，保持不映射。
 * 两个俯仰轴平行 => 手臂重力只取决于 T1+T2，与两轴在脊柱上的间距无关。 */
static const char *TIHU_PIN_JOINT_NAMES[NUM_TIHU_JOINTS] =
    {"torso_joint", "torso_joint_2", "", ""};
/* URDF 零位相对已标定机械零位的偏置。机械零位即直立姿态，两者重合，故为 0。
 * 关节角取自 tihu_raw_to_mech_deg()（YAML 标定），不再单独配置驱动零位，
 * 避免同一个零位出现两个来源。 */
static const float TIHU_PIN_URDF_ZERO_DEG[NUM_TIHU_JOINTS] = {0.0f, 0.0f, 0.0f, 0.0f};
/* URDF 两个俯仰关节的轴取 +Y，绕 +Y 的正向转动是前倾；实机前倾为负角，故 q = -mech。 */
static const float TIHU_PIN_Q_SIGN[NUM_TIHU_JOINTS] = {-1.0f, -1.0f, 1.0f, 1.0f};
#define TIHU_SAFETY_CONFIRM_CYCLES 20
#define TIHU_MAX_VEL_RAD_S 3.0f
#define TIHU_EMERGENCY_MAX_VEL_RAD_S 6.0f
#define TIHU_VEL_CONFIRM_CYCLES 5
#define TIHU_POSITION_JUMP_CONFIRM_CYCLES 3
#define TIHU_POSITION_JUMP_MARGIN_COUNTS 8
#define WKC_BAD_LIMIT           5  /* consecutive RT process-data exchanges */

static int tihu_joint_motion_safety_configured(int j)
{
    return j >= 0 && j < NUM_TIHU_JOINTS &&
           std::isfinite(TIHU_ABS_MIN_RAD[j]) &&
           std::isfinite(TIHU_ABS_MAX_RAD[j]) &&
           TIHU_ABS_MIN_RAD[j] < TIHU_ABS_MAX_RAD[j] &&
           std::isfinite(TIHU_MAX_CURRENT_A[j]) &&
           TIHU_MAX_CURRENT_A[j] > 0.0f;
}

static int tihu_all_motion_safety_configured(void)
{
    for (int j = 0; j < NUM_TIHU_JOINTS; ++j) {
        if (!tihu_joint_motion_safety_configured(j)) return 0;
    }
    return 1;
}

static inline int local_joint_index(int j)
{
    return j % JOINTS_PER_ARM;
}

static inline const char *joint_label_from_1based(int joint_1based)
{
    int j = joint_1based - 1;
    if (j < 0 || j >= NUM_JOINTS) return "?";
    return JOINT_LABELS[j];
}

#define MODE_CSP                0x08
#define EC_CYCLETIME_NS         1000000LL
#define EC_CYCLETIME_US         1000
#define EC_DT_SEC               (1.0e-3)
#define DEG_SCALE               65536.0
#define USE_CU1128_DEFAULT_PDO  1
#define DC_STABILIZE_CYCLES     1000

/* Follow the current TiHu C1 communication manual's CSP transition table.
 * The older csp_test.c sample sends mode=8 from its first phase and omits the
 * second 0x0086/0x0006 pair after the mode switch.  The manual explicitly
 * requires 0x06/0x86 in mode 0, then 0x86/0x06/0x07/0x0F/0x1F in mode 8.
 * Retain the proven 4 s wall-clock duration per phase while running at the
 * 1 ms Sync0/PDO period validated on the complete X2/X3/X4 topology. */
#define TIHU_OFFICIAL_DC_CYCLETIME_NS       EC_CYCLETIME_NS
#define TIHU_OFFICIAL_MASTER_CYCLES_PER_DC  1
#define TIHU_OFFICIAL_PHASE_DC_CYCLES       4000
#define TIHU_OFFICIAL_PHASE_MASTER_CYCLES   \
    (TIHU_OFFICIAL_MASTER_CYCLES_PER_DC * TIHU_OFFICIAL_PHASE_DC_CYCLES)
#define TIHU_OFFICIAL_ENABLE_PHASES          7
#define TIHU_OFFICIAL_ENABLE_MASTER_CYCLES  \
    (TIHU_OFFICIAL_PHASE_MASTER_CYCLES * TIHU_OFFICIAL_ENABLE_PHASES)
static constexpr uint16_t TIHU_OFFICIAL_CONTROLWORDS
    [TIHU_OFFICIAL_ENABLE_PHASES] = {
        0x0006, 0x0086, 0x0086, 0x0006, 0x0007, 0x000F, 0x001F
    };
static constexpr int8_t TIHU_OFFICIAL_MODES
    [TIHU_OFFICIAL_ENABLE_PHASES] = {
        0, 0, MODE_TIHU_CSP, MODE_TIHU_CSP, MODE_TIHU_CSP,
        MODE_TIHU_CSP, MODE_TIHU_CSP
    };
#define TIHU_DC_CYCLETIME_NS                TIHU_OFFICIAL_DC_CYCLETIME_NS
#define ETHERCAT_OP_WAIT_CYCLES             10000
/* Nominal commissioning is 28 s.  Keep enough diagnostic margin for a busy
 * debug build, while phase timing/rebase counters still expose any failure
 * to sustain the requested 1 ms cadence. */
#define CIA402_ENABLE_WAIT_SEC               60.0

/* A previous clean EtherCAT shutdown can still leave the servo firmware's
 * process-data watchdog fault latched.  Recover only before commissioning:
 * pulse/hold the CiA402 fault-reset bit while every axis remains disabled and
 * its target follows feedback.  Require a short fault-free confirmation
 * window, and refuse to continue if recovery does not converge. */
#define STARTUP_FAULT_FREE_CONFIRM_CYCLES    100
#define STARTUP_FAULT_RECOVERY_TIMEOUT_CYCLES 8000

/* 0x60FB 与你给的参考代码保持一致：int16 KP/KD */
#define KP_INDEX                0x60FB
#define KP_SUBINDEX             0x01
#define KD_INDEX                0x60FB
#define KD_SUBINDEX             0x02
typedef int16_t kp_kd_type_t;

/*
 * RViz/URDF 对齐零位：
 * q_rviz_deg[j] = sign[j] * (raw - zero_raw[j]) / 65536
 */
#define L1_ZERO_RAW_INIT        (-2950474)
#define L2_ZERO_RAW_INIT        (-5764986)
#define L3_ZERO_RAW_INIT        (-338401)
#define L4_ZERO_RAW_INIT        (-2761314)
#define L5_ZERO_RAW_INIT        (+153672)
#define L6_ZERO_RAW_INIT        (+109392)
#define L7_ZERO_RAW_INIT        (-7442)

/* Right arm defaults below are copied from src/rightArm_enddrag.cpp. */
#define R1_ZERO_RAW_INIT        (+2818929)
#define R2_ZERO_RAW_INIT        (+5601379)
#define R3_ZERO_RAW_INIT        (+10414)
#define R4_ZERO_RAW_INIT        (+2752894)
#define R5_ZERO_RAW_INIT        (-44828)
#define R6_ZERO_RAW_INIT        (+112834)
#define R7_ZERO_RAW_INIT        (-262303)

static volatile int32_t g_rviz_zero_raw[NUM_JOINTS] = {
    L1_ZERO_RAW_INIT, L2_ZERO_RAW_INIT, L3_ZERO_RAW_INIT, L4_ZERO_RAW_INIT,
    L5_ZERO_RAW_INIT, L6_ZERO_RAW_INIT, L7_ZERO_RAW_INIT,
    R1_ZERO_RAW_INIT, R2_ZERO_RAW_INIT, R3_ZERO_RAW_INIT, R4_ZERO_RAW_INIT,
    R5_ZERO_RAW_INIT, R6_ZERO_RAW_INIT, R7_ZERO_RAW_INIT
};

static volatile int g_rviz_zero_valid[NUM_JOINTS] = {
    1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1
};

static const double RVIZ_SIGN[NUM_JOINTS] = {
    +1.0, +1.0, +1.0, +1.0, -1.0, +1.0, -1.0,
    +1.0, +1.0, +1.0, +1.0, +1.0, +1.0, +1.0
};

static inline double raw_to_rviz_deg(int j, int32_t raw)
{
    return RVIZ_SIGN[j] * ((double)raw - (double)g_rviz_zero_raw[j]) / DEG_SCALE;
}

static inline int32_t rviz_deg_to_raw(int j, double q_rviz_deg)
{
    return g_rviz_zero_raw[j] + (int32_t)llround((q_rviz_deg / RVIZ_SIGN[j]) * DEG_SCALE);
}

/* ===================== Pinocchio 重力补偿配置 ===================== */
#define USE_PINOCCHIO_GRAVITY_FF        1
#define GRAVITY_FF_ENABLE_DEFAULT       1
#define GRAVITY_FF_SCALE_DEFAULT        0.30
#define GRAVITY_FF_RAMP_SEC             5.0
#define GRAVITY_FF_MAX_RAW_ABS          2000
#define GRAVITY_LINEAR_Z                (-9.81)

#define GRAVITY_APPLY_MASK              0x3FFF


static const char *PIN_JOINT_NAMES[NUM_JOINTS] = {
    "arm_l_joint_1", "arm_l_joint_2", "arm_l_joint_3", "arm_l_joint_4",
    "arm_l_joint_5", "arm_l_joint_6", "arm_l_joint_7",
    "arm_r_joint_1", "arm_r_joint_2", "arm_r_joint_3", "arm_r_joint_4",
    "arm_r_joint_5", "arm_r_joint_6", "arm_r_joint_7"
};

static const double PIN_Q_SIGN[NUM_JOINTS] = {
    +1.0, +1.0, +1.0, +1.0, +1.0, +1.0, +1.0,
    +1.0, +1.0, +1.0, +1.0, +1.0, +1.0, +1.0
};

static const double DRIVE_TORQUE_SIGN[NUM_JOINTS] = {
    -1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0,
    -1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0
};

/* 死区补偿方向单独配置。
 * sgn 在 deadzone_direction_sign_for_joint() 中按 RViz/模型关节方向生成；
 * J5/J7 的编码器方向与 RViz 方向相反，死区电流需要再翻回驱动电流方向。
 */
static const double DEADZONE_TORQUE_SIGN[NUM_JOINTS] = {
    +1.0, +1.0, +1.0, +1.0, -1.0, +1.0, -1.0,
    +1.0, +1.0, +1.0, +1.0, +1.0, +1.0, RVIZ_SIGN[13]
};

static const double MOTOR_KT_NM_PER_A[NUM_JOINTS] = {
    0.175, 0.175, 0.175, 0.175, 0.175, 0.175, 0.175,
    0.175, 0.175, 0.175, 0.175, 0.175, 0.175, 0.175
};
static const double GEAR_RATIO[NUM_JOINTS] = {
    120.0, 120.0, 120.0, 120.0, 120.0, 120.0, 120.0,
    120.0, 120.0, 120.0, 120.0, 120.0, 120.0, 120.0
};
static const double GEAR_EFFICIENCY[NUM_JOINTS] = {
    0.70, 0.70, 0.70, 0.70, 0.70, 0.70, 0.70,
    0.70, 0.70, 0.70, 0.70, 0.70, 0.70, 0.70
};


/* ===================== J1/J2 Kt 与位置相关死区 Iq 修正 ===================== */
#define J12_USE_CALIBRATED_KT             1
#define J12_KT_SLOPE_NM_PER_MA            (-0.0063185)
#define J12_KT_POS_IQ_SLOPE_NM_PER_MA     (-0.0063760)
#define J12_KT_NEG_IQ_SLOPE_NM_PER_MA     (-0.0062610)
#define J12_KT_INTERCEPT_FROM_FIT_NM      (0.0)
#define J12_KT_USE_INTERCEPT              0

#define J12_DEADZONE_COMP_ENABLE_DEFAULT  1
#define J12_DEADZONE_COMP_SCALE_DEFAULT   0.20
#define J12_DEADZONE_MIN_ABS_IQ_MA        5.0
/* 每个关节都采用“独立 bc 半宽 + 独立最大限幅”的死区前馈。
 * bc_override 是该关节实测死区半宽；纯零力模式下后面继续乘 z、速度/外力门控、ramp 和方向符号。
 * 调参规则：在纯零力拖动模式下，死区方向由速度方向/外力残差方向决定；
 *   z j 1.0 -> 低速启动约 0.55 * bc_override，运动中随速度软启动到 1.0 * bc_override
 *   z j 2.0 -> 低速启动约 1.10 * bc_override，运动中随速度软启动到 2.0 * bc_override，之后受 max 限幅
 */
#define J1_DEADZONE_MAX_COMP_MA           350.0
#define J2_DEADZONE_MAX_COMP_MA           800.0
#define J1_DEADZONE_BC_OVERRIDE_MA        220.0
#define J2_DEADZONE_BC_OVERRIDE_MA        600.0

#define J12_DEADZONE_MAX_COMP_MA          J1_DEADZONE_MAX_COMP_MA

#define J12_DEADZONE_TABLE_N              72
static const double J12_DZ_Q_DEG[J12_DEADZONE_TABLE_N] = {
    -180.0, -175.0, -170.0, -165.0, -160.0, -155.0, -150.0, -145.0,
    -140.0, -135.0, -130.0, -125.0, -120.0, -115.0, -110.0, -105.0,
    -100.0, -95.0, -90.0, -85.0, -80.0, -75.0, -70.0, -65.0,
    -60.0, -55.0, -50.0, -45.0, -40.0, -35.0, -30.0, -25.0,
    -20.0, -15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0,
    20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0,
    60.0, 65.0, 70.0, 75.0, 80.0, 85.0, 90.0, 95.0,
    100.0, 105.0, 110.0, 115.0, 120.0, 125.0, 130.0, 135.0,
    140.0, 145.0, 150.0, 155.0, 160.0, 165.0, 170.0, 175.0
};
static const double J12_DZ_B0_IQ_MA[J12_DEADZONE_TABLE_N] = {
    -52.5, -33.5, -27.5, 8.0, -28.5, -34.5, 9.0, -13.5,
    55.5, 44.5, -6.5, 35.5, 28.0, -12.5, 4.5, -14.5,
    12.5, 46.0, -18.5, -47.0, 13.0, 10.0, -6.0, 39.5,
    0.0, -35.0, 39.5, -42.5, -9.0, 35.0, 15.0, -4.0,
    32.5, 0.5, -1.5, 37.0, 14.5, -48.5, 9.5, 45.5,
    -9.5, 29.5, 40.0, -6.0, 7.5, 21.0, -6.5, -7.5,
    6.0, -20.0, 5.0, -4.0, -4.0, -11.5, -35.5, -35.0,
    65.5, 12.0, -42.0, 41.5, 56.0, 45.5, 26.5, -13.5,
    1.0, 18.0, -18.0, 24.0, 0.5, 26.5, -21.0, 48.5
};
static const double J12_DZ_BC_IQ_MA[J12_DEADZONE_TABLE_N] = {
    192.5, 249.5, 161.5, 174.0, 217.5, 181.5, 248.0, 208.5,
    193.5, 241.5, 202.5, 215.5, 277.0, 208.5, 232.5, 226.5,
    197.5, 232.0, 221.5, 215.0, 168.0, 163.0, 200.0, 208.5,
    192.0, 215.0, 205.5, 146.5, 209.0, 216.0, 194.0, 203.0,
    185.5, 211.5, 200.5, 198.0, 205.5, 188.5, 218.5, 148.5,
    199.5, 212.5, 172.0, 214.0, 225.5, 191.0, 204.5, 230.5,
    195.0, 216.0, 226.0, 194.0, 197.0, 224.5, 183.5, 222.0,
    206.5, 158.0, 193.0, 227.5, 173.0, 328.5, 227.5, 185.5,
    267.0, 209.0, 201.0, 264.0, 231.5, 181.5, 274.0, 205.5
};


/* ===================== J3/J4/J5 Kt 与位置相关死区 Iq 修正 ===================== */
#define J345_USE_CALIBRATED_KT            1
#define J345_KT_SLOPE_NM_PER_MA           (-0.003843536446)
#define J345_KT_POS_IQ_SLOPE_NM_PER_MA    (-0.003823169199)
#define J345_KT_NEG_IQ_SLOPE_NM_PER_MA    (-0.003863903694)
#define J345_KT_INTERCEPT_FROM_FIT_NM     (0.0)
#define J345_KT_USE_INTERCEPT             0

#define J345_DEADZONE_COMP_ENABLE_DEFAULT 1
#define J345_DEADZONE_COMP_SCALE_DEFAULT  0.10
#define J345_DEADZONE_MIN_ABS_IQ_MA       5.0
#define J345_DEADZONE_MAX_COMP_MA         300.0
#define J3_DEADZONE_MAX_COMP_MA           450.0
#define J4_DEADZONE_MAX_COMP_MA           450.0
#define J5_DEADZONE_MAX_COMP_MA           450.0
#define J3_DEADZONE_BC_OVERRIDE_MA        280.0
#define J4_DEADZONE_BC_OVERRIDE_MA        260.0
#define J5_DEADZONE_BC_OVERRIDE_MA        280.0

/* ===================== J1~J7 独立 tanh 方向平滑参数 =====================
 * 所有关节的死区方向项统一改成 dir = tanh(v / V_SMOOTH)。
 * 现在每个关节都可以独立调：
 *   1) 是否启用 tanh 方向项      Jx_DZ_TANH_DIRECTION_ENABLE
 *   2) 方向平滑尺度 V_SMOOTH    Jx_DZ_VEL_SMOOTH_RAW
 *   3) 速度门控下阈值          Jx_DZ_VEL_DEADBAND_RAW
 *   4) 速度门控满补偿阈值      Jx_DZ_VEL_FULL_RAW
 *
 * 调参规律：
 *   - V_SMOOTH 越大：过零更柔和、更稳，但低速补偿更弱、更黏。
 *   - V_SMOOTH 越小：更接近 sign(v)，更灵敏，但更容易恢复低速抖动。
 *   - VEL_DEADBAND 越大：更不易停下后抖动，但起步更涩。
 *   - VEL_FULL 越小：更快进入完整补偿，起步更轻；过小则更激进。
 */
#define J1_DZ_TANH_DIRECTION_ENABLE       1
#define J2_DZ_TANH_DIRECTION_ENABLE       1
#define J3_DZ_TANH_DIRECTION_ENABLE       1
#define J4_DZ_TANH_DIRECTION_ENABLE       1
#define J5_DZ_TANH_DIRECTION_ENABLE       1
#define J6_DZ_TANH_DIRECTION_ENABLE       1
#define J7_DZ_TANH_DIRECTION_ENABLE       1

#define J1_DZ_VEL_SMOOTH_RAW              220.0
#define J2_DZ_VEL_SMOOTH_RAW              250.0
#define J3_DZ_VEL_SMOOTH_RAW              200.0
#define J4_DZ_VEL_SMOOTH_RAW              200.0
#define J5_DZ_VEL_SMOOTH_RAW              220.0
#define J6_DZ_VEL_SMOOTH_RAW              250.0
#define J7_DZ_VEL_SMOOTH_RAW              80.0

#define J1_DZ_VEL_DEADBAND_RAW            20.0
#define J2_DZ_VEL_DEADBAND_RAW            20.0
#define J3_DZ_VEL_DEADBAND_RAW            20.0
#define J4_DZ_VEL_DEADBAND_RAW            20.0
#define J5_DZ_VEL_DEADBAND_RAW            25.0
#define J6_DZ_VEL_DEADBAND_RAW            20.0
#define J7_DZ_VEL_DEADBAND_RAW            8.0

#define J1_DZ_VEL_FULL_RAW                220.0
#define J2_DZ_VEL_FULL_RAW                220.0
#define J3_DZ_VEL_FULL_RAW                220.0
#define J4_DZ_VEL_FULL_RAW                220.0
#define J5_DZ_VEL_FULL_RAW                240.0
#define J6_DZ_VEL_FULL_RAW                100.0
#define J7_DZ_VEL_FULL_RAW                100.0

#define J345_DEADZONE_TABLE_N             72
static const double J345_DZ_Q_DEG[J345_DEADZONE_TABLE_N] = {
    -180.0, -175.0, -170.0, -165.0, -160.0, -155.0, -150.0, -145.0,
    -140.0, -135.0, -130.0, -125.0, -120.0, -115.0, -110.0, -105.0,
    -100.0, -95.0, -90.0, -85.0, -80.0, -75.0, -70.0, -65.0,
    -60.0, -55.0, -50.0, -45.0, -40.0, -35.0, -30.0, -25.0,
    -20.0, -15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0,
    20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0,
    60.0, 65.0, 70.0, 75.0, 80.0, 85.0, 90.0, 95.0,
    100.0, 105.0, 110.0, 115.0, 120.0, 125.0, 130.0, 135.0,
    140.0, 145.0, 150.0, 155.0, 160.0, 165.0, 170.0, 175.0
};
static const double J345_DZ_B0_IQ_MA[J345_DEADZONE_TABLE_N] = {
    23.0, 21.5, 39.5, 29.5, -36.0, 41.5, 26.0, 24.5,
    76.5, 24.5, -41.5, 56.0, 29.0, -11.5, 49.5, 13.5,
    -1.5, 41.0, 21.5, 14.5, 68.0, 25.0, -39.5, 44.5,
    21.0, 39.5, -10.0, 33.0, -31.0, 54.5, 28.5, 73.5,
    35.5, 27.5, 30.0, 44.5, 19.0, -12.5, 36.5, 22.5,
    -36.5, 42.0, 13.5, 12.5, 63.0, 25.5, -37.0, 46.5,
    24.0, -3.0, 74.5, 18.5, -40.0, 51.0, 27.0, -1.5,
    47.5, 31.0, -41.0, 45.0, 11.5, 27.5, 129.0, 29.0,
    -41.5, 44.5, 24.5, 27.5, 82.0, 23.0, -36.5, 34.5
};
static const double J345_DZ_BC_IQ_MA[J345_DEADZONE_TABLE_N] = {
    260.0, 325.5, 387.5, 256.5, 161.0, 208.5, 255.0, 240.5,
    396.5, 274.5, 162.5, 207.0, 263.0, 286.5, 408.5, 264.5,
    241.5, 205.0, 261.5, 249.5, 479.0, 271.0, 166.5, 205.5,
    266.0, 245.5, 388.0, 256.0, 161.0, 209.5, 248.5, 298.5,
    292.5, 261.5, 230.0, 203.5, 259.0, 270.5, 269.5, 246.5,
    167.5, 200.0, 265.5, 270.5, 259.0, 256.5, 167.0, 203.5,
    253.0, 269.0, 272.5, 272.5, 160.0, 202.0, 257.0, 273.5,
    352.5, 273.0, 166.0, 207.0, 244.5, 236.5, 373.0, 249.0,
    146.5, 201.5, 259.5, 238.5, 401.0, 240.0, 164.5, 193.5
};


/* ===================== J6/J7 Kt 与位置相关死区 Iq 修正 ===================== */
#define J67_USE_CALIBRATED_KT            1
#define J67_KT_SLOPE_NM_PER_MA           (-0.004150787677)
#define J67_KT_POS_IQ_SLOPE_NM_PER_MA    (-0.004199377223)
#define J67_KT_NEG_IQ_SLOPE_NM_PER_MA    (-0.004102198130)
#define J67_KT_INTERCEPT_FROM_FIT_NM     (0.0)
#define J67_KT_USE_INTERCEPT             0

#define J67_DEADZONE_COMP_ENABLE_DEFAULT 1
#define J67_DEADZONE_COMP_SCALE_DEFAULT  0.30
#define J67_DEADZONE_MIN_ABS_IQ_MA       5.0
#define J67_DEADZONE_MAX_COMP_MA         300.0   /* legacy/default: do not use for J6/J7 directly */
#define J6_DEADZONE_MAX_COMP_MA          800.0   /* J6 实测/手感偏大：允许更高低速启动死区补偿 */
#define J7_DEADZONE_MAX_COMP_MA          300.0   /* J7 轻拖优化：略放大限幅，避免补偿被过早截断 */
#define J6_DEADZONE_BC_OVERRIDE_MA       600.0   /* J6 单独覆盖 bc，避免仅提高 max 但基础补偿仍偏小 */
#define J7_DEADZONE_BC_OVERRIDE_MA       180.0   /* J7 轻拖优化：原 120mA 偏保守，低速实际补偿太小 */

/* Right arm deadzone bc/max defaults copied from src/rightArm_enddrag.cpp.
 * Keep these separate so left-arm tuning cannot silently change right-arm behavior.
 */
#define R_J1_DEADZONE_MAX_COMP_MA        350.0
#define R_J2_DEADZONE_MAX_COMP_MA        800.0
#define R_J3_DEADZONE_MAX_COMP_MA        450.0
#define R_J4_DEADZONE_MAX_COMP_MA        450.0
#define R_J5_DEADZONE_MAX_COMP_MA        450.0
#define R_J6_DEADZONE_MAX_COMP_MA        800.0
#define R_J7_DEADZONE_MAX_COMP_MA        300.0
#define R_J1_DEADZONE_BC_OVERRIDE_MA     220.0
#define R_J2_DEADZONE_BC_OVERRIDE_MA     600.0
#define R_J3_DEADZONE_BC_OVERRIDE_MA     280.0
#define R_J4_DEADZONE_BC_OVERRIDE_MA     260.0
#define R_J5_DEADZONE_BC_OVERRIDE_MA     280.0
#define R_J6_DEADZONE_BC_OVERRIDE_MA     600.0
#define R_J7_DEADZONE_BC_OVERRIDE_MA     180.0

#define J67_DEADZONE_HYBRID_ENABLE       1

/* J6/J7 仍保留下面的启动 boost + 稳态衰减方案；
 * 但死区方向的 tanh 平滑、V_SMOOTH 和速度门槛现在已经统一挪到上面的
 * “J1~J7 独立 tanh 方向平滑参数”区域中，所有关节可分别独立调节。
 */

/* ============================================================
 *  方案 B：J6/J7 启动 boost + 稳态衰减
 *
 *  解决"z 太小启动黏 / z 太大震荡"的两难。原因是 vel_gain 在
 *  低速段衰减 + tanh 在低速段衰减 = 双重压制，启动补偿出不来；
 *  一旦把 z 调大试图补偿启动黏，稳态值同步变大导致震荡。
 *
 *  策略：让"启动瞬间"和"稳态运动"用不同的有效幅值。
 *    - v 第一次穿过 OFF：boost_decay 立刻 = 1.0
 *    - 之后 boost_decay 以时间常数 BOOST_TAU 指数衰减到 0
 *    - 实际 vel_gain = 1 + boost_decay * (BOOST - 1)
 *    - v 跌回 OFF：boost_decay 立即归零，且 vel_gain 强制为 0
 *
 *  这样：
 *    z = 0.10（稳态值，防震基准）
 *    启动瞬间有效 z = 0.10 * BOOST（克服静摩擦）
 *    稳态有效 z = 0.10（不震）
 *    停止后 = 0（不震）
 *
 *  调参建议：
 *    - 启动仍黏：增大 J67_DZ_BOOST_DEFAULT 到 6~8
 *    - 启动有顿挫感（boost 太强）：减小到 2~3
 *    - 启动响应慢：减小 J67_DZ_BOOST_TAU_SEC 到 0.05
 *    - 启动后掉得太快：增大 J67_DZ_BOOST_TAU_SEC 到 0.2
 *  运行时可用 `b <joint> <boost>` 命令调。
 */
#define J67_DZ_BOOST_DEFAULT             4.0     /* 启动放大倍数；启动瞬间 vel_gain = BOOST，之后衰减到 1.0 */
#define J67_DZ_BOOST_TAU_SEC             0.10    /* boost 指数衰减时间常数（秒），约 3*tau 后衰减到 ~5% */
#define J67_DZ_STATIC_SCALE_DEFAULT      0.0     /* zs 默认为 0；保留命令但静止不推 */
#define J67_DZ_STATIC_USE_GRAVITY_DIR    0

/* J7 最简防自激死区策略：只在速度明显超过阈值时，按速度方向补 ±bc；
 * 低速/松手时 iq_dz=0；J7 不使用 b0、不使用静态死区、不使用 boost。
 */
#define J7_SIMPLE_DZ_ENABLE              1
#define J7_DZ_VEL_ON_RAW                 60.0
#define J7_DZ_MAX_COMP_MA                220.0

/* ===================== 全关节统一软死区补偿逻辑 =====================
 * 统一策略：
 *   |velocity| <= DEADZONE_SOFT_VEL_DEADBAND_RAW  -> iq_dz = 0
 *   |velocity| >= DEADZONE_SOFT_VEL_FULL_RAW      -> iq_dz = z * dir(v) * bc
 *   中间区间使用 smoothstep 平滑渐入。
 *
 * 关键：所有关节都不使用 b0，只使用方向相关半宽 bc，避免固定偏置导致松手自走。
 * J1~J7 的 dir(v)=tanh(v/V_SMOOTH)，并且所有关节的 V_SMOOTH / 速度门槛都可独立调节。
 */
#define DEADZONE_SOFT_VEL_DEADBAND_RAW   20.0
#define DEADZONE_SOFT_VEL_FULL_RAW       220.0
#define DEADZONE_SOFT_USE_B0             0

/* ===================== 零力拖动/导纳控制配置 =====================
 * 目标：
 *   1) 保留原有重力补偿 scale 和死区补偿 z 默认值不变。
 *   2) 在低阻抗 CSP 下，不再只做 0x607A=0x6064，而是根据外力/电流残差
 *      生成一个很小的“顺手超前目标”，帮助越过静摩擦，形成更接近零力拖动的手感。
 *
 * 外力残差近似：
 *   ext_raw = tq_fb - iq_gravity - iq_deadzone
 * 其中 tq_fb 为 0x6077，iq_gravity/iq_deadzone 为本程序写入 0x6071 的前馈分量。
 * 如果某个关节拖动方向反了，运行时用 x <joint> -1 翻转。
 */
#define ZERO_FORCE_ENABLE_DEFAULT          0   /* 安全版默认不自动开 m=1；OP 后先标定 tq_bias，确认静止后手动 m 1 */
#define ZERO_FORCE_EXT_DEADBAND_RAW        120.0
#define ZERO_FORCE_EXT_FULL_RAW            450.0
#define ZERO_FORCE_EXT_LPF_ALPHA           0.97
#define ZERO_FORCE_CMD_LEAD_LIMIT_DEG      0.20
#define ZERO_FORCE_CMD_SYNC_RATE           0.03
#define ZERO_FORCE_VEL_LIMIT_DEG_S         3.0

/* J7 轻拖优化：末端小关节摩擦/线缆阻力明显时，单独降低外力残差阈值、
 * 提高导纳限速和目标超前窗口。只作用于 J7，不影响 J1~J6。
 */
#define J7_ZERO_FORCE_EXT_DEADBAND_RAW     70.0
#define J7_ZERO_FORCE_EXT_FULL_RAW         280.0
#define J7_ZERO_FORCE_VEL_LIMIT_DEG_S      5.0
#define J7_ZERO_FORCE_CMD_LEAD_LIMIT_DEG   0.35

/* 静止启动死区：方案 1，低速连续速度确认启动。
 * 不再用 ext_raw / 0x6077 电流残差判断启动方向，避免外力电流变化被噪声淹没后误触发。
 * 逻辑：
 *   1) |v_raw| 连续超过 VEL_ON 若干周期后，确认用户已经带出了微小速度方向；
 *   2) 在正常速度门控 deadband 以下，按该速度方向给一部分 deadzone 补偿；
 *   3) 速度超过正常 deadband 后，平滑交给原 tanh(v/V_SMOOTH) 速度死区补偿；
 *   4) |v_raw| 低于 VEL_OFF 时释放，防止松手后自走。
 * 注意：这里不改变 Z_SCALE_Jx_DEFAULT，只是在低速启动阶段额外给一个速度确认门控。
 */
#define ZERO_FORCE_STARTUP_DZ_ENABLE          1
#define ZERO_FORCE_STARTUP_VEL_ON_RAW         10.0   /* 普通关节：连续超过该微速阈值才启动 */
#define ZERO_FORCE_STARTUP_VEL_OFF_RAW        3.0    /* 回落到该阈值以下释放启动补偿 */
#define ZERO_FORCE_STARTUP_VEL_CONFIRM_CYCLES 6      /* 1ms 周期下约 6ms 同向确认 */
#define ZERO_FORCE_STARTUP_DZ_SCALE           0.50   /* 普通关节启动阶段只给 50% z*bc，避免突跳 */

/* J6 摩擦偏大，启动补偿略强；J7 小关节更容易自激，启动补偿更保守。 */
#define J6_ZERO_FORCE_STARTUP_VEL_ON_RAW      10.0
#define J6_ZERO_FORCE_STARTUP_VEL_OFF_RAW     4.0
#define J6_ZERO_FORCE_STARTUP_DZ_SCALE        0.60
#define J7_ZERO_FORCE_STARTUP_VEL_ON_RAW      6.0
#define J7_ZERO_FORCE_STARTUP_VEL_OFF_RAW     3.0
#define J7_ZERO_FORCE_STARTUP_DZ_SCALE        0.40

static const double ZERO_FORCE_ADMIT_GAIN_DEG_PER_S_PER_RAW[NUM_JOINTS] = {
    0.0030, 0.0030, 0.0025, 0.0025, 0.0020, 0.0040, 0.0040,
    0.0030, 0.0030, 0.0025, 0.0025, 0.0020, 0.0040, 0.0040
};


/* ===================== 零力导纳 torque bias 标定 =====================
 * 纯零力拖动不能直接用 tq_fb - iq_g - iq_dz 当外力；0x6077 常有零偏。
 * 进入 OP 后先静止采样，得到每个关节的残差零偏：
 *   bias[j] = avg((tq_fb - iq_g - iq_dz) * ext_sign[j])
 * 之后外力残差：
 *   ext_raw = (tq_fb - iq_g - iq_dz) * ext_sign[j] - bias[j]
 * 注意：改变 s/g/d 后建议重新 tb 标定。
 */
#define ZERO_FORCE_BIAS_ENABLE             1
#define ZERO_FORCE_BIAS_SAMPLES            1500    /* 1 ms 周期约 1.5 s */
#define ZERO_FORCE_BIAS_MIN_GRAVITY_RAMP   0.98    /* 等 gravity ramp 基本稳定后再采样 */
#define ZERO_FORCE_AUTO_BIAS_ON_START      1
#define ZERO_FORCE_AUTO_ENABLE_AFTER_BIAS  0       /* 安全起见，标定后不自动 m=1；手动 m 1 */


/* ===================== 末端回中导纳配置 =====================
 * 默认开启：
 *   - 程序进入 Operation enabled 后，把当时末端位置自动记录为 home；
 *   - e 1/eh 可重新记录当前末端位置为 home；
 *   - 人手推末端时，根据关节外力残差估计等效末端力，生成末端速度；
 *   - 松手后，虚拟弹簧把末端拉回 home。
 *
 * 注意：这里默认只控制末端 XYZ 平移，不控制姿态；底层仍是 CSP + 0x6071 重力/死区前馈。
 * 如果 URDF 中 EE_FRAME_NAME 不存在，会自动退化到 J7 关节坐标作为“末端近似点”。
 */
#define EE_ADMIT_ENABLE_DEFAULT           0
#define EE_FRAME_NAME                     "arm_l_link_7"
#define EE_FALLBACK_JOINT_INDEX            6 /* L7, not the last (R7) entry */
#define EE_FORCE_LPF_ALPHA                0.96
#define EE_FORCE_DEADBAND_RAW             300.0
#define EE_FORCE_FULL_RAW                 1000.0
#define EE_FORCE_TO_VEL_GAIN_M_S_PER_RAW  0.0      /* 安全版：先关闭外力残差驱动，避免启动乱动；回位验证稳定后再试 0.00005 */
#define EE_RETURN_K_M_S_PER_M             0.00     /* 保持关闭笛卡尔回位项：只用关节空间连续轨迹回 home，避免多闭环打架 */
#define EE_CART_DAMPING                   0.00
#define EE_CART_VEL_LIMIT_M_S             0.000
#define EE_JOINT_STEP_LIMIT_DEG           0.000    /* 不再叠加雅可比小步，只用关节空间连续 q_ref 轨迹 */
/* 末端回中时，关节目标不再只取 q_now + 1ms 小步，而是积分成一个小的超前目标。
 * 该限幅限制 target 与 actual 的最大关节误差，避免目标漂走或突然拉扯。
 */
#define EE_JOINT_TARGET_LEAD_LIMIT_DEG    2.00
#define EE_DLS_LAMBDA                     0.100
#define EE_HOME_SETTLE_CYCLES             100     /* 恒定 home 刚度模式下只保留 100ms 启动保护；若已稳定可改 0 */

/* 关节 home 回位兜底：末端雅可比回位太弱或 EE frame 不准时，
 * 直接给每个关节一个很小的 home 方向拉回分量，保证“推开-松手-回到启动姿态”。
 * 这不是替代末端回位，而是安全兜底；限幅很小，不会突然拉飞。
 */
#define EE_JOINT_HOME_BACKUP_ENABLE       0
#define EE_JOINT_HOME_BACKUP_GAIN         0.004
#define EE_JOINT_HOME_BACKUP_STEP_DEG     0.006

/* 到位停止区：进入这个窗口后，不再继续积分目标，也不再用关节 home 兜底拉扯。
 * 目的：避免已经回到 home 附近后，因为静摩擦/死区补偿/低刚度 CSP 形成来回抖动。
 */
#define EE_RETURN_POS_DEADBAND_M          0.006   /* 末端距离 home 小于 6 mm 认为到位 */
#define EE_RETURN_SLOW_ZONE_M             0.030   /* 30 mm 内线性减速，避免撞到 home 附近还很猛 */
#define EE_JOINT_HOME_DEADBAND_DEG        0.12    /* 单关节距 home 小于 0.3 deg 时兜底项不再拉 */
#define EE_JOINT_HOME_MAXERR_STOP_DEG     0.40    /* 7 关节都小于 0.40 deg 且末端到位时，完全停止回位 */

/* 平滑快速回位：用连续速度状态 + 限加速度 S 曲线替代“固定小步兜底”。
 * 目的：既能快速回到 home，又避免每周期固定 q_home_step 造成一顿一顿和到位抖动。
 */
#define EE_SMOOTH_HOME_RETURN_ENABLE      1
#define EE_SMOOTH_RETURN_POS_DEADBAND_DEG 0.10
#define EE_SMOOTH_RETURN_K_VEL            2.8     /* 高刚度版本：目标速度略降，依靠更高KP/KD平滑快速跟随 */
#define EE_SMOOTH_RETURN_MAX_ACC_DEG_S2   55.0    /* 限加速度，降低 stick-slip 顿挫 */
#define EE_SMOOTH_RETURN_STOP_VEL_DEG_S   0.05
static const double EE_SMOOTH_RETURN_VMAX_DEG_S[NUM_JOINTS] = {
    14.0, 14.0, 12.0, 10.0, 8.0, 5.5, 4.0,
    14.0, 14.0, 12.0, 10.0, 8.0, 5.5, 4.0
};

/* 回位专用静摩擦补偿：
 * 问题：原死区补偿主要按实际速度触发。某些方向回 home 时，
 *       刚启动速度接近 0，死区补偿为 0，低刚度 CSP 目标误差又有限，
 *       就可能卡在静摩擦里，表现为“某些方向推开后回不来”。
 * 修正：末端回中模式 e=1 且已经离开 home 时，即使实际速度还没起来，
 *       也允许按“回 home 方向”给一小部分 ±bc 补偿。
 * 注意：不改变 Z_SCALE_Jx_DEFAULT，只是在回位阶段对已有 z 做门控。
 */
#define EE_RETURN_DZ_ENABLE              1
#define EE_RETURN_DZ_SCALE               0.50    /* 默认回 home 方向低速死区补偿比例 */
/* 每关节回位死区缩放。现在 J1~J7 都按同一套规则：
 *   z j 1.0 -> 约 0.5 * DEADZONE_BC_OVERRIDE_MA_J[j]
 *   z j 2.0 -> 约 1.0 * DEADZONE_BC_OVERRIDE_MA_J[j]
 * 如果某个小关节松手自走或抖动，优先把该关节 EE_RETURN_DZ_SCALE_J[j] 或 z j 降低。
 */
static const double EE_RETURN_DZ_SCALE_J[NUM_JOINTS] = {
    0.50, 0.50, 0.50, 0.50, 0.50, 0.50, 0.50,
    0.50, 0.50, 0.50, 0.50, 0.50, 0.50, 0.50
};
#define EE_RETURN_DZ_ERR_DEADBAND_DEG    0.05
#define EE_RETURN_DZ_ERR_FULL_DEG        1.50
#define EE_RETURN_DZ_MIN_QDOT_DEG_S      0.01

/* 跟随误差限幅改为每关节不同。大关节需要更大的 lead 才能克服静摩擦；
 * 小关节 lead 太大容易抖，所以保守一些。
 */
static const double EE_JOINT_TARGET_LEAD_LIMIT_DEG_J[NUM_JOINTS] = {
    3.00, 3.00, 2.40, 2.00, 1.50, 2.00, 0.80,
    3.00, 3.00, 2.40, 2.00, 1.50, 2.00, 0.80
};

/* ===================== 恒定 home 刚度模式 =====================
 * 目的：消除“初始推动很软、推开后再推很硬”的手感不一致。
 * 思路：从启动记录 home 后，0x607A 始终指向 home 附近的弹簧目标：
 *   target = q_now + clamp(q_home - q_now, ±lead_limit)
 * 这样初始轻推时和推开后的回拉刚度都由同一组 CSP KP/KD + lead_limit 决定，
 * 不再分“自由拖动阶段 / 回 home 阶段”，也不再依赖 q_ref/v_ref 轨迹切换。
 */
#define EE_CONSTANT_HOME_STIFFNESS_ENABLE 0
#define EE_CONSTANT_HOME_DEADBAND_DEG     0.00   /* 想要完全一致就设 0；若到位微抖可设 0.03~0.08 */

static const double EE_CONSTANT_HOME_LEAD_LIMIT_DEG_J[NUM_JOINTS] = {
    2.5, 2.5, 2.50, 2.5, 1.5, 1.80, 0.60,
    2.5, 2.5, 2.50, 2.5, 1.5, 1.80, 0.60
};

/* 连续回位修正：
 * 1) 回位阶段优先按 qdot_ref/home 方向给死区补偿，不再按实际速度反复切换方向。
 * 2) 对死区电流做一阶低通，避免 ±bc 突然出现/消失造成一顿一顿。
 * 3) 可选把 qdot_ref 写入 0x60FF，若驱动器在 CSP 下支持 velocity feed-forward，会更顺。
 */
#define EE_RETURN_DZ_LPF_ALPHA           0.97
#define EE_RETURN_PRIORITIZE_REF_DZ      0
#define EE_CSP_VELOCITY_FF_ENABLE        0    /* 先关闭0x60FF速度前馈；部分驱动器会把它当速度命令导致顿挫 */

/* 回位卡滞自适应增强：
 * 某些姿态/方向回不来时，通常是低速静摩擦 + 低刚度 CSP 目标误差不够。
 * 这里检测“离 home 还比较远、参考速度想回去、但实际速度很小”的卡滞状态，
 * 自动临时放大关节目标超前限幅和回位死区补偿；一旦运动起来或接近 home 就衰减。
 */
#define EE_RETURN_STALL_BOOST_ENABLE       0    /* 关闭卡滞boost：boost升降会造成一顿一顿，改用更高KP/KD和更大lead */
#define EE_RETURN_STALL_ERR_DEG            0.80
#define EE_RETURN_STALL_VEL_RAW            45.0
#define EE_RETURN_STALL_QDOT_REF_DEG_S     0.20
#define EE_RETURN_STALL_BOOST_RISE_PER_S   1.50
#define EE_RETURN_STALL_BOOST_FALL_PER_S   2.50
#define EE_RETURN_STALL_BOOST_MAX          2.20


#define J67_DEADZONE_TABLE_N             56
static const double J67_DZ_Q_DEG[J67_DEADZONE_TABLE_N] = {
    -180.0, -175.0, -165.0, -160.0, -155.0, -145.0, -140.0, -130.0,
    -125.0, -120.0, -115.0, -105.0, -100.0, -90.0, -85.0, -80.0,
    -75.0, -60.0, -55.0, -50.0, -40.0, -35.0, -25.0, -20.0,
    -15.0, -5.0, 0.0, 5.0, 15.0, 20.0, 25.0, 30.0,
    35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0,
    75.0, 80.0, 85.0, 90.0, 95.0, 105.0, 115.0, 130.0,
    140.0, 145.0, 150.0, 155.0, 160.0, 165.0, 170.0, 175.0
};
static const double J67_DZ_B0_IQ_MA[J67_DEADZONE_TABLE_N] = {
    72.5, 90.0, 56.5, 45.5, 86.0, 61.5, 110.5, 40.5,
    106.5, 43.5, 120.5, 81.0, 90.0, 71.5, 152.5, 65.0,
    84.0, 65.5, 11.0, 78.5, 67.0, 81.0, 11.0, 73.5,
    84.5, 66.5, 44.0, 135.5, 53.5, 75.5, 114.5, 86.0,
    48.0, 102.0, 66.5, 98.5, 89.5, 29.5, 119.0, 108.5,
    45.0, -24.0, 102.5, 39.0, 75.0, 28.0, 34.0, 117.5,
    9.0, 94.5, 62.0, 111.5, 5.0, 62.0, 82.5, 67.5
};
static const double J67_DZ_BC_IQ_MA[J67_DEADZONE_TABLE_N] = {
    406.5, 416.0, 391.5, 372.5, 418.0, 364.5, 327.5, 369.5,
    407.5, 374.5, 469.5, 385.0, 428.0, 402.5, 472.5, 421.0,
    445.0, 390.5, 351.0, 417.5, 396.0, 360.0, 349.0, 419.5,
    434.5, 417.5, 364.0, 402.5, 412.5, 416.5, 415.5, 433.0,
    396.0, 430.0, 405.5, 421.5, 447.5, 359.5, 420.0, 458.5,
    397.0, 324.0, 428.5, 388.0, 408.0, 414.0, 317.0, 334.5,
    348.0, 404.5, 394.0, 439.5, 310.0, 434.0, 407.5, 407.5
};

/* ===================== 每关节实测死区前馈参数 =====================
 * 这里是最核心的调参入口：
 *   DEADZONE_BC_OVERRIDE_MA_J[j]  : 第 j 关节的实测死区半宽，单位 mA。
 *   DEADZONE_MAX_COMP_MA_J[j]     : 第 j 关节最终 iq_dz 的安全限幅，单位 mA。
 * 默认设计为纯零力拖动：死区方向来自速度/外力残差，不再按 home 方向补偿。
 *
 * 下面数值中，J2=600mA 来自你的实测；其他关节先按原表和日志量级给保守初值，
 * 后续建议用同一死区扫描方法逐个关节替换。
 */
static const double DEADZONE_BC_OVERRIDE_MA_J[NUM_JOINTS] = {
    J1_DEADZONE_BC_OVERRIDE_MA,
    J2_DEADZONE_BC_OVERRIDE_MA,
    J3_DEADZONE_BC_OVERRIDE_MA,
    J4_DEADZONE_BC_OVERRIDE_MA,
    J5_DEADZONE_BC_OVERRIDE_MA,
    J6_DEADZONE_BC_OVERRIDE_MA,
    J7_DEADZONE_BC_OVERRIDE_MA,
    R_J1_DEADZONE_BC_OVERRIDE_MA,
    R_J2_DEADZONE_BC_OVERRIDE_MA,
    R_J3_DEADZONE_BC_OVERRIDE_MA,
    R_J4_DEADZONE_BC_OVERRIDE_MA,
    R_J5_DEADZONE_BC_OVERRIDE_MA,
    R_J6_DEADZONE_BC_OVERRIDE_MA,
    R_J7_DEADZONE_BC_OVERRIDE_MA
};

static const double DEADZONE_MAX_COMP_MA_J[NUM_JOINTS] = {
    J1_DEADZONE_MAX_COMP_MA,
    J2_DEADZONE_MAX_COMP_MA,
    J3_DEADZONE_MAX_COMP_MA,
    J4_DEADZONE_MAX_COMP_MA,
    J5_DEADZONE_MAX_COMP_MA,
    J6_DEADZONE_MAX_COMP_MA,
    J7_DEADZONE_MAX_COMP_MA,
    R_J1_DEADZONE_MAX_COMP_MA,
    R_J2_DEADZONE_MAX_COMP_MA,
    R_J3_DEADZONE_MAX_COMP_MA,
    R_J4_DEADZONE_MAX_COMP_MA,
    R_J5_DEADZONE_MAX_COMP_MA,
    R_J6_DEADZONE_MAX_COMP_MA,
    R_J7_DEADZONE_MAX_COMP_MA
};

/* z 命令最大倍率。最终 iq_dz 仍会受到 DEADZONE_MAX_COMP_MA_J[j] 限幅。 */
#define DEADZONE_Z_SCALE_MAX              8.0

static const char *g_pin_urdf_path = "/home/mobilebot/Documents/dexbot/dexbot.urdf";
static volatile int g_gravity_ff_enable = GRAVITY_FF_ENABLE_DEFAULT;

/* ===================== 每关节 scale 初始值配置 =====================
 * S_SCALE_Jx_DEFAULT：第 x 关节重力补偿比例，对应运行命令 s x <scale>。
 * Z_SCALE_Jx_DEFAULT：第 x 关节软死区补偿比例，对应运行命令 z x <scale>。
 *
 * 运行时仍可用命令修改：
 *   s 0.20        设置所有关节 gravity scale
 *   s 4 0.05      单独设置 J4 gravity scale
 *   z 0.10        设置所有关节 deadzone scale
 *   z 7 0.20      单独设置 J7 deadzone scale
 */

#define S_SCALE_J1_DEFAULT      0.65
#define S_SCALE_J2_DEFAULT      0.50
#define S_SCALE_J3_DEFAULT      0.50
#define S_SCALE_J4_DEFAULT      0.65
#define S_SCALE_J5_DEFAULT      0.20
#define S_SCALE_J6_DEFAULT      0.50
#define S_SCALE_J7_DEFAULT      0.00   /* J7 重力矩通常接近 0，默认先关闭重力补偿 */

#define R_S_SCALE_J1_DEFAULT    0.50
#define R_S_SCALE_J2_DEFAULT    0.80
#define R_S_SCALE_J3_DEFAULT    0.50
#define R_S_SCALE_J4_DEFAULT    0.65
#define R_S_SCALE_J5_DEFAULT    0.50
#define R_S_SCALE_J6_DEFAULT    0.50
#define R_S_SCALE_J7_DEFAULT    0.00

#define Z_SCALE_J1_DEFAULT      0.45
#define Z_SCALE_J2_DEFAULT      0.15
#define Z_SCALE_J3_DEFAULT      0.20
#define Z_SCALE_J4_DEFAULT      0.50
#define Z_SCALE_J5_DEFAULT      0.50
#define Z_SCALE_J6_DEFAULT      0.10
#define Z_SCALE_J7_DEFAULT      0.30   /* J7 轻拖优化：配合 bc=180mA，满速约 108mA 补偿 */

/* Right arm defaults copied from rightArm_enddrag.cpp. */

#define R_Z_SCALE_J1_DEFAULT    1.10
#define R_Z_SCALE_J2_DEFAULT    0.20
#define R_Z_SCALE_J3_DEFAULT    0.40
#define R_Z_SCALE_J4_DEFAULT    0.80
#define R_Z_SCALE_J5_DEFAULT    0.40
#define R_Z_SCALE_J6_DEFAULT    0.40
#define R_Z_SCALE_J7_DEFAULT    0.75


static volatile double g_gravity_ff_scale_joint[NUM_JOINTS] = {
    S_SCALE_J1_DEFAULT,
    S_SCALE_J2_DEFAULT,
    S_SCALE_J3_DEFAULT,
    S_SCALE_J4_DEFAULT,
    S_SCALE_J5_DEFAULT,
    S_SCALE_J6_DEFAULT,
    S_SCALE_J7_DEFAULT,
    R_S_SCALE_J1_DEFAULT,
    R_S_SCALE_J2_DEFAULT,
    R_S_SCALE_J3_DEFAULT,
    R_S_SCALE_J4_DEFAULT,
    R_S_SCALE_J5_DEFAULT,
    R_S_SCALE_J6_DEFAULT,
    R_S_SCALE_J7_DEFAULT
};

/* J1~J7: 低阻抗拖拽 + 重力补偿 + 死区补偿 */
#define J1_DRAG_MODE_ENABLE     1
#define J1_DRAG_KP              0
#define J1_DRAG_KD              2

#define J2_DRAG_MODE_ENABLE     1
#define J2_DRAG_KP              0
#define J2_DRAG_KD              3

#define J3_DRAG_MODE_ENABLE     1
#define J3_DRAG_KP              0
#define J3_DRAG_KD              3

#define J4_DRAG_MODE_ENABLE     1
#define J4_DRAG_KP              0
#define J4_DRAG_KD              3

#define J5_DRAG_MODE_ENABLE     1
#define J5_DRAG_KP              0
#define J5_DRAG_KD              2

#define J6_DRAG_MODE_ENABLE     1
#define J6_DRAG_KP              0
#define J6_DRAG_KD              0   /* J6 手感偏僵硬：先去掉驱动器速度阻尼 */

#define J7_DRAG_MODE_ENABLE     1
#define J7_DRAG_KP              0
#define J7_DRAG_KD              0   /* J7 小关节也先去掉速度阻尼，避免拖动粘滞 */

static int joint_is_drag_mode(int j)
{
    int lj = local_joint_index(j);
    return (lj == 0 && J1_DRAG_MODE_ENABLE) ||
           (lj == 1 && J2_DRAG_MODE_ENABLE) ||
           (lj == 2 && J3_DRAG_MODE_ENABLE) ||
           (lj == 3 && J4_DRAG_MODE_ENABLE) ||
           (lj == 4 && J5_DRAG_MODE_ENABLE) ||
           (lj == 5 && J6_DRAG_MODE_ENABLE) ||
           (lj == 6 && J7_DRAG_MODE_ENABLE);
}

static kp_kd_type_t drag_kp_for_joint(int j)
{
    switch (local_joint_index(j)) {
        case 0: return (kp_kd_type_t)J1_DRAG_KP;
        case 1: return (kp_kd_type_t)J2_DRAG_KP;
        case 2: return (kp_kd_type_t)J3_DRAG_KP;
        case 3: return (kp_kd_type_t)J4_DRAG_KP;
        case 4: return (kp_kd_type_t)J5_DRAG_KP;
        case 5: return (kp_kd_type_t)J6_DRAG_KP;
        case 6: return (kp_kd_type_t)J7_DRAG_KP;
        default: return 0;
    }
}

static kp_kd_type_t drag_kd_for_joint(int j)
{
    switch (local_joint_index(j)) {
        case 0: return (kp_kd_type_t)J1_DRAG_KD;
        case 1: return (kp_kd_type_t)J2_DRAG_KD;
        case 2: return (kp_kd_type_t)J3_DRAG_KD;
        case 3: return (kp_kd_type_t)J4_DRAG_KD;
        case 4: return (kp_kd_type_t)J5_DRAG_KD;
        case 5: return (kp_kd_type_t)J6_DRAG_KD;
        case 6: return (kp_kd_type_t)J7_DRAG_KD;
        default: return 0;
    }
}

static const int HOLD_JOINT_ENABLE[NUM_JOINTS] = {
    0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0
};

static const double HOLD_Q_RVIZ_DEG[NUM_JOINTS] = {
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
};

#define HOLD_JOINT_KP           300
#define HOLD_JOINT_KD           20

#define FREE_JOINT_KP           0
#define FREE_JOINT_KD           0

#define TORQUE_FF_CMD_RAW       0
#define PRINT_INTERVAL_SEC      999999.0
#define PRINT_POLL_US           10000

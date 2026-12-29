#!/usr/bin/env bash
set -euo pipefail

task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
binary="${task_dir}/build_rt/bin/robot_rt_shm"
interface="${1:-enp170s0}"
shm_name="${2:-/soem_robot48_v2}"
extra_args=()
if (( $# > 2 )); then
    extra_args=("${@:3}")
fi
arm_diag=0
gain_echo=0
l1_csp_test=0
arm_csp_test=0
arm_csp_reset_warn_test=0
arm_csp_sliced_test=0
legacy_soft=0
rt_args=()
for arg in "${extra_args[@]}"; do
    if [[ "$arg" == --arm-diag ]]; then
        arm_diag=1
    elif [[ "$arg" == --gain-echo ]]; then
        gain_echo=1
    elif [[ "$arg" == --l1-csp-test ]]; then
        l1_csp_test=1
    elif [[ "$arg" == --arm-csp-test ]]; then
        arm_csp_test=1
    elif [[ "$arg" == --arm-csp-reset-warn-test ]]; then
        arm_csp_reset_warn_test=1
    elif [[ "$arg" == --arm-csp-sliced-test ]]; then
        arm_csp_sliced_test=1
    elif [[ "$arg" == --legacy-soft ]]; then
        legacy_soft=1
    else
        rt_args+=("$arg")
    fi
done
if (( arm_diag + gain_echo + l1_csp_test + arm_csp_test + arm_csp_reset_warn_test + arm_csp_sliced_test + legacy_soft > 1 )); then
    echo "Choose only one arm test variant." >&2
    exit 1
fi
if (( arm_diag )); then
    binary="${task_dir}/build_rt/bin/robot_rt_shm_arm_diag"
elif (( gain_echo )); then
    binary="${task_dir}/build_rt/bin/robot_rt_shm_gain_echo"
elif (( l1_csp_test )); then
    binary="${task_dir}/build_rt/bin/robot_rt_shm_l1_csp_test"
elif (( arm_csp_test )); then
    binary="${task_dir}/build_rt/bin/robot_rt_shm_arm_csp_test"
elif (( arm_csp_reset_warn_test )); then
    binary="${task_dir}/build_rt/bin/robot_rt_shm_arm_csp_reset_warn_test"
elif (( arm_csp_sliced_test )); then
    binary="${task_dir}/build_rt/bin/robot_rt_shm_arm_csp_sliced_test"
elif (( legacy_soft )); then
    # Rollback build: mode 1 is the old software impedance, no drive CSP.
    binary="${task_dir}/build_rt/bin/robot_rt_shm_legacy_soft"
else
    for arg in "${rt_args[@]}"; do
        if [[ "$arg" == --hand-vendor-direct ]]; then
            binary="${task_dir}/build_rt/bin/robot_rt_shm_vendor_compare"
            break
        fi
    done
fi
process_pattern='^[^ ]*/(robot_rt_(shm(_vendor_compare|_arm_diag|_gain_echo|_l1_csp_test|_arm_csp_test|_arm_csp_reset_warn_test|_arm_csp_sliced_test|_legacy_soft)?|hand_[^ ]+)|ros2_shm_bridge)( |$)|^(/usr/bin/)?python3 [^ ]*/robot_control_gui( |$)'

if [[ ! -x "${binary}" ]]; then
    echo "Missing RT executable: ${binary}" >&2
    if (( arm_diag || gain_echo || l1_csp_test || arm_csp_test || arm_csp_reset_warn_test || arm_csp_sliced_test || legacy_soft )); then
        # -P/-F are required: a bare `xmake build` here picks up the repo-root
        # xmake.lua and reports "build ok" without building this target.
        echo "Build it first with: CONDA_PREFIX=/home/mobilebot/miniconda3/envs/mujoco xmake build -P ${task_dir} -F ${task_dir}/xmake.lua $(basename -- "${binary}")" >&2
    else
        echo "Build it first with: bash ${task_dir}/build_rt.sh" >&2
    fi
    exit 1
fi

if [[ "${shm_name}" != /* ]]; then
    echo "SHM name must start with '/': ${shm_name}" >&2
    exit 1
fi

if pgrep -a -f "${process_pattern}" >/dev/null; then
    echo "A robot RT, bridge, or GUI process is already running." >&2
    echo "Stop the old stack cleanly before starting manual hardware mode:" >&2
    pgrep -a -f "${process_pattern}" >&2 || true
    exit 2
fi

echo "Starting MANUAL hardware mode with $(basename -- "${binary}")."
if (( arm_diag )); then
    echo "Arm diagnostic snapshot enabled; arm control law and torque limits are unchanged."
fi
if (( gain_echo )); then
    echo "L1 OP same-value gain echo candidate; use 'gain echo L1' only with SHM disarmed and m=0."
fi
if (( l1_csp_test )); then
    echo "L1 CSP Kp switch candidate: arm_mode=1 writes/verifies Kp=300, arm_mode=0 returns to Kp=0."
fi
if (( legacy_soft )); then
    echo "ROLLBACK BUILD: mode 1 is the legacy SOFTWARE impedance (Kp/Kd in Nm/rad), drive Kp stays 0 and mode 2 is rejected."
    echo "None of the 2026-09-18 tuned defaults, csp console commands or auto-start options exist in this build."
fi
if (( arm_csp_test || arm_csp_reset_warn_test || arm_csp_sliced_test || (!legacy_soft && !arm_diag && !gain_echo && !l1_csp_test) )); then
    echo "14-arm CSP candidate: one OP Kp write/readback per axis, all targets held until every Kp is verified."
    echo "Mode 1 uses drive Kp raw 300; opt-in GUI mode 2 uses per-axis raw Kp 1..300. Software torque Kp/Kd is ignored; drive D stays at its drag setting."
    echo "Arm target profile: max 2 deg/s, acceleration 4 deg/s^2; torso/neck: max 2 deg/s, acceleration 4 deg/s^2."
fi
if (( arm_csp_sliced_test || (!legacy_soft && !arm_diag && !gain_echo && !l1_csp_test && !arm_csp_test && !arm_csp_reset_warn_test) )); then
    echo "SLICED MAILBOX (B1): CoE Kp transfers run in the PDO thread, at most one EtherCAT datagram per 1 ms cycle."
    echo "No mailbox traffic races the cyclic frame; idle cycles cost nothing. WKC policy is unchanged."
    echo "--auto-start (= --auto-hand-reset --auto-shm-arm) runs both console steps by itself; the hand reset MOVES the fingers."
    echo "--shm-arm-wait <sec> widens the arm Waiting window so 'shm arm' can be typed BEFORE the bridge and GUI start."
    echo "Mode 1 here is the ADJUSTABLE compliant mode: GUI Kp/Kd map onto raw drive Kp 0-300 / Kd 0-2000 (0 = no position hold)."
    echo "Mode 2 is the fixed tuned set (Kp 300 + per-joint Kd/vff/ff, smallest tracking error); its GUI gains are ignored."
    echo "Tuned defaults (2026-09-17): arm drive Kd/vff/ff per joint in drive position mode (replaces the drag-D note above); TiHu lead 0.5, no reset on clamp;"
    echo "T2/T3 PID 1000/500/600/400 written in PRE-OP and restored at exit. Add --no-csp-defaults for the untuned baseline."
fi
if (( arm_csp_reset_warn_test )); then
    echo "RESET WARNING TEST: only an initial idle RightHand Thumb exact 0x0002 may enter one 0x55 reset attempt; persistent 0x0002 cannot earn reset_ready."
fi
echo "There is no PLUS3 amplitude gate and no 15-second diagnostic timeout."
echo "GUI absolute targets remain bounded by the device/URDF limits; q or Ctrl-C stops the session."
# The RT reads tihu_mech_zero_counts.yaml by a path relative to the working
# directory, and reads no other file and writes none.  Launching from anywhere
# but the repository root made it report the zeros as missing and abort the
# preflight before EtherCAT even started, so anchor the working directory here.
repo_root="$(cd -- "${task_dir}/../.." && pwd)"
if [[ ! -f "${repo_root}/tihu_mech_zero_counts.yaml" ]]; then
    echo "Missing TiHu zero file: ${repo_root}/tihu_mech_zero_counts.yaml" >&2
    exit 1
fi
cd "${repo_root}"
exec "${binary}" --hardware "${interface}" --shm "${shm_name}" "${rt_args[@]}"

#!/usr/bin/env bash
set -e -o pipefail
release="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if (($# > 1)); then
    echo '用法：start_teleop.sh [--check | --observe | --control]' >&2
    exit 2
fi
mode="${1:---observe}"
case "$mode" in
    --check|--observe|--control) ;;
    *) echo '用法：start_teleop.sh [--check | --observe | --control]' >&2; exit 2 ;;
esac
source "$release/teleop_env.bash"
release="$baseline"
source "$HOME/robot_wired_only_20261017/wired_env.sh" orin

export DEXBOT2_TIMING_TRACE=1
launch=(ros2 launch dexbot2_hardware trace1228.launch.py recording_mode:=normal
        "robot_config:=$candidate/robot_orin_s600_abi5.json"
        vr_enabled:=true vr_host:=192.168.1.114 vr_port:=8012
        "vr_cert_file:=$release/tls/server.crt" "vr_key_file:=$release/tls/server.key")
if [[ "$mode" == --check ]]; then
    openssl verify -CAfile "$release/tls/rootCA.crt" -purpose sslserver \
        -verify_ip 192.168.1.114 "$release/tls/server.crt"
    "${launch[@]}" "params_file:=$release/observe.yaml" --show-args
    if ! timeout 6 ros2 topic info /robot/feedback --no-daemon --spin-time 3; then
        echo '当前未发现 ABI 5 的 /robot/feedback。'
    fi
    exit 0
fi

params="$release/observe.yaml"
if [[ "$mode" == --control ]]; then
    if ! feedback=$(timeout 6 ros2 topic info /robot/feedback --no-daemon --spin-time 3 2>&1); then
        printf '启动失败 · Orin 未发现 S600 反馈。请核对有线网络和 ABI5 桥。\n%s\n' "$feedback" >&2
        exit 1
    fi
    if ! grep -Fxq 'Type: soem_shm_control/msg/RobotFeedback' <<<"$feedback"; then
        printf '启动失败 · /robot/feedback 类型不匹配，需要 ABI5 RobotFeedback。\n%s\n' "$feedback" >&2
        exit 1
    fi
    if ! grep -Fxq 'Publisher count: 1' <<<"$feedback"; then
        printf '启动失败 · S600 反馈源数量异常，需要唯一发布者。\n%s\n' "$feedback" >&2
        exit 1
    fi
    params="$release/control.yaml"
fi
printf 'PICO https://192.168.1.114:8012/\n'
exec "${launch[@]}" "params_file:=$params"

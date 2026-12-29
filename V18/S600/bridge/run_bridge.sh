#!/usr/bin/env bash
set -euo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ${ROBOT_ROS_BRIDGE_CLEAN:-0} != 1 ]]; then
    exec env -u CONDA_PREFIX -u PYTHONPATH -u LD_LIBRARY_PATH \
        PATH=/usr/bin:/bin:/opt/ros/humble/bin ROBOT_ROS_BRIDGE_CLEAN=1 \
        /bin/bash --noprofile --norc "$task_dir/run_bridge.sh" "$@"
fi
set +u
source /opt/ros/humble/setup.bash
source "$task_dir/install_ros/share/soem_shm_control/local_setup.bash"
set -u
has_legacy=0
for arg in "$@"; do
    if [[ "$arg" == *legacy_feedback* ]]; then
        has_legacy=1
        break
    fi
done
if [[ $has_legacy -eq 0 ]]; then
    exec "$task_dir/install_ros/lib/soem_shm_control/ros2_shm_bridge" "$@" --ros-args -p legacy_feedback:=true
fi
exec "$task_dir/install_ros/lib/soem_shm_control/ros2_shm_bridge" "$@"

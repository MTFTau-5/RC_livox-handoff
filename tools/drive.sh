#!/usr/bin/env bash
# MuJoCo and ROS 2 can use different Python ABIs.
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ "${1:-}" != --save-snapshot ]]; then
    sim_python="${MUJOCO_PYTHON:-$(command -v python3)}"
    if ! "$sim_python" -c 'import mujoco, glfw, numpy' 2>/dev/null; then
        sim_python="$HOME/miniconda3/envs/Tuna/bin/python3"
    fi
    "$sim_python" -c 'import mujoco, glfw, numpy' || { echo 'Set MUJOCO_PYTHON to a Python with mujoco, glfw, numpy.' >&2; exit 1; }
fi
source /opt/ros/jazzy/setup.bash
source build/frontend/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${LIXVO_SIM_DOMAIN:-117}"
export PYTHONUNBUFFERED=1

# Debug an active session without taking its simulation lock.
if [[ "${1:-}" == --save-snapshot ]]; then
    if (( $# != 1 )); then
        echo 'Usage: bash tools/drive.sh --save-snapshot' >&2
        exit 2
    fi
    echo "Requesting /lixvo/save on ROS domain $ROS_DOMAIN_ID"
    response=$(timeout 10s ros2 service call /lixvo/save std_srvs/srv/Trigger '{}') || {
        status=$?
        if (( status == 124 )); then
            echo 'No response within 10s. Check the simulation and LIXVO_SIM_DOMAIN.' >&2
        fi
        exit "$status"
    }
    printf '%s\n' "$response"
    [[ "$response" == *'success=True'* ]] || exit 1
    echo 'Snapshot queued. Wait for "saved <path>" in the simulation terminal or session.log.'
    exit 0
fi

mkdir -p build/drive
exec 9>"build/drive/session-${ROS_DOMAIN_ID}.lock"
flock -n 9 || { echo 'A simulation already owns this domain. Close its MuJoCo window first.' >&2; exit 1; }
exec "$sim_python" tools/drive/drive.py "$@"

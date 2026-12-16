#!/usr/bin/env bash
# MuJoCo and ROS 2 can use different Python ABIs.
set -eo pipefail
cd "$(dirname "$0")/.."
sim_python="${MUJOCO_PYTHON:-$(command -v python3)}"
if ! "$sim_python" -c 'import mujoco, glfw, numpy' 2>/dev/null; then
    sim_python="$HOME/miniconda3/envs/Tuna/bin/python3"
fi
"$sim_python" -c 'import mujoco, glfw, numpy' || { echo 'Set MUJOCO_PYTHON to a Python with mujoco, glfw, numpy.' >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
source build/frontend/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="${LIXVO_SIM_DOMAIN:-117}"
export PYTHONUNBUFFERED=1
mkdir -p build/drive
exec 9>"build/drive/session-${ROS_DOMAIN_ID}.lock"
flock -n 9 || { echo 'A simulation already owns this domain. Close its MuJoCo window first.' >&2; exit 1; }
exec "$sim_python" tools/drive/drive.py "$@"

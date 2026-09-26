#!/usr/bin/env bash
# Use the same Python interpreter for Arena and the Python bridge node.
set -eo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
arena_workspace="${ARENA_WORKSPACE:-/home/zlz/bf_ctrl}"
mpc_workspace="${MPC_WORKSPACE:-/home/zlz/avoid-mpc-ws}"
ros_python_env="${ROS_PYTHON_ENV:-/home/zlz/ros2_venv}"

source /opt/ros/jazzy/setup.bash
source "$arena_workspace/install/setup.bash"
source "$mpc_workspace/install/setup.bash"
source "$ros_python_env/bin/activate"
exec python3 "$repo_dir/tools/run_isaac_arena.py" \
    --workspace "$mpc_workspace" "$@"

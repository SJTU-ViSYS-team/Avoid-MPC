#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONPATH="/home/zlz/DiffLab:/home/zlz/DiffLab/extensions/diff.lab:/home/zlz/DiffLab/extensions/diff.lab_assets:/home/zlz/DiffLab/extensions/diff.lab_tasks${PYTHONPATH:+:$PYTHONPATH}"
exec /home/zlz/miniconda3/envs/env_isaaclab/bin/python "$script_dir/isaac_obstacle_sim.py" "$@"

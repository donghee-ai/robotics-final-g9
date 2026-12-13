#!/usr/bin/env bash
# Run a script with the Isaac Sim python: ROS 2 env + conda env, without ~/.local user packages leaking in
source "$(dirname "$(readlink -f "$0")")/env.sh"
source ~/miniconda3/etc/profile.d/conda.sh
conda activate robotics_final
export PYTHONNOUSERSITE=1
exec python "$@"

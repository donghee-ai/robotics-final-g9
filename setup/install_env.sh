#!/usr/bin/env bash
# Isaac Sim 4.5.0 (pip) in a fresh conda env. Python 3.10 matches ROS 2 Humble.
set -euo pipefail
source ~/miniconda3/etc/profile.d/conda.sh
# conda-forge only: avoids the non-interactive Anaconda channel ToS prompt
conda env list | grep -q "^robotics_final " || conda create -y -n robotics_final -c conda-forge --override-channels python=3.10
conda activate robotics_final
pip install --upgrade pip
pip install "isaacsim[all,extscache]==4.5.0" --extra-index-url https://pypi.nvidia.com
pip install requests  # isaacsim.asset.browser imports it but the wheel does not declare it
python -c "import isaacsim, importlib.metadata as m; print(\"isaacsim\", m.version(\"isaacsim\"))"
pip install mss imageio-ffmpeg imageio pillow  # screen capture / video for docs

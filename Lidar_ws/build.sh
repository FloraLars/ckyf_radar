#!/usr/bin/env bash
set -euo pipefail

# ament/colcon 解析 package.xml 需要系统 Python 上的 catkin_pkg。
# 不退出 conda：只把本次构建用的解释器指到 /usr/bin/python3。
export PATH="/usr/bin:${PATH}"
export Python3_EXECUTABLE="/usr/bin/python3"
export PYTHON_EXECUTABLE="/usr/bin/python3"

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "${ROOT}/build.sh" lidar \
    -DPython3_EXECUTABLE=/usr/bin/python3 \
    -DPYTHON_EXECUTABLE=/usr/bin/python3 \
    "$@"

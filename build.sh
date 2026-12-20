#!/usr/bin/env bash
# 日常编译入口。根目录 build/、install/、log/ 内按工作空间分目录。
#
#   ./build.sh                 编 Driver + Camera + Lidar
#   ./build.sh driver          只编 Driver_ws
#   ./build.sh camera          先 source Driver，再编 Camera_ws
#   ./build.sh lidar           只编 Lidar_ws（不带 Camera overlay）
#   ./build.sh camera --packages-select hik_camera
#   ./build.sh --clean         删掉 build/ 和各 ws 里旧的 build/，再全量编
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_ROOT="${ROOT}/build"
INSTALL_ROOT="${ROOT}/install"
LOG_ROOT="${ROOT}/log"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

usage() {
  sed -n '2,9p' "$0" | sed 's/^# \?//'
}

ws_dir() {
  case "$1" in
    driver | Driver_ws) echo Driver_ws ;;
    camera | Camera_ws) echo Camera_ws ;;
    lidar | Lidar_ws) echo Lidar_ws ;;
    *) echo "" ;;
  esac
}

packages_in_src() {
  local src="$1"
  find "${src}/src" -name package.xml -print0 2>/dev/null \
    | xargs -0 grep -h '<name>' \
    | sed -E 's/.*<name>([^<]+)<\/name>.*/\1/' \
    | sort -u
}

selected_packages_from_args() {
  local -a out=()
  local take=0
  local arg
  for arg in "$@"; do
    if [[ "${arg}" == --packages-select || "${arg}" == --packages-up-to ]]; then
      take=1
      continue
    fi
    if [[ "${arg}" == --* ]]; then
      take=0
      continue
    fi
    if (( take )); then
      out+=("${arg}")
    fi
  done
  if ((${#out[@]} == 0)); then return 0; fi
  printf '%s\n' "${out[@]+"${out[@]}"}"
}

ws_has_selected_package() {
  local ws="$1"
  shift
  local -a selected=()
  mapfile -t selected < <(selected_packages_from_args "$@")
  if ((${#selected[@]} == 0)); then
    return 0
  fi
  local pkgs
  pkgs="$(packages_in_src "${ROOT}/${ws}")"
  local name
  for name in "${selected[@]}"; do
    if grep -qx "${name}" <<<"${pkgs}"; then
      return 0
    fi
  done
  return 1
}

source_ros() {
  if [[ ! -f "${ROS_SETUP}" ]]; then
    echo "ROS setup not found: ${ROS_SETUP}" >&2
    exit 1
  fi
  set +u
  # shellcheck disable=SC1090
  source "${ROS_SETUP}"
  set -u
}

source_install() {
  local setup="$1"
  if [[ ! -f "${setup}" ]]; then
    echo "missing ${setup} (compile that workspace first)" >&2
    exit 1
  fi
  set +u
  # shellcheck disable=SC1090
  source "${setup}"
  set -u
}

clean_builds() {
  echo "remove ${BUILD_ROOT}"
  rm -rf "${BUILD_ROOT}"
  local ws
  for ws in Driver_ws Camera_ws Lidar_ws; do
    if [[ -d "${ROOT}/${ws}/build" ]]; then
      echo "remove leftover ${ws}/build"
      rm -rf "${ROOT}/${ws}/build"
    fi
  done
}

build_ws() {
  local ws="$1"
  shift
  local src="${ROOT}/${ws}"
  if [[ ! -d "${src}/src" ]]; then
    echo "skip ${ws}: no src/"
    return 0
  fi
  if ! ws_has_selected_package "${ws}" "$@"; then
    echo "skip ${ws}: no matching --packages-select"
    return 0
  fi
  echo
  echo "== ${ws}"
  echo "   build-base ${BUILD_ROOT}/${ws}"
  mkdir -p "${BUILD_ROOT}/${ws}"
  (
    cd "${src}"
    colcon --log-base "${LOG_ROOT}/${ws}" build \
      --install-base "${INSTALL_ROOT}/${ws}" \
      --symlink-install \
      --build-base "${BUILD_ROOT}/${ws}" \
      --cmake-args -DCMAKE_BUILD_TYPE=RELEASE \
      "$@"
  )
}

CLEAN=0
TARGETS=()
COLCON_ARGS=()

while (($#)); do
  case "$1" in
    -h | --help)
      usage
      exit 0
      ;;
    --clean)
      CLEAN=1
      shift
      ;;
    driver | Driver_ws | camera | Camera_ws | lidar | Lidar_ws)
      TARGETS+=("$(ws_dir "$1")")
      shift
      ;;
    --)
      shift
      COLCON_ARGS+=("$@")
      break
      ;;
    *)
      COLCON_ARGS+=("$1")
      shift
      ;;
  esac
done

if ((${#TARGETS[@]} == 0)); then
  TARGETS=(Driver_ws Camera_ws Lidar_ws)
fi

if ((CLEAN)); then
  clean_builds
fi

source_ros

need() {
  local t
  for t in "${TARGETS[@]}"; do
    [[ "${t}" == "$1" ]] && return 0
  done
  return 1
}

if need Driver_ws; then
  build_ws Driver_ws "${COLCON_ARGS[@]+"${COLCON_ARGS[@]}"}"
fi

if need Camera_ws; then
  source_install "${INSTALL_ROOT}/Driver_ws/setup.bash"
  build_ws Camera_ws "${COLCON_ARGS[@]+"${COLCON_ARGS[@]}"}"
fi

if need Lidar_ws; then
  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH || true
  source_ros
  build_ws Lidar_ws "${COLCON_ARGS[@]+"${COLCON_ARGS[@]}"}"
fi

echo
echo "done. compile cache: ${BUILD_ROOT}/<workspace>"
echo "run:"
echo "  source ${INSTALL_ROOT}/Driver_ws/setup.bash"
echo "  source ${INSTALL_ROOT}/Camera_ws/setup.bash"
echo "  source ${INSTALL_ROOT}/Lidar_ws/setup.bash"

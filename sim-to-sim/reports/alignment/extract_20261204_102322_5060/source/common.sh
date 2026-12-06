#!/usr/bin/env bash
set -euo pipefail

PACKAGE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

find_isaac_sim_root() {
  local candidate
  local candidates=()

  if [[ -n "${ISAAC_SIM_ROOT:-}" ]]; then
    candidates+=("${ISAAC_SIM_ROOT}")
  fi

  candidates+=(
    "${HOME}/Downloads/isaac-sim-standalone-5.1.0-linux-x86_64"
    "${HOME}/Downloads/isaac-sim-standalone-5.1.0-linux-x86_64/isaac-sim"
    "${HOME}/isaac-sim-5.1"
    "${HOME}/isaac-sim"
    "/opt/isaac-sim-5.1"
    "/opt/isaac-sim"
  )

  for candidate in "${candidates[@]}"; do
    if [[ -x "${candidate}/python.sh" ]]; then
      cd -- "${candidate}"
      pwd
      return 0
    fi
  done

  cat >&2 <<'EOF'
Isaac Sim을 찾지 못했습니다.
Ubuntu에 Isaac Sim 5.1을 별도로 설치한 뒤 다음처럼 경로를 지정하세요.

  export ISAAC_SIM_ROOT=/absolute/path/to/isaac-sim-5.1
EOF
  return 2
}

ISAAC_SIM_ROOT="$(find_isaac_sim_root)"
export ISAAC_SIM_ROOT
export ROS_PACKAGE_PATH="${PACKAGE_ROOT}/assets${ROS_PACKAGE_PATH:+:${ROS_PACKAGE_PATH}}"

APP="${PACKAGE_ROOT}/app/a0509_control_app.py"
SCENE="${PACKAGE_ROOT}/assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda"
URDF="${PACKAGE_ROOT}/assets/a0509_urdf/urdf/a0509.urdf"
DESCRIPTOR="${PACKAGE_ROOT}/app/config/a0509_robot_descriptor.yaml"
RRT_CONFIG="${PACKAGE_ROOT}/app/config/a0509_rrt_config.yaml"
HOME_CONFIG="${PACKAGE_ROOT}/app/config/a0509_home_pose.json"

base_args=(
  --scene "${SCENE}"
  --urdf "${URDF}"
  --descriptor "${DESCRIPTOR}"
  --rrt-config "${RRT_CONFIG}"
  --home-config "${HOME_CONFIG}"
  --robot-prim "/World/a0509/base"
  --cube-prim "/World/Cube_7cm"
  --yellow-cube-prim "/World/Environment/Objects/YellowCube"
  --blue-cube-prim "/World/Environment/Objects/BlueCube"
  --primary-camera "/World/a0509/link_6/tool0/left_Camera"
  --secondary-camera "/World/a0509/link_6/tool0/right_Camera"
  --camera-width 1280
  --camera-height 720
  --camera-preview-hz 2
  --camera-preview-width 384
  --physics-hz 60
  --render-hz 30
  --motion-speed-scale 0.42817409318054506
  --grasp-dz-m 0.2644
)

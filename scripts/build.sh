#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# unilidar_l2 build — codegen + ROS2 package build.
set -euo pipefail

PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
CLEAN="${RBNX_BUILD_CLEAN:-}"
FLAGS=(--mcp)
[[ "$CLEAN" == "1" ]] && FLAGS+=(--clean)

echo "[unilidar_l2/build] rbnx codegen ${FLAGS[*]}"
rbnx codegen -p "$PKG" "${FLAGS[@]}"

ROS_PKG_SRC="$PKG/src/unilidar_sdk2/unitree_lidar_ros2/src/unitree_lidar_ros2"
if [ -d "$ROS_PKG_SRC" ] && command -v colcon >/dev/null 2>&1; then
  echo "[unilidar_l2/build] building unitree_lidar_ros2"
  BUILD_DIR="$(dirname "$ROS_PKG_SRC")/.."  # workspace = unitree_lidar_ros2/
  pushd "$BUILD_DIR" >/dev/null
  colcon build --merge-install --packages-select unitree_lidar_ros2
  popd >/dev/null
  echo "[unilidar_l2/build] ROS2 build done."
fi

echo "[unilidar_l2/build] done."

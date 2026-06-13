#!/bin/bash
# ============================================================================
# Build the Python-ctypes bridge shared library (libunilidar_bridge.so)
#
# Usage:  bash build_bridge.sh
#
# Prerequisites:
#   g++ with C++17 support
#   libunilidar_sdk2.a present under ../lib/$(uname -m)/
# ============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SDK_DIR="$(dirname "$SCRIPT_DIR")"          # unitree_lidar_sdk/
ARCH="$(uname -m)"
INCLUDE_DIR="${SDK_DIR}/include"
LIB_DIR="${SDK_DIR}/lib/${ARCH}"
OUTPUT="${SCRIPT_DIR}/libunilidar_bridge.so"

echo "=== unilidar_bridge build ==="
echo "  Architecture : ${ARCH}"
echo "  Include dir  : ${INCLUDE_DIR}"
echo "  Library dir  : ${LIB_DIR}"
echo "  Output       : ${OUTPUT}"

if [ ! -f "${LIB_DIR}/libunilidar_sdk2.a" ]; then
    echo "ERROR: libunilidar_sdk2.a not found at ${LIB_DIR}/libunilidar_sdk2.a"
    echo "  Available libs:"
    ls -la "${SDK_DIR}/lib/" 2>/dev/null || true
    exit 1
fi

g++ -std=c++17 -fPIC -shared -O3 \
    -I"${INCLUDE_DIR}" \
    -o "${OUTPUT}" \
    "${SCRIPT_DIR}/unilidar_bridge.cpp" \
    -L"${LIB_DIR}" -lunilidar_sdk2 \
    -lpthread

echo "=== Build successful ==="
echo "Output: ${OUTPUT}"
ls -lh "${OUTPUT}"

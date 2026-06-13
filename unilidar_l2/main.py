#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""unilidar_l2 — UniLidar L2 lidar primitive.

Owns ``robonix/primitive/lidar/*``.

Lifecycle:
    on_init     — spawn unitree_lidar_ros2_node → wait for PointCloud2
                  → declare lidar3d contract.
    on_shutdown — kill unitree_lidar_ros2_node subprocess.

Config (from manifest's ``config:`` block, delivered via Driver(CMD_INIT)):
    cloud_topic      default "/scanner/cloud"       (env UNILIDAR_CLOUD_TOPIC)
    lidar_ip         default "192.168.1.62"
    local_ip         default "192.168.1.102"
    lidar_port       default 6101
    local_port       default 6201
    serial_port      default "/dev/ttyACM0"
    baudrate         default 4000000
    cloud_frame      default "unilidar_lidar"
    imu_frame        default "unilidar_imu"
    sentinel_timeout_s default 15.0
"""
from __future__ import annotations

import logging
import os
import signal
import subprocess
from pathlib import Path

from robonix_api import Primitive, Ok, Err, Deferred

logging.basicConfig(
    level=os.environ.get("UNILIDAR_LOG_LEVEL", "INFO"),
    format="[unilidar] %(message)s",
)
log = logging.getLogger("unilidar")

unilidar = Primitive(id="unilidar_l2", namespace="robonix/primitive/lidar")

_pkg_root: Path = Path(__file__).resolve().parent.parent
_lidar_proc: subprocess.Popen | None = None


# ── unitree_lidar_ros2_node subprocess management ─────────────────────────
def _spawn_lidar(cfg: dict) -> None:
    """Spawn unitree_lidar_ros2_node with config from manifest."""
    global _lidar_proc
    env = dict(os.environ)
    # Pass config as env vars for the subprocess
    env["UNILIDAR_LIDAR_IP"] = str(cfg.get("lidar_ip", "192.168.1.62"))
    env["UNILIDAR_LOCAL_IP"] = str(cfg.get("local_ip", "192.168.1.102"))
    env["UNILIDAR_LIDAR_PORT"] = str(cfg.get("lidar_port", "6101"))
    env["UNILIDAR_LOCAL_PORT"] = str(cfg.get("local_port", "6201"))
    env["UNILIDAR_SERIAL_PORT"] = str(cfg.get("serial_port", "/dev/ttyACM0"))
    env["UNILIDAR_BAUDRATE"] = str(cfg.get("baudrate", "4000000"))
    env["UNILIDAR_CLOUD_TOPIC"] = str(cfg.get("cloud_topic", "/scanner/cloud"))
    env["UNILIDAR_CLOUD_FRAME"] = str(cfg.get("cloud_frame", "unilidar_lidar"))
    env["UNILIDAR_IMU_FRAME"] = str(cfg.get("imu_frame", "unilidar_imu"))

    log_path = _pkg_root / "rbnx-build" / "data" / "unilidar.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_fh = open(log_path, "ab", buffering=0)
    log.info("spawning unitree_lidar_ros2_node → %s", log_path)
    _lidar_proc = subprocess.Popen(
        ["ros2", "launch", "unitree_lidar_ros2", "launch.py"],
        env=env,
        stdout=log_fh, stderr=log_fh,
        start_new_session=True,
    )


def _kill_lidar() -> None:
    """Kill the lidar subprocess group (SIGTERM → SIGKILL fallback)."""
    p = _lidar_proc
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(p.pid), signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        p.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass


# ── lifecycle handlers ─────────────────────────────────────────────────────
@unilidar.on_init
def init(cfg):
    """INACTIVE: spawn lidar node, wait for PointCloud2, declare lidar3d."""
    cloud_topic = (
        cfg.get("cloud_topic")
        or os.environ.get("UNILIDAR_CLOUD_TOPIC", "/scanner/cloud")
    )
    sentinel_timeout = float(cfg.get("sentinel_timeout_s", 15.0))

    # 1. Spawn the C++ lidar ROS2 node
    try:
        _spawn_lidar(cfg)
    except Exception as e:
        return Err(f"spawn unitree_lidar_ros2_node failed: {e}")

    # 2. Wait for the point cloud topic to appear
    if not unilidar.wait_for_topic(cloud_topic, "sensor_msgs/PointCloud2", sentinel_timeout):
        _kill_lidar()
        return Deferred(
            f"lidar cloud topic {cloud_topic} not available within {sentinel_timeout:.0f}s"
        )

    unilidar.declare_ros2_topic(
        "robonix/primitive/lidar/lidar3d",
        cloud_topic,
        qos="best_effort",
        description="UniLidar L2 3D point cloud",
    )
    return Ok()


@unilidar.on_shutdown
def shutdown():
    """Clean up lidar subprocess on primitive shutdown."""
    _kill_lidar()
    return Ok()


if __name__ == "__main__":
    unilidar.run()

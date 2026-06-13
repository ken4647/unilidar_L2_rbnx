#!/usr/bin/env python3
"""
Example: Start / Stop LiDAR Rotation via Python (UDP / network mode).

This demonstrates the core feature of controlling the lidar motor rotation
from Python using the ctypes bridge over UDP.

Usage:
    python3 example_lidar_rotation.py
    python3 example_lidar_rotation.py --lidar-ip 192.168.1.62 --local-ip 192.168.1.2
"""

import argparse
import sys
import time

from unilidar_lidar import UnilidarLidar


def main():
    parser = argparse.ArgumentParser(
        description="Start/stop Unitree LiDAR rotation from Python (UDP)"
    )
    parser.add_argument("--lidar-ip", default="192.168.1.62",
                        help="LiDAR IP address")
    parser.add_argument("--lidar-port", type=int, default=6101,
                        help="LiDAR UDP port")
    parser.add_argument("--local-ip", default="192.168.1.102",
                        help="Local machine IP address")
    parser.add_argument("--local-port", type=int, default=6201,
                        help="Local UDP port")
    args = parser.parse_args()

    print("=" * 60)
    print("  Unitree LiDAR — Rotation Control Example (UDP)")
    print("=" * 60)

    # 1. Create reader
    print("\n[1] Creating UnitreeLidarReader ...")
    lidar = UnilidarLidar()

    # 2. Initialise UDP
    print(f"[2] Connecting via UDP ...")
    print(f"     LiDAR  -> {args.lidar_ip}:{args.lidar_port}")
    print(f"     Local  -> {args.local_ip}:{args.local_port}")
    ret = lidar.initialize_udp(
        lidar_ip=args.lidar_ip,
        lidar_port=args.lidar_port,
        local_ip=args.local_ip,
        local_port=args.local_port,
    )
    if ret != 0:
        print("ERROR: Failed to initialise UDP connection. Check IP & network.")
        sys.exit(1)
    print("     UDP connection established successfully.")

    # 3. Start rotation
    print("\n[3] Starting lidar rotation ...")
    lidar.start_rotation()
    time.sleep(2)
    print("     Rotation started (motor should be spinning).")

    # 4. Read version info (optional, needs data coming in)
    print("\n[4] Fetching version info (parse a few packets first) ...")
    for _ in range(50):
        lidar.run_parse()
    fw = lidar.get_firmware_version()
    hw = lidar.get_hardware_version()
    sdk = lidar.get_sdk_version()
    print(f"     Firmware : {fw or 'not received yet'}")
    print(f"     Hardware : {hw or 'not received yet'}")
    print(f"     SDK      : {sdk}")

    # 5. Stop rotation
    print("\n[5] Stopping lidar rotation ...")
    lidar.stop_rotation()
    time.sleep(1)
    print("     Rotation stopped.")

    # 6. Start again to test
    print("\n[6] Re-starting lidar rotation ...")
    lidar.start_rotation()
    time.sleep(2)
    print("     Rotation resumed.")

    # 7. Cleanup
    print("\n[7] Closing ...")

if __name__ == "__main__":
    main()

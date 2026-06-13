#!/usr/bin/env python3
"""
Example: Read Point Cloud & IMU Data from Unitree LiDAR via Python (UDP mode).

Continuously parses incoming data and prints a summary of each point cloud
and IMU message.

Usage:
    python3 example_lidar_read.py
    python3 example_lidar_read.py --lidar-ip 192.168.1.62 --count 20
"""

import argparse
import sys
import time

from unilidar_lidar import UnilidarLidar, PacketType


def main():
    parser = argparse.ArgumentParser(
        description="Read Unitree LiDAR point cloud data from Python (UDP)"
    )
    parser.add_argument("--lidar-ip", default="192.168.1.62",
                        help="LiDAR IP address")
    parser.add_argument("--lidar-port", type=int, default=6101,
                        help="LiDAR UDP port")
    parser.add_argument("--local-ip", default="192.168.1.2",
                        help="Local machine IP address")
    parser.add_argument("--local-port", type=int, default=6201,
                        help="Local UDP port")
    parser.add_argument("--count", type=int, default=10,
                        help="Number of point cloud messages to print before exit")
    args = parser.parse_args()

    print("=" * 60)
    print("  Unitree LiDAR — Point Cloud Reading Example (UDP)")
    print("=" * 60)

    lidar = UnilidarLidar()

    print(f"[1] Connecting via UDP to {args.lidar_ip}:{args.lidar_port} ...")
    if lidar.initialize_udp(
        lidar_ip=args.lidar_ip,
        lidar_port=args.lidar_port,
        local_ip=args.local_ip,
        local_port=args.local_port,
    ) != 0:
        print("ERROR: Failed to initialise UDP. Check network settings.")
        sys.exit(1)

    print("[2] Starting rotation ...")
    lidar.start_rotation()
    time.sleep(1)

    print(f"[3] Reading up to {args.count} point cloud & IMU messages ...\n")

    cloud_count = 0
    imu_count = 0

    try:
        while cloud_count < args.count:
            pkt_type = lidar.run_parse()

            if pkt_type == PacketType.POINT_DATA:
                cloud = lidar.get_point_cloud()
                if cloud:
                    cloud_count += 1
                    pts = cloud["points"]
                    print(f"--- PointCloud #{cloud_count} ---")
                    print(f"    stamp={cloud['stamp']:.6f}, id={cloud['id']}, "
                          f"ringNum={cloud['ring_num']}, nPoints={len(pts)}")
                    if pts:
                        print(f"    first point: x={pts[0]['x']:.3f} "
                              f"y={pts[0]['y']:.3f} z={pts[0]['z']:.3f} "
                              f"intensity={pts[0]['intensity']:.0f}")

            elif pkt_type == PacketType.IMU_DATA:
                imu = lidar.get_imu_data()
                if imu:
                    imu_count += 1
                    print(f"--- IMU #{imu_count} ---")
                    print(f"    seq={imu['seq']}, "
                          f"stamp={imu['stamp_sec']}.{imu['stamp_nsec']:09d}")
                    print(f"    quaternion={imu['quaternion']}")
                    print(f"    angular_velocity={imu['angular_velocity']}")
                    print(f"    linear_acceleration={imu['linear_acceleration']}")

            elif pkt_type == PacketType.USER_CMD:
                pass   # ignore ack packets
            elif pkt_type == PacketType.VERSION:
                pass   # version info, handled elsewhere

    except KeyboardInterrupt:
        print("\nInterrupted by user.")

    print(f"\n[4] Summary: {cloud_count} clouds, {imu_count} IMU messages received.")
    print("[5] Stopping rotation & closing ...")
    lidar.stop_rotation()
    lidar.close()
    print("    Done.\n")


if __name__ == "__main__":
    main()

"""
Python ctypes wrapper for Unitree LiDAR SDK (libunilidar_sdk2.a).

Usage:
    from unilidar_lidar import UnilidarLidar

    lidar = UnilidarLidar()
    lidar.initialize_serial(port="/dev/ttyACM0")
    lidar.start_rotation()
    # ... read data ...
    lidar.stop_rotation()
    lidar.close()
"""

import ctypes
import os
import time
from ctypes import (
    Structure, POINTER, c_void_p, c_char_p, c_int, c_uint32, c_uint16,
    c_uint8, c_float, c_double, c_size_t, c_bool, byref, cast,
)


# ---------------------------------------------------------------------------
# Locate & load the shared library
# ---------------------------------------------------------------------------

def _find_library():
    """Find libunilidar_bridge.so next to this file."""
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        os.path.join(here, "libunilidar_bridge.so"),
        os.path.join(here, "..", "examples", "libunilidar_bridge.so"),
    ]
    for p in candidates:
        if os.path.isfile(p):
            return p
    raise FileNotFoundError(
        "libunilidar_bridge.so not found. Run 'bash build_bridge.sh' first.\n"
        f"Searched: {candidates}"
    )


_lib = ctypes.CDLL(_find_library())


# ---------------------------------------------------------------------------
# C structure definitions (must match unilidar_bridge.h)
# ---------------------------------------------------------------------------

class BridgePoint(Structure):
    _fields_ = [
        ("x",         c_float),
        ("y",         c_float),
        ("z",         c_float),
        ("intensity", c_float),
        ("time",      c_float),
        ("ring",      c_uint32),
    ]


BRIDGE_MAX_POINTS = 300


class BridgePointCloud(Structure):
    _fields_ = [
        ("stamp",      c_double),
        ("id",         c_uint32),
        ("ringNum",    c_uint32),
        ("pointCount", c_uint32),
        ("points",     BridgePoint * BRIDGE_MAX_POINTS),
    ]


class BridgeImuData(Structure):
    _fields_ = [
        ("seq",                c_uint32),
        ("stamp_sec",          c_uint32),
        ("stamp_nsec",         c_uint32),
        ("quaternion",         c_float * 4),
        ("angular_velocity",   c_float * 3),
        ("linear_acceleration", c_float * 3),
    ]


class BridgeUserCtrlCmd(Structure):
    _fields_ = [
        ("cmd_type",  c_uint32),
        ("cmd_value", c_uint32),
    ]


class BridgeIpAddressConfig(Structure):
    _fields_ = [
        ("lidar_ip",    c_uint8 * 4),
        ("user_ip",     c_uint8 * 4),
        ("gateway",     c_uint8 * 4),
        ("subnet_mask", c_uint8 * 4),
        ("lidar_port",  c_uint16),
        ("user_port",   c_uint16),
    ]


# ---------------------------------------------------------------------------
# Function signatures
# ---------------------------------------------------------------------------

# Lifecycle
_lib.bridge_create.restype  = c_void_p
_lib.bridge_destroy.argtypes = [c_void_p]

# Initialisation
_lib.bridge_initializeSerial.argtypes = [
    c_void_p, c_char_p, c_uint32, c_uint16, c_int, c_float, c_float,
]
_lib.bridge_initializeSerial.restype = c_int

_lib.bridge_initializeUDP.argtypes = [
    c_void_p, c_uint16, c_char_p, c_uint16, c_char_p,
    c_uint16, c_int, c_float, c_float,
]
_lib.bridge_initializeUDP.restype = c_int

# Close
_lib.bridge_closeSerial.argtypes = [c_void_p]
_lib.bridge_closeSerial.restype  = c_int
_lib.bridge_closeUDP.argtypes    = [c_void_p]
_lib.bridge_closeUDP.restype     = c_int

# Core
_lib.bridge_runParse.argtypes    = [c_void_p]
_lib.bridge_runParse.restype     = c_int
_lib.bridge_clearBuffer.argtypes = [c_void_p]

# Rotation
_lib.bridge_stopLidarRotation.argtypes  = [c_void_p]
_lib.bridge_startLidarRotation.argtypes = [c_void_p]

# Data
_lib.bridge_getPointCloud.argtypes = [c_void_p, POINTER(BridgePointCloud)]
_lib.bridge_getPointCloud.restype  = c_int
_lib.bridge_getImuData.argtypes    = [c_void_p, POINTER(BridgeImuData)]
_lib.bridge_getImuData.restype     = c_int

# Version
_lib.bridge_getVersionOfSDK.argtypes            = [c_void_p]
_lib.bridge_getVersionOfSDK.restype             = c_char_p
_lib.bridge_getVersionOfLidarFirmware.argtypes  = [c_void_p, c_char_p, c_int]
_lib.bridge_getVersionOfLidarFirmware.restype   = c_int
_lib.bridge_getVersionOfLidarHardware.argtypes  = [c_void_p, c_char_p, c_int]
_lib.bridge_getVersionOfLidarHardware.restype   = c_int

# Misc
_lib.bridge_getTimeDelay.argtypes         = [c_void_p, POINTER(c_double)]
_lib.bridge_getTimeDelay.restype          = c_int
_lib.bridge_getDirtyPercentage.argtypes   = [c_void_p, POINTER(c_float)]
_lib.bridge_getDirtyPercentage.restype    = c_int
_lib.bridge_setLidarWorkMode.argtypes     = [c_void_p, c_uint32]
_lib.bridge_resetLidar.argtypes           = [c_void_p]
_lib.bridge_syncLidarTimeStamp.argtypes   = [c_void_p]
_lib.bridge_sendUserCtrlCmd.argtypes      = [c_void_p, BridgeUserCtrlCmd]
_lib.bridge_setLidarIpAddressConfig.argtypes = [c_void_p, BridgeIpAddressConfig]
_lib.bridge_getBufferCachedSize.argtypes  = [c_void_p]
_lib.bridge_getBufferCachedSize.restype   = c_size_t
_lib.bridge_getBufferReadSize.argtypes    = [c_void_p]
_lib.bridge_getBufferReadSize.restype     = c_size_t


# ---------------------------------------------------------------------------
# Packet type constants
# ---------------------------------------------------------------------------

class PacketType:
    """Values returned by runParse()."""
    NONE          = 0
    USER_CMD      = 100
    ACK_DATA      = 101
    POINT_DATA    = 102
    POINT_2D_DATA = 103
    IMU_DATA      = 104
    VERSION       = 105


# ---------------------------------------------------------------------------
# User-friendly Python wrapper
# ---------------------------------------------------------------------------

class UnilidarLidar:
    """High-level Python wrapper for the Unitree LiDAR SDK."""

    def __init__(self):
        self._handle = _lib.bridge_create()
        if not self._handle:
            raise RuntimeError("Failed to create UnitreeLidarReader instance")

    def __del__(self):
        self.close()

    # ----- Initialisation ---------------------------------------------------

    def initialize_serial(
        self,
        port: str = "/dev/ttyACM0",
        baudrate: int = 4000000,
        cloud_scan_num: int = 18,
        use_system_timestamp: bool = True,
        range_min: float = 0.0,
        range_max: float = 100.0,
    ) -> int:
        """Open the serial port and initialise the lidar.

        Returns 0 on success, -1 on failure.
        """
        return _lib.bridge_initializeSerial(
            self._handle,
            port.encode("utf-8"),
            baudrate,
            cloud_scan_num,
            1 if use_system_timestamp else 0,
            range_min,
            range_max,
        )

    def initialize_udp(
        self,
        lidar_port: int = 6101,
        lidar_ip: str = "192.168.1.62",
        local_port: int = 6201,
        local_ip: str = "192.168.1.2",
        cloud_scan_num: int = 18,
        use_system_timestamp: bool = True,
        range_min: float = 0.0,
        range_max: float = 100.0,
    ) -> int:
        """Open a UDP connection and initialise the lidar.

        Returns 0 on success, -1 on failure.
        """
        return _lib.bridge_initializeUDP(
            self._handle,
            lidar_port,
            lidar_ip.encode("utf-8"),
            local_port,
            local_ip.encode("utf-8"),
            cloud_scan_num,
            1 if use_system_timestamp else 0,
            range_min,
            range_max,
        )

    # ----- Lifecycle --------------------------------------------------------

    def close(self):
        """Close all connections and release resources."""
        if self._handle:
            _lib.bridge_closeSerial(self._handle)
            _lib.bridge_closeUDP(self._handle)
            _lib.bridge_destroy(self._handle)
            self._handle = None

    # ----- Core -------------------------------------------------------------

    def run_parse(self) -> int:
        """Parse one message from the buffer.

        Returns a PacketType value (0 = no data).
        """
        return _lib.bridge_runParse(self._handle)

    def clear_buffer(self):
        """Clear the internal receive buffer."""
        _lib.bridge_clearBuffer(self._handle)

    # ----- Rotation control (the primary feature requested) -----------------

    def stop_rotation(self):
        """Stop the lidar motor rotation."""
        _lib.bridge_stopLidarRotation(self._handle)

    def start_rotation(self):
        """Start the lidar motor rotation."""
        _lib.bridge_startLidarRotation(self._handle)

    # ----- Data access ------------------------------------------------------

    def get_point_cloud(self):
        """Return the latest point cloud as a dict, or None if not ready."""
        cloud = BridgePointCloud()
        if _lib.bridge_getPointCloud(self._handle, byref(cloud)):
            return {
                "stamp": cloud.stamp,
                "id": cloud.id,
                "ring_num": cloud.ringNum,
                "points": [
                    {
                        "x": cloud.points[i].x,
                        "y": cloud.points[i].y,
                        "z": cloud.points[i].z,
                        "intensity": cloud.points[i].intensity,
                        "time": cloud.points[i].time,
                        "ring": cloud.points[i].ring,
                    }
                    for i in range(cloud.pointCount)
                ],
            }
        return None

    def get_imu_data(self):
        """Return the latest IMU data as a dict, or None if not ready."""
        imu = BridgeImuData()
        if _lib.bridge_getImuData(self._handle, byref(imu)):
            return {
                "seq": imu.seq,
                "stamp_sec": imu.stamp_sec,
                "stamp_nsec": imu.stamp_nsec,
                "quaternion": list(imu.quaternion),
                "angular_velocity": list(imu.angular_velocity),
                "linear_acceleration": list(imu.linear_acceleration),
            }
        return None

    # ----- Version ----------------------------------------------------------

    def get_sdk_version(self) -> str:
        """Return the SDK version string."""
        return _lib.bridge_getVersionOfSDK(self._handle).decode("utf-8")

    def get_firmware_version(self) -> str | None:
        """Return the lidar firmware version, or None if not received yet."""
        buf = ctypes.create_string_buffer(64)
        if _lib.bridge_getVersionOfLidarFirmware(self._handle, buf, 64):
            return buf.value.decode("utf-8")
        return None

    def get_hardware_version(self) -> str | None:
        """Return the lidar hardware version, or None if not received yet."""
        buf = ctypes.create_string_buffer(64)
        if _lib.bridge_getVersionOfLidarHardware(self._handle, buf, 64):
            return buf.value.decode("utf-8")
        return None

    # ----- Misc -------------------------------------------------------------

    def get_time_delay(self) -> float | None:
        """Return one-way data transmission delay in seconds."""
        delay = c_double()
        if _lib.bridge_getTimeDelay(self._handle, byref(delay)):
            return delay.value
        return None

    def get_dirty_percentage(self) -> float | None:
        """Return the percentage of removed dirty points."""
        pct = c_float()
        if _lib.bridge_getDirtyPercentage(self._handle, byref(pct)):
            return pct.value
        return None

    def set_work_mode(self, mode: int):
        """Set the lidar work mode."""
        _lib.bridge_setLidarWorkMode(self._handle, mode)

    def reset(self):
        """Reset the lidar."""
        _lib.bridge_resetLidar(self._handle)

    def sync_timestamp(self):
        """Sync the lidar timestamp with the system clock."""
        _lib.bridge_syncLidarTimeStamp(self._handle)

    def send_user_cmd(self, cmd_type: int, cmd_value: int = 0):
        """Send a raw user control command to the lidar."""
        cmd = BridgeUserCtrlCmd(cmd_type, cmd_value)
        _lib.bridge_sendUserCtrlCmd(self._handle, cmd)

    def set_ip_config(
        self,
        lidar_ip: str,
        user_ip: str,
        gateway: str = "192.168.1.1",
        subnet_mask: str = "255.255.255.0",
        lidar_port: int = 6101,
        user_port: int = 6201,
    ):
        """Configure the lidar IP address settings."""
        def _ip_to_bytes(ip: str) -> "ctypes.Array":
            parts = [int(x) for x in ip.split(".")]
            return (c_uint8 * 4)(*parts)

        cfg = BridgeIpAddressConfig()
        cfg.lidar_ip    = _ip_to_bytes(lidar_ip)
        cfg.user_ip     = _ip_to_bytes(user_ip)
        cfg.gateway     = _ip_to_bytes(gateway)
        cfg.subnet_mask = _ip_to_bytes(subnet_mask)
        cfg.lidar_port  = lidar_port
        cfg.user_port   = user_port
        _lib.bridge_setLidarIpAddressConfig(self._handle, cfg)

    @property
    def buffer_cached_size(self) -> int:
        return _lib.bridge_getBufferCachedSize(self._handle)

    @property
    def buffer_read_size(self) -> int:
        return _lib.bridge_getBufferReadSize(self._handle)

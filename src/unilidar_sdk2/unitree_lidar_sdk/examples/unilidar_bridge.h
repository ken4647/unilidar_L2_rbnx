/**********************************************************************
 Copyright (c) 2020-2024, Unitree Robotics.Co.Ltd. All rights reserved.

 Python ctypes bridge — C-compatible wrapper for libunilidar_sdk2.a
***********************************************************************/

#ifndef UNILIDAR_BRIDGE_H
#define UNILIDAR_BRIDGE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

/* ------------------------------------------------------------------ */
/*  Packet type constants (mirrors unitree_lidar_protocol.h)           */
/* ------------------------------------------------------------------ */
#define BRIDGE_LIDAR_USER_CMD_PACKET_TYPE      100
#define BRIDGE_LIDAR_ACK_DATA_PACKET_TYPE      101
#define BRIDGE_LIDAR_POINT_DATA_PACKET_TYPE    102
#define BRIDGE_LIDAR_2D_POINT_DATA_PACKET_TYPE 103
#define BRIDGE_LIDAR_IMU_DATA_PACKET_TYPE      104
#define BRIDGE_LIDAR_VERSION_PACKET_TYPE       105

/* Max points per cloud (matches SDK max) */
#define BRIDGE_MAX_POINTS  300

/* ------------------------------------------------------------------ */
/*  C-compatible data types                                            */
/* ------------------------------------------------------------------ */

typedef struct {
    float x;
    float y;
    float z;
    float intensity;
    float time;          /* relative time within scan (seconds) */
    uint32_t ring;
} BridgePoint;

typedef struct {
    double   stamp;       /* cloud start timestamp (seconds) */
    uint32_t id;          /* sequence id */
    uint32_t ringNum;     /* number of rings */
    uint32_t pointCount;  /* number of valid points */
    BridgePoint points[BRIDGE_MAX_POINTS];
} BridgePointCloud;

typedef struct {
    uint32_t seq;
    uint32_t stamp_sec;
    uint32_t stamp_nsec;
    float    quaternion[4];
    float    angular_velocity[3];
    float    linear_acceleration[3];
} BridgeImuData;

typedef struct {
    uint32_t cmd_type;
    uint32_t cmd_value;
} BridgeUserCtrlCmd;

typedef struct {
    uint8_t  lidar_ip[4];
    uint8_t  user_ip[4];
    uint8_t  gateway[4];
    uint8_t  subnet_mask[4];
    uint16_t lidar_port;
    uint16_t user_port;
} BridgeIpAddressConfig;

/* ------------------------------------------------------------------ */
/*  Lifecycle                                                          */
/* ------------------------------------------------------------------ */

/** Create a new UnitreeLidarReader instance.
 *  Returns an opaque handle (void*) or NULL on failure. */
void* bridge_create();

/** Destroy a reader and free all resources. */
void  bridge_destroy(void* handle);

/* ------------------------------------------------------------------ */
/*  Initialisation                                                     */
/* ------------------------------------------------------------------ */

/** Return 0 on success, -1 on failure. */
int bridge_initializeSerial(
    void*      handle,
    const char* port,            /* e.g. "/dev/ttyACM0" */
    uint32_t    baudrate,        /* e.g. 4000000 */
    uint16_t    cloud_scan_num,  /* e.g. 18 */
    int         use_system_timestamp,  /* 0 or 1 */
    float       range_min,
    float       range_max);

/** Return 0 on success, -1 on failure. */
int bridge_initializeUDP(
    void*       handle,
    uint16_t    lidar_port,
    const char* lidar_ip,
    uint16_t    local_port,
    const char* local_ip,
    uint16_t    cloud_scan_num,
    int         use_system_timestamp,
    float       range_min,
    float       range_max);

/* ------------------------------------------------------------------ */
/*  Close                                                              */
/* ------------------------------------------------------------------ */

/** Return 1 on success, 0 on failure. */
int bridge_closeSerial(void* handle);
int bridge_closeUDP(void* handle);

/* ------------------------------------------------------------------ */
/*  Core loop                                                          */
/* ------------------------------------------------------------------ */

/** Parse one message from the buffer.
 *  Returns packet type id (see BRIDGE_LIDAR_* above), or 0 if no data. */
int bridge_runParse(void* handle);

/** Clear the internal buffer. */
void bridge_clearBuffer(void* handle);

/* ------------------------------------------------------------------ */
/*  Rotation control                                                   */
/* ------------------------------------------------------------------ */

void bridge_stopLidarRotation(void* handle);
void bridge_startLidarRotation(void* handle);

/* ------------------------------------------------------------------ */
/*  Data access                                                        */
/* ------------------------------------------------------------------ */

/** Fill cloud with the latest point cloud data. Returns 1 if valid. */
int bridge_getPointCloud(void* handle, BridgePointCloud* cloud);

/** Fill imu with the latest IMU data. Returns 1 if valid. */
int bridge_getImuData(void* handle, BridgeImuData* imu);

/* ------------------------------------------------------------------ */
/*  Version                                                            */
/* ------------------------------------------------------------------ */

const char* bridge_getVersionOfSDK(void* handle);
int         bridge_getVersionOfLidarFirmware(void* handle, char* buf, int bufsize);
int         bridge_getVersionOfLidarHardware(void* handle, char* buf, int bufsize);

/* ------------------------------------------------------------------ */
/*  Misc                                                               */
/* ------------------------------------------------------------------ */

int  bridge_getTimeDelay(void* handle, double* delay);
int  bridge_getDirtyPercentage(void* handle, float* pct);
void bridge_setLidarWorkMode(void* handle, uint32_t mode);
void bridge_resetLidar(void* handle);
void bridge_syncLidarTimeStamp(void* handle);
void bridge_sendUserCtrlCmd(void* handle, BridgeUserCtrlCmd cmd);
void bridge_setLidarIpAddressConfig(void* handle, BridgeIpAddressConfig cfg);

size_t bridge_getBufferCachedSize(void* handle);
size_t bridge_getBufferReadSize(void* handle);

#ifdef __cplusplus
}
#endif

#endif /* UNILIDAR_BRIDGE_H */

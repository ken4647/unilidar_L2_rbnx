/**********************************************************************
 Copyright (c) 2020-2024, Unitree Robotics.Co.Ltd. All rights reserved.

 Python ctypes bridge — C++ implementation wrapping libunilidar_sdk2.a
***********************************************************************/

#include "unilidar_bridge.h"
#include "unitree_lidar_sdk.h"

#include <cstring>
#include <string>

using namespace unilidar_sdk2;

/* ================================================================== */
/*  Lifecycle                                                          */
/* ================================================================== */

void* bridge_create()
{
    UnitreeLidarReader* reader = createUnitreeLidarReader();
    return static_cast<void*>(reader);
}

void bridge_destroy(void* handle)
{
    if (handle) {
        delete static_cast<UnitreeLidarReader*>(handle);
    }
}

/* ================================================================== */
/*  Initialisation                                                     */
/* ================================================================== */

int bridge_initializeSerial(
    void*       handle,
    const char* port,
    uint32_t    baudrate,
    uint16_t    cloud_scan_num,
    int         use_system_timestamp,
    float       range_min,
    float       range_max)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (!reader) return -1;
    return reader->initializeSerial(
        std::string(port ? port : "/dev/ttyACM0"),
        baudrate,
        cloud_scan_num,
        use_system_timestamp != 0,
        range_min,
        range_max);
}

int bridge_initializeUDP(
    void*       handle,
    uint16_t    lidar_port,
    const char* lidar_ip,
    uint16_t    local_port,
    const char* local_ip,
    uint16_t    cloud_scan_num,
    int         use_system_timestamp,
    float       range_min,
    float       range_max)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (!reader) return -1;
    return reader->initializeUDP(
        lidar_port,
        std::string(lidar_ip ? lidar_ip : "192.168.1.62"),
        local_port,
        std::string(local_ip ? local_ip : "192.168.1.2"),
        cloud_scan_num,
        use_system_timestamp != 0,
        range_min,
        range_max);
}

/* ================================================================== */
/*  Close                                                              */
/* ================================================================== */

int bridge_closeSerial(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    return reader ? (reader->closeSerial() ? 1 : 0) : 0;
}

int bridge_closeUDP(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    return reader ? (reader->closeUDP() ? 1 : 0) : 0;
}

/* ================================================================== */
/*  Core loop                                                          */
/* ================================================================== */

int bridge_runParse(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    return reader ? reader->runParse() : 0;
}

void bridge_clearBuffer(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (reader) reader->clearBuffer();
}

/* ================================================================== */
/*  Rotation control                                                   */
/* ================================================================== */

void bridge_stopLidarRotation(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (reader) reader->stopLidarRotation();
}

void bridge_startLidarRotation(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (reader) reader->startLidarRotation();
}

/* ================================================================== */
/*  Data access                                                        */
/* ================================================================== */

int bridge_getPointCloud(void* handle, BridgePointCloud* cloud)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (!reader || !cloud) return 0;

    PointCloudUnitree nativeCloud;
    if (!reader->getPointCloud(nativeCloud)) return 0;

    cloud->stamp  = nativeCloud.stamp;
    cloud->id     = nativeCloud.id;
    cloud->ringNum = nativeCloud.ringNum;

    uint32_t n = static_cast<uint32_t>(nativeCloud.points.size());
    if (n > BRIDGE_MAX_POINTS) n = BRIDGE_MAX_POINTS;
    cloud->pointCount = n;

    for (uint32_t i = 0; i < n; ++i) {
        cloud->points[i].x         = nativeCloud.points[i].x;
        cloud->points[i].y         = nativeCloud.points[i].y;
        cloud->points[i].z         = nativeCloud.points[i].z;
        cloud->points[i].intensity = nativeCloud.points[i].intensity;
        cloud->points[i].time      = nativeCloud.points[i].time;
        cloud->points[i].ring      = nativeCloud.points[i].ring;
    }
    return 1;
}

int bridge_getImuData(void* handle, BridgeImuData* imu)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (!reader || !imu) return 0;

    LidarImuData nativeImu;
    if (!reader->getImuData(nativeImu)) return 0;

    imu->seq       = nativeImu.info.seq;
    imu->stamp_sec = nativeImu.info.stamp.sec;
    imu->stamp_nsec = nativeImu.info.stamp.nsec;
    std::memcpy(imu->quaternion,         nativeImu.quaternion,         sizeof(imu->quaternion));
    std::memcpy(imu->angular_velocity,   nativeImu.angular_velocity,   sizeof(imu->angular_velocity));
    std::memcpy(imu->linear_acceleration, nativeImu.linear_acceleration, sizeof(imu->linear_acceleration));
    return 1;
}

/* ================================================================== */
/*  Version                                                            */
/* ================================================================== */

const char* bridge_getVersionOfSDK(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (!reader) return "";
    // The SDK uses an internal string; we return a pointer to a static buffer.
    static std::string ver;
    reader->getVersionOfSDK(ver);
    return ver.c_str();
}

int bridge_getVersionOfLidarFirmware(void* handle, char* buf, int bufsize)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (!reader || !buf) return 0;
    std::string v;
    if (!reader->getVersionOfLidarFirmware(v)) return 0;
    std::strncpy(buf, v.c_str(), bufsize);
    buf[bufsize - 1] = '\0';
    return 1;
}

int bridge_getVersionOfLidarHardware(void* handle, char* buf, int bufsize)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (!reader || !buf) return 0;
    std::string v;
    if (!reader->getVersionOfLidarHardware(v)) return 0;
    std::strncpy(buf, v.c_str(), bufsize);
    buf[bufsize - 1] = '\0';
    return 1;
}

/* ================================================================== */
/*  Misc                                                               */
/* ================================================================== */

int bridge_getTimeDelay(void* handle, double* delay)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    return reader ? (reader->getTimeDelay(*delay) ? 1 : 0) : 0;
}

int bridge_getDirtyPercentage(void* handle, float* pct)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    return reader ? (reader->getDirtyPercentage(*pct) ? 1 : 0) : 0;
}

void bridge_setLidarWorkMode(void* handle, uint32_t mode)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (reader) reader->setLidarWorkMode(mode);
}

void bridge_resetLidar(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (reader) reader->resetLidar();
}

void bridge_syncLidarTimeStamp(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (reader) reader->syncLidarTimeStamp();
}

void bridge_sendUserCtrlCmd(void* handle, BridgeUserCtrlCmd cmd)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (reader) {
        LidarUserCtrlCmd native;
        native.cmd_type  = cmd.cmd_type;
        native.cmd_value = cmd.cmd_value;
        reader->sendUserCtrlCmd(native);
    }
}

void bridge_setLidarIpAddressConfig(void* handle, BridgeIpAddressConfig cfg)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    if (reader) {
        LidarIpAddressConfig native;
        std::memcpy(native.lidar_ip,    cfg.lidar_ip,    4);
        std::memcpy(native.user_ip,     cfg.user_ip,     4);
        std::memcpy(native.gateway,     cfg.gateway,     4);
        std::memcpy(native.subnet_mask, cfg.subnet_mask, 4);
        native.lidar_port = cfg.lidar_port;
        native.user_port  = cfg.user_port;
        reader->setLidarIpAddressConfig(native);
    }
}

size_t bridge_getBufferCachedSize(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    return reader ? reader->getBufferCachedSize() : 0;
}

size_t bridge_getBufferReadSize(void* handle)
{
    auto* reader = static_cast<UnitreeLidarReader*>(handle);
    return reader ? reader->getBufferReadSize() : 0;
}

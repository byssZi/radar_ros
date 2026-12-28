#ifndef ARS408_PROTOCOL_H
#define ARS408_PROTOCOL_H

#include <stdint.h>
#include <linux/can.h>
#include "radar_ros/Object.h"
#include "radar_ros/Cluster.h"
#include "radar_ros/RadarStatus.h"

namespace radar_ros {
namespace ars408 {

// 报文 ID 为 sensor id = 0 时的基址，其它 id 的雷达在此基础上偏移 (radar_id << 4)
constexpr uint32_t kRadarStatus       = 0x201;  // 雷达状态
constexpr uint32_t kClusterListStatus = 0x600;  // 聚簇列表 起始帧
constexpr uint32_t kObjectListStatus  = 0x60A;  // 目标列表 起始帧
constexpr uint32_t kObjectGeneral     = 0x60B;  // 目标 通用信息
constexpr uint32_t kObjectQuality     = 0x60C;  // 目标 属性信息
constexpr uint32_t kObjectExtended    = 0x60D;  // 目标 扩展信息
constexpr uint32_t kClusterGeneral    = 0x701;  // 聚簇 通用信息
constexpr uint32_t kSpeedInformation  = 0x300;  // 自车速度 输入帧
constexpr uint32_t kYawRate           = 0x301;  // 自车角速度 输入帧

// 档位定义（ChassisReport.gear_location）
constexpr int kGearNeutral = 0;  // 空挡
constexpr int kGearReverse = 7;  // 倒挡，其余为前进挡

// SpeedInformation 中的速度方向
constexpr uint8_t kSpeedDirectionStandstill = 0x0;
constexpr uint8_t kSpeedDirectionForward    = 0x1;
constexpr uint8_t kSpeedDirectionBackward   = 0x2;

// 雷达传感器 ID(0~7) 对应的报文 ID 偏移
inline uint32_t idOffset(int radar_id) { return static_cast<uint32_t>(radar_id) << 4; }

// 解析：data 为 8 字节 CAN 数据，结果填入消息（未涉及的字段保持默认值）
void parseObjectGeneral(const uint8_t* data, radar_ros::Object& object);
void parseObjectQuality(const uint8_t* data, radar_ros::Object& object);
void parseObjectExtended(const uint8_t* data, radar_ros::Object& object);
void parseClusterGeneral(const uint8_t* data, radar_ros::Cluster& cluster);
void parseRadarStatus(const uint8_t* data, radar_ros::RadarStatus& status);

// 编码：自车运动输入帧。车速 m/s（始终为正，方向由档位决定），角速度 rad/s（左转为正）
void encodeSpeedInformation(double speed, int gear, can_frame& frame);
void encodeYawRate(double yaw_rate, can_frame& frame);

}  // namespace ars408
}  // namespace radar_ros

#endif

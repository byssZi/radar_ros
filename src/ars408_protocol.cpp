#include "radar_ros/ars408_protocol.h"

#include <cmath>

namespace radar_ros {
namespace ars408 {

void parseObjectGeneral(const uint8_t* d, radar_ros::Object& object)
{
    object.id = d[0];
    // 纵向距离 -500 ~ 1138.2 m，横向距离 -204.6 ~ 204.8 m
    const float dist_lat  = (((0x07 & d[2]) << 8) + d[3]) * 0.2 - 204.6;
    const float dist_long = ((d[1] << 5) + ((d[2] >> 3) & 0x1f)) * 0.2 - 500;
    // 纵向相对速度 -128 ~ 127.75 m/s，横向相对速度 -64 ~ 63.75 m/s
    const float vrel_lat  = (((d[5] & 0x3f) << 3) + ((d[6] >> 5) & 0x07)) * 0.25 - 64;
    const float vrel_long = ((d[4] << 2) + ((d[5] >> 6) & 0x03)) * 0.25 - 128;

    object.position.pose.position.x = dist_long;
    object.position.pose.position.y = dist_lat;
    object.position.pose.position.z = 1;
    object.relative_velocity.twist.linear.x = vrel_long;
    object.relative_velocity.twist.linear.y = vrel_lat;
    // 目标运动属性
    object.dynamic_property = d[6] & 0x07;
    object.rcs = d[7] * 0.5 - 64;
}

void parseObjectQuality(const uint8_t* d, radar_ros::Object& object)
{
    // 目标存在概率、测量状态
    object.prob_of_exist = (d[6] >> 5) & 0x07;
    object.meas_state = (d[6] >> 2) & 0x07;
}

void parseObjectExtended(const uint8_t* d, radar_ros::Object& object)
{
    object.length = d[6] * 0.2;
    object.width = d[7] * 0.2;
    object.height = (object.length + object.width) / 2;
    object.orientation_angle = ((d[4] << 2) + ((d[5] >> 6) & 0x03)) * 0.4 - 180.0;
    object.class_type = d[3] & 0x07;

    // 朝向角(绕 z 轴)转为四元数
    const double half_yaw = (object.orientation_angle * M_PI / 180.0) / 2.0;
    object.position.pose.orientation.w = std::cos(half_yaw);
    object.position.pose.orientation.z = std::sin(half_yaw);
}

void parseClusterGeneral(const uint8_t* d, radar_ros::Cluster& cluster)
{
    cluster.id = d[0];
    // 纵向距离 -500 ~ 1138.2 m，横向距离 -102.3 ~ 102.3 m
    const float dist_lat  = (((0x03 & d[2]) << 8) + d[3]) * 0.2 - 102.3;
    const float dist_long = ((d[1] << 5) + ((d[2] >> 3) & 0x1f)) * 0.2 - 500;
    // 纵向相对速度 -128 ~ 127.75 m/s，横向相对速度 -64 ~ 63.75 m/s
    const float vrel_lat  = (((d[5] & 0x3f) << 3) + ((d[6] >> 5) & 0x07)) * 0.25 - 64;
    const float vrel_long = ((d[4] << 2) + ((d[5] >> 6) & 0x03)) * 0.25 - 128;

    cluster.position.pose.position.x = dist_long;
    cluster.position.pose.position.y = dist_lat;
    cluster.position.pose.position.z = 1;
    cluster.relative_velocity.twist.linear.x = vrel_long;
    cluster.relative_velocity.twist.linear.y = vrel_lat;
    cluster.rcs = d[7] * 0.5 - 64;
}

void parseRadarStatus(const uint8_t* d, radar_ros::RadarStatus& status)
{
    status.read_status = static_cast<bool>((d[0] >> 6) & 0x01);
    status.write_status = static_cast<bool>((d[0] >> 7) & 0x01);
    status.max_distance = static_cast<int16_t>(((d[1] << 2) + ((d[2] >> 6) & 0x03)) * 2);
    status.persistent_error = static_cast<bool>((d[2] >> 5) & 0x01);
    status.interference = static_cast<bool>((d[2] >> 4) & 0x01);
    status.temperature_error = static_cast<bool>((d[2] >> 3) & 0x01);
    status.temporary_error = static_cast<bool>((d[2] >> 2) & 0x01);
    status.voltage_error = static_cast<bool>((d[2] >> 1) & 0x01);
    status.radar_power_cfg = static_cast<int8_t>(((0x03 & d[3]) << 1) + ((d[4] >> 7) & 0x01));
    status.sort_index = static_cast<int8_t>((d[4] >> 4) & 0x07);
    status.sensor_id = static_cast<int8_t>(d[4] & 0x07);
    status.motion_rx_state = static_cast<int8_t>((d[5] >> 6) & 0x03);
    status.send_ext_info_cfg = static_cast<bool>((d[5] >> 5) & 0x01);
    status.send_quality_cfg = static_cast<bool>((d[5] >> 4) & 0x01);
    status.output_type_cfg = static_cast<int8_t>((d[5] >> 2) & 0x03);
    status.ctrl_relay_cfg = static_cast<bool>((d[5] >> 1) & 0x01);
    status.rcs_threshold = static_cast<int8_t>((d[7] >> 2) & 0x07);
}

void encodeSpeedInformation(double speed, int gear, can_frame& frame)
{
    // 车速 = (Speed1 << 8 | Speed2) * 0.02 m/s
    const uint32_t speed_bits = static_cast<uint32_t>(static_cast<int>(speed / 0.02));

    uint8_t direction = kSpeedDirectionForward;
    if (gear == kGearReverse) {
        direction = kSpeedDirectionBackward;
    } else if (gear == kGearNeutral) {
        direction = kSpeedDirectionStandstill;
    }

    // byte0: bit7-6 速度方向，bit5 保留，bit4-0 Speed1；byte1: Speed2
    frame = can_frame{};
    frame.can_id = kSpeedInformation;
    frame.can_dlc = 2;
    frame.data[0] = static_cast<uint8_t>((direction << 6) | ((speed_bits >> 8) & 0x1F));
    frame.data[1] = static_cast<uint8_t>(speed_bits & 0xFF);
}

void encodeYawRate(double yaw_rate, can_frame& frame)
{
    // 角速度 = (YawRate1 << 8 | YawRate2) * 0.01 - 327.68 deg/s，左转为正；物理值 0 对应信号值 0x8000
    const double yaw_rate_deg = yaw_rate * 180.0 / M_PI;
    const uint32_t yaw_bits = static_cast<uint32_t>(static_cast<int>((yaw_rate_deg + 327.68) / 0.01));

    frame = can_frame{};
    frame.can_id = kYawRate;
    frame.can_dlc = 2;
    frame.data[0] = static_cast<uint8_t>((yaw_bits >> 8) & 0xFF);
    frame.data[1] = static_cast<uint8_t>(yaw_bits & 0xFF);
}

}  // namespace ars408
}  // namespace radar_ros

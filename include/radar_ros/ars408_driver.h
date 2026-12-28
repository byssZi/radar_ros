#ifndef ARS408_DRIVER_H
#define ARS408_DRIVER_H

#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <geometry_msgs/TransformStamped.h>
#include <ros/ros.h>
#include "radar_ros/ObjectList.h"
#include "radar_ros/ClusterList.h"
#include "radar_ros/ars408_protocol.h"
#include "radar_ros/extrinsic.h"

namespace radar_ros {

// config.yaml 中 extrinsic 段：雷达坐标系 → 车体坐标系 的标定位姿，缺省全为 0
struct ExtrinsicParam
{
    double x = 0.0;           // 雷达原点在车体坐标系下的位置，单位 m
    double y = 0.0;
    double z = 0.0;
    double roll = 0.0;        // 雷达坐标系相对车体坐标系的姿态，单位 deg，ZYX 顺序
    double pitch = 0.0;
    double yaw = 0.0;
};

// config.yaml 中 radar 列表的一项：driver 段 + extrinsic 段 + ros 段
struct RadarParam
{
    // driver
    std::string can_port;           // 挂载的 CAN 口：can0 / can1
    int radar_id = 0;               // 传感器 ID 0~7，决定报文 ID 偏移
    bool input_ego_motion = false;  // 是否向该雷达输入自车速度/角速度
    // extrinsic：标定位姿
    ExtrinsicParam extrinsic;
    // ros
    std::string frame_id;           // 雷达自身坐标系
    std::string object_topic;
    std::string cluster_topic;
    std::string status_topic;
    // 来自 common 段：车体坐标系，非空时把数据变换到该坐标系发布
    std::string base_frame_id;
};

// 自车运动信息，由惯导/底盘话题更新
struct EgoMotion
{
    int gear = 0;            // 当前档位 空挡:0 前进:1-6 倒挡:7
    double speed = 0.0;      // 车速 m/s，始终为正
    double yaw_rate = 0.0;   // 角速度 rad/s，左转为正（与雷达协议一致）
};

// 单个毫米波雷达驱动：独占一个 CAN 套接字和接收线程，解析报文并发布话题
class Ars408Driver
{
public:
    explicit Ars408Driver(const RadarParam& param);
    ~Ars408Driver();

    Ars408Driver(const Ars408Driver&) = delete;
    Ars408Driver& operator=(const Ars408Driver&) = delete;

    void start();
    void stop();

    const RadarParam& param() const { return param_; }
    const std::string& name() const { return name_; }

    // 配置了车体坐标系时，返回 base_frame ← frame 的静态 TF
    geometry_msgs::TransformStamped staticTransform() const;

    // 更新自车运动信息；input_ego_motion 为 true 的雷达同时收到 SpeedInformation / YawRate
    void updateEgoMotion(const EgoMotion& ego);

private:
    bool openSocket();
    void receiveLoop();
    void handleFrame(const can_frame& frame);
    bool writeFrame(const can_frame& frame);
    EgoMotion egoMotion() const;

    // 按标定位姿把目标/聚簇从雷达坐标系变换到车体坐标系（未配置车体坐标系时不做任何事）
    void toBaseFrame(radar_ros::Object& object) const;             // 位置、速度
    void toBaseFrame(radar_ros::Cluster& cluster) const;           // 位置、速度
    void toBaseFrameOrientation(radar_ros::Object& object) const;  // 朝向：来自扩展信息 0x60D，解析后再变换
    void toBaseFrame(geometry_msgs::Point& point, geometry_msgs::Vector3& velocity) const;

    // 雷达用列表起始帧(0x60A / 0x600)标志一个周期开始：先发布上一周期组装好的列表，再清空
    void beginObjectList();
    void beginClusterList();
    double toRelativeLongVelocity(double vrel_long) const;

    RadarParam param_;
    std::string name_;      // 形如 can0_id0，用于日志
    uint32_t id_offset_ = 0;
    bool to_base_ = false;  // 是否变换到车体坐标系
    Extrinsic extrinsic_;   // 由 param_.extrinsic 构成的旋转/平移，仅 to_base_ 时使用

    ros::Publisher object_pub_;
    ros::Publisher cluster_pub_;
    ros::Publisher status_pub_;

    int socket_fd_ = -1;
    std::thread recv_thread_;
    std::atomic<bool> running_{false};

    radar_ros::ObjectList object_list_;
    radar_ros::ClusterList cluster_list_;
    size_t quality_index_ = 0;    // 0x60C 已填充的目标数
    size_t extended_index_ = 0;   // 0x60D 已填充的目标数

    mutable std::mutex ego_mutex_;
    EgoMotion ego_;
};

}  // namespace radar_ros

#endif

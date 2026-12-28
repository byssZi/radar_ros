#ifndef RADAR_CANDRIVE_H
#define RADAR_CANDRIVE_H

#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <ros/ros.h>
#include "radar_ros/Localization.h"
#include "radar_ros/ChassisReport.h"
#include "radar_ros/ars408_driver.h"

namespace tf2_ros
{
class StaticTransformBroadcaster;
}

namespace radar_ros {

// config.yaml 中 common 段：所有雷达共用
struct CommonParam
{
    bool setup_can_interface = true;         // 启动时是否用 ip link 配置用到的 CAN 口
    int can_bitrate = 500000;                // CAN 波特率，ARS408/SRR308 为 500Kbps
    std::string base_frame_id;               // 车体坐标系；非空时按各雷达的标定位姿把数据变换到该坐标系，并广播静态 TF
    std::string odom_topic = "/odomData";    // 自车惯导话题，提供角速度
    std::string chassis_topic = "/chassis";  // 自车底盘话题，提供车速与档位
};

// 读取 config.yaml（结构参考 rslidar_sdk：common 段 + radar 列表），失败时打印原因并返回 false
bool loadConfig(const std::string& path, CommonParam& common, std::vector<RadarParam>& radars);

// radar_ros 节点：按配置列表创建若干个毫米波雷达驱动，并把自车运动输入给需要它的雷达
class RadarCandrive
{
public:
    RadarCandrive() = default;
    ~RadarCandrive();

    RadarCandrive(const RadarCandrive&) = delete;
    RadarCandrive& operator=(const RadarCandrive&) = delete;

    bool init(const std::string& config_path);

private:
    void odomCallback(const radar_ros::Localization::ConstPtr& odom);
    void chassisCallback(const radar_ros::ChassisReport::ConstPtr& chassis);
    void timerCallback(const ros::TimerEvent& event);

    ros::NodeHandle nh_;
    std::vector<std::unique_ptr<Ars408Driver>> radars_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;  // 需一直持有，后接入的订阅者才能收到静态 TF
    ros::Subscriber odom_sub_;
    ros::Subscriber chassis_sub_;
    ros::Timer timer_;

    std::mutex ego_mutex_;
    EgoMotion ego_;
};

}  // namespace radar_ros

#endif

#include "radar_ros/radar_candrive.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <net/if.h>
#include <stdlib.h>
#include <set>
#include <tf2_ros/static_transform_broadcaster.h>
#include <yaml-cpp/yaml.h>

namespace radar_ros {

namespace {

// 读取 node[key] 到 value，key 不存在时返回 false；类型不匹配会抛出 YAML::Exception
template <typename T>
bool read(const YAML::Node& node, const char* key, T& value)
{
    // 未定义的节点不能再取 key（会抛 InvalidNode）
    if (!node || !node[key]) {
        return false;
    }
    value = node[key].as<T>();
    return true;
}

template <typename T>
bool readRequired(const YAML::Node& node, const char* key, const std::string& where, T& value)
{
    if (!node || !node[key]) {
        ROS_ERROR("Config error: %s is missing key '%s'", where.c_str(), key);
        return false;
    }
    value = node[key].as<T>();
    return true;
}

// CAN 口名会拼进 shell 命令，限定为合法的接口名字符
bool isValidCanPort(const std::string& can_port)
{
    if (can_port.empty() || can_port.size() >= IFNAMSIZ) {
        return false;
    }
    return std::all_of(can_port.begin(), can_port.end(), [](unsigned char c) {
        return std::isalnum(c) || c == '_' || c == '-';
    });
}

// extrinsic 段的键全部可选，缺省为 0；返回 false 表示有非有限值（如 .nan / .inf）
bool readExtrinsic(const YAML::Node& node, ExtrinsicParam& extrinsic)
{
    read(node, "x", extrinsic.x);
    read(node, "y", extrinsic.y);
    read(node, "z", extrinsic.z);
    read(node, "roll", extrinsic.roll);
    read(node, "pitch", extrinsic.pitch);
    read(node, "yaw", extrinsic.yaw);
    return std::isfinite(extrinsic.x) && std::isfinite(extrinsic.y) && std::isfinite(extrinsic.z) &&
           std::isfinite(extrinsic.roll) && std::isfinite(extrinsic.pitch) && std::isfinite(extrinsic.yaw);
}

// 把 CAN 口 down/up 并设置波特率，需要 sudo 免密
void setupCanInterface(const std::string& can_port, int bitrate)
{
    const std::string commands[] = {
        "sudo ip link set down " + can_port,
        "sudo ip link set " + can_port + " type can bitrate " + std::to_string(bitrate),
        "sudo ip link set up " + can_port,
    };
    for (const auto& command : commands) {
        if (system(command.c_str()) != 0) {
            ROS_ERROR("[%s] command failed (check passwordless sudo and that the interface exists): %s",
                      can_port.c_str(), command.c_str());
        }
    }
}

}  // namespace

bool loadConfig(const std::string& path, CommonParam& common, std::vector<RadarParam>& radars)
{
    // 先解析到局部变量，全部成功后才写回：失败时调用方不会拿到半截结果，
    // 复用同一个 CommonParam 也不会残留上一次的取值
    CommonParam parsed_common;
    std::vector<RadarParam> parsed_radars;

    YAML::Node loaded;
    try {
        loaded = YAML::LoadFile(path);
    } catch (const YAML::BadFile& e) {
        ROS_ERROR("Cannot open config file %s", path.c_str());
        return false;
    } catch (const YAML::Exception& e) {
        ROS_ERROR("Config file %s is malformed: %s", path.c_str(), e.what());
        return false;
    }
    // 之后一律只读访问：非 const 的 operator[] 在键不存在时会往配置里插入空节点
    const YAML::Node config = loaded;

    try {
        const YAML::Node& common_node = config["common"];
        read(common_node, "setup_can_interface", parsed_common.setup_can_interface);
        read(common_node, "can_bitrate", parsed_common.can_bitrate);
        read(common_node, "base_frame_id", parsed_common.base_frame_id);
        read(common_node, "odom_topic", parsed_common.odom_topic);
        read(common_node, "chassis_topic", parsed_common.chassis_topic);

        const YAML::Node radar_node = config["radar"];
        if (!radar_node || !radar_node.IsSequence() || radar_node.size() == 0) {
            ROS_ERROR("Config error: '%s' has no 'radar' list, or the list is empty", path.c_str());
            return false;
        }

        std::set<std::pair<std::string, int>> seen;  // 同一 CAN 口上的传感器 ID 不能重复
        std::set<std::string> frame_ids;             // 要发布静态 TF 时，各雷达坐标系不能重名
        for (std::size_t i = 0; i < radar_node.size(); ++i) {
            const YAML::Node item = radar_node[i];
            const YAML::Node driver = item["driver"];
            const YAML::Node extrinsic = item["extrinsic"];
            const YAML::Node ros = item["ros"];
            const std::string where = "radar[" + std::to_string(i) + "]";

            RadarParam param;
            bool ok = readRequired(driver, "can_port", where + ".driver", param.can_port) &&
                      readRequired(driver, "radar_id", where + ".driver", param.radar_id) &&
                      readRequired(ros, "ros_frame_id", where + ".ros", param.frame_id) &&
                      readRequired(ros, "ros_send_object_topic", where + ".ros", param.object_topic) &&
                      readRequired(ros, "ros_send_cluster_topic", where + ".ros", param.cluster_topic) &&
                      readRequired(ros, "ros_send_status_topic", where + ".ros", param.status_topic);
            read(driver, "input_ego_motion", param.input_ego_motion);
            if (!ok) {
                return false;
            }

            if (param.radar_id < 0 || param.radar_id > 7) {
                ROS_ERROR("Config error: %s.driver.radar_id = %d, expected 0~7", where.c_str(), param.radar_id);
                return false;
            }
            if (!isValidCanPort(param.can_port)) {
                ROS_ERROR("Config error: %s.driver.can_port = \"%s\" is not a valid CAN interface name",
                          where.c_str(), param.can_port.c_str());
                return false;
            }
            if (!seen.insert({param.can_port, param.radar_id}).second) {
                ROS_ERROR("Config error: %s duplicates another radar on %s id%d",
                          where.c_str(), param.can_port.c_str(), param.radar_id);
                return false;
            }
            if (!readExtrinsic(extrinsic, param.extrinsic)) {
                ROS_ERROR("Config error: %s.extrinsic contains a non-finite number", where.c_str());
                return false;
            }
            if (!parsed_common.base_frame_id.empty() &&
                (param.frame_id == parsed_common.base_frame_id || !frame_ids.insert(param.frame_id).second)) {
                ROS_ERROR("Config error: %s.ros.ros_frame_id = \"%s\" clashes with base_frame_id or another radar; "
                          "each radar needs its own frame id when base_frame_id is set",
                          where.c_str(), param.frame_id.c_str());
                return false;
            }
            parsed_radars.push_back(param);
        }
    } catch (const YAML::Exception& e) {
        ROS_ERROR("Config file %s is malformed: %s", path.c_str(), e.what());
        return false;
    }

    common = parsed_common;
    radars = parsed_radars;
    return true;
}

RadarCandrive::~RadarCandrive()
{
    for (auto& radar : radars_) {
        radar->stop();
    }
}

bool RadarCandrive::init(const std::string& config_path)
{
    CommonParam common;
    std::vector<RadarParam> params;
    if (!loadConfig(config_path, common, params)) {
        return false;
    }

    if (common.setup_can_interface) {
        std::set<std::string> can_ports;
        for (const auto& param : params) {
            can_ports.insert(param.can_port);
        }
        for (const auto& can_port : can_ports) {
            setupCanInterface(can_port, common.can_bitrate);
        }
    }

    // 列表里有几个雷达就创建几个驱动，各自发布自己的话题
    std::vector<geometry_msgs::TransformStamped> transforms;
    for (auto& param : params) {
        param.base_frame_id = common.base_frame_id;
        radars_.push_back(std::make_unique<Ars408Driver>(param));
        const Ars408Driver& radar = *radars_.back();
        ROS_INFO("radar %s: object -> %s, cluster -> %s, status -> %s, ego motion input: %s",
                 radar.name().c_str(), param.object_topic.c_str(), param.cluster_topic.c_str(),
                 param.status_topic.c_str(), param.input_ego_motion ? "yes" : "no");
        if (param.base_frame_id.empty()) {
            continue;
        }
        const ExtrinsicParam& e = param.extrinsic;
        ROS_INFO("  extrinsic %s -> %s: x=%.3f y=%.3f z=%.3f roll=%.3f pitch=%.3f yaw=%.3f (deg)",
                 param.frame_id.c_str(), param.base_frame_id.c_str(), e.x, e.y, e.z, e.roll, e.pitch, e.yaw);
        transforms.push_back(radar.staticTransform());
    }

    // 静态 TF（base_frame ← 各雷达坐标系）：latched，一次性广播即可
    if (!transforms.empty()) {
        tf_broadcaster_.reset(new tf2_ros::StaticTransformBroadcaster());
        tf_broadcaster_->sendTransform(transforms);
    }

    const bool input_ego_motion = std::any_of(params.begin(), params.end(),
                                              [](const RadarParam& param) { return param.input_ego_motion; });
    if (input_ego_motion) {
        // 接收自车惯导/底盘信息，由定时器周期性输入给需要它的雷达
        // 使用说明要求 Speed/YawRate 最佳周期 50ms，不要超过 100ms（超过 500ms 雷达按 0 处理）
        odom_sub_ = nh_.subscribe(common.odom_topic, 1, &RadarCandrive::odomCallback, this);
        chassis_sub_ = nh_.subscribe(common.chassis_topic, 1, &RadarCandrive::chassisCallback, this);
        timer_ = nh_.createTimer(ros::Duration(0.05), &RadarCandrive::timerCallback, this);
    }

    for (auto& radar : radars_) {
        radar->start();
    }
    return true;
}

void RadarCandrive::odomCallback(const radar_ros::Localization::ConstPtr& odom)
{
    std::lock_guard<std::mutex> lock(ego_mutex_);
    ego_.yaw_rate = -odom->original_ins.angular_z;  // 惯导输出的角速度是顺时针为正（见 Ins.msg），雷达要求左转为正，要取负数
}

void RadarCandrive::chassisCallback(const radar_ros::ChassisReport::ConstPtr& chassis)
{
    std::lock_guard<std::mutex> lock(ego_mutex_);
    ego_.gear = chassis->gear_location;
    ego_.speed = chassis->current_velocity;
}

void RadarCandrive::timerCallback(const ros::TimerEvent&)
{
    EgoMotion ego;
    {
        std::lock_guard<std::mutex> lock(ego_mutex_);
        ego = ego_;
    }
    for (auto& radar : radars_) {
        radar->updateEgoMotion(ego);
    }
}

}  // namespace radar_ros

int main(int argc, char **argv)
{
    ros::init(argc, argv, "radar_candrive");

    ros::NodeHandle private_nh("~");
    std::string config_path;
    private_nh.param<std::string>("config_path", config_path, "config/config.yaml");

    radar_ros::RadarCandrive node;
    if (!node.init(config_path)) {
        return 1;
    }

    ros::spin();
    return 0;
}

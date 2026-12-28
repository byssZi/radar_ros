#include "radar_ros/ars408_driver.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can/raw.h>

namespace radar_ros {

Ars408Driver::Ars408Driver(const RadarParam& param)
    : param_(param),
      name_(param.can_port + "_id" + std::to_string(param.radar_id)),
      id_offset_(ars408::idOffset(param.radar_id)),
      to_base_(!param.base_frame_id.empty()),
      extrinsic_(param.base_frame_id.empty()
                     ? Extrinsic()
                     : Extrinsic(param.extrinsic.x, param.extrinsic.y, param.extrinsic.z,
                                 param.extrinsic.roll, param.extrinsic.pitch, param.extrinsic.yaw))
{
    ros::NodeHandle nh;
    object_pub_ = nh.advertise<radar_ros::ObjectList>(param_.object_topic, 1);
    cluster_pub_ = nh.advertise<radar_ros::ClusterList>(param_.cluster_topic, 1);
    status_pub_ = nh.advertise<radar_ros::RadarStatus>(param_.status_topic, 1);
}

Ars408Driver::~Ars408Driver()
{
    stop();
}

void Ars408Driver::start()
{
    running_ = true;
    recv_thread_ = std::thread(&Ars408Driver::receiveLoop, this);
}

void Ars408Driver::stop()
{
    running_ = false;
    if (recv_thread_.joinable()) {
        recv_thread_.join();  // read 有 1s 超时，最多等待 1s
    }
    if (socket_fd_ >= 0) {
        close(socket_fd_);
        socket_fd_ = -1;
    }
}

geometry_msgs::TransformStamped Ars408Driver::staticTransform() const
{
    geometry_msgs::TransformStamped transform;
    transform.header.stamp = ros::Time(0);  // 静态 TF 不带时间
    transform.header.frame_id = param_.base_frame_id;
    transform.child_frame_id = param_.frame_id;
    transform.transform = extrinsic_.toTransform();
    return transform;
}

void Ars408Driver::updateEgoMotion(const EgoMotion& ego)
{
    {
        std::lock_guard<std::mutex> lock(ego_mutex_);
        ego_ = ego;
    }
    if (!param_.input_ego_motion) {
        return;
    }

    can_frame frame{};
    ars408::encodeSpeedInformation(ego.speed, ego.gear, frame);
    writeFrame(frame);
    ars408::encodeYawRate(ego.yaw_rate, frame);
    writeFrame(frame);
}

bool Ars408Driver::openSocket()
{
    socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (socket_fd_ < 0) {
        ROS_ERROR("[%s] failed to create CAN socket: %s", name_.c_str(), strerror(errno));
        return false;
    }

    struct ifreq ifr {};
    snprintf(ifr.ifr_name, IFNAMSIZ, "%s", param_.can_port.c_str());
    if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
        ROS_ERROR("[%s] failed to get index of CAN interface %s (is it up?): %s", name_.c_str(), param_.can_port.c_str(), strerror(errno));
        close(socket_fd_);
        socket_fd_ = -1;
        return false;
    }

    struct sockaddr_can addr {};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ROS_ERROR("[%s] failed to bind CAN interface %s: %s", name_.c_str(), param_.can_port.c_str(), strerror(errno));
        close(socket_fd_);
        socket_fd_ = -1;
        return false;
    }

    // 接收超时 1s：总线无数据时能打印提示，退出时线程也能及时结束
    struct timeval timeout {};
    timeout.tv_sec = 1;
    if (setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0) {
        ROS_ERROR("[%s] failed to set receive timeout: %s", name_.c_str(), strerror(errno));
        close(socket_fd_);
        socket_fd_ = -1;
        return false;
    }

    ROS_INFO("[%s] CAN interface %s opened", name_.c_str(), param_.can_port.c_str());
    return true;
}

void Ars408Driver::receiveLoop()
{
    // CAN 口可能晚于节点启动（ip link / 设备枚举），打不开则每秒重试
    while (running_ && ros::ok() && !openSocket()) {
        ros::Duration(1.0).sleep();
    }

    while (running_ && ros::ok()) {
        struct can_frame frame {};
        const ssize_t nbytes = read(socket_fd_, &frame, sizeof(frame));
        if (nbytes == sizeof(frame)) {
            handleFrame(frame);
        } else if (nbytes < 0 && errno == EAGAIN) {
            ROS_WARN("[%s] no CAN data received in the last second", name_.c_str());
        } else if (nbytes < 0 && errno != EINTR) {
            ROS_ERROR("[%s] failed to read CAN: %s", name_.c_str(), strerror(errno));
            break;
        }
    }
}

void Ars408Driver::handleFrame(const can_frame& frame)
{
    // 只处理标准数据帧，且只处理本雷达 ID 偏移下的报文
    if (frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) {
        return;
    }
    const uint32_t id = frame.can_id;
    if (id < id_offset_) {
        return;
    }
    const uint32_t offset = id - id_offset_;
    const uint8_t* d = frame.data;

    switch (offset) {
        case ars408::kObjectListStatus: {
            beginObjectList();
            break;
        }
        case ars408::kObjectGeneral: {
            radar_ros::Object object;
            ars408::parseObjectGeneral(d, object);
            object.relative_velocity.twist.linear.x = toRelativeLongVelocity(object.relative_velocity.twist.linear.x);
            toBaseFrame(object);
            object_list_.objects.push_back(object);
            break;
        }
        case ars408::kObjectQuality: {
            if (quality_index_ < object_list_.objects.size()) {
                ars408::parseObjectQuality(d, object_list_.objects[quality_index_]);
                ++quality_index_;
            }
            break;
        }
        case ars408::kObjectExtended: {
            if (extended_index_ < object_list_.objects.size()) {
                radar_ros::Object& object = object_list_.objects[extended_index_];
                ars408::parseObjectExtended(d, object);
                toBaseFrameOrientation(object);
                ++extended_index_;
            }
            break;
        }
        case ars408::kClusterListStatus: {
            beginClusterList();
            break;
        }
        case ars408::kClusterGeneral: {
            radar_ros::Cluster cluster;
            ars408::parseClusterGeneral(d, cluster);
            cluster.relative_velocity.twist.linear.x = toRelativeLongVelocity(cluster.relative_velocity.twist.linear.x);
            toBaseFrame(cluster);
            cluster_list_.clusters.push_back(cluster);
            break;
        }
        case ars408::kRadarStatus: {
            radar_ros::RadarStatus status;
            ars408::parseRadarStatus(d, status);
            status_pub_.publish(status);
            break;
        }
        default: {
            // 雷达配置(0x200)、目标分类(0x60E)、聚簇属性(0x702)等未解析的报文
            ROS_DEBUG("[%s] unparsed CAN id: 0x%03X", name_.c_str(), id);
            break;
        }
    }
}

void Ars408Driver::beginObjectList()
{
    object_list_.header.stamp = ros::Time::now();
    object_list_.header.frame_id = to_base_ ? param_.base_frame_id : param_.frame_id;
    quality_index_ = 0;
    extended_index_ = 0;
    object_pub_.publish(object_list_);
    object_list_.objects.clear();
}

void Ars408Driver::beginClusterList()
{
    cluster_list_.header.stamp = ros::Time::now();
    cluster_list_.header.frame_id = to_base_ ? param_.base_frame_id : param_.frame_id;
    cluster_pub_.publish(cluster_list_);
    cluster_list_.clusters.clear();
}

void Ars408Driver::toBaseFrame(geometry_msgs::Point& point, geometry_msgs::Vector3& velocity) const
{
    if (!to_base_) {
        return;
    }
    extrinsic_.transformPoint(point);
    extrinsic_.transformVector(velocity);
}

void Ars408Driver::toBaseFrame(radar_ros::Object& object) const
{
    toBaseFrame(object.position.pose.position, object.relative_velocity.twist.linear);
    if (to_base_) {
        extrinsic_.transformVector(object.relative_acceleration.accel.linear);
    }
}

void Ars408Driver::toBaseFrame(radar_ros::Cluster& cluster) const
{
    toBaseFrame(cluster.position.pose.position, cluster.relative_velocity.twist.linear);
}

void Ars408Driver::toBaseFrameOrientation(radar_ros::Object& object) const
{
    if (!to_base_) {
        return;
    }
    object.position.pose.orientation = extrinsic_.transformOrientation(object.position.pose.orientation);
    object.orientation_angle = static_cast<float>(yawDegree(object.position.pose.orientation));
}

double Ars408Driver::toRelativeLongVelocity(double vrel_long) const
{
    // ARS408 输出速度的含义取决于有没有自车运动输入（实车行为；协议文档里信号统一写作"相对速度"）：
    //   有输入（input_ego_motion = true）：雷达内部已按输入的车速做了补偿，输出的是目标对地的绝对速度，
    //                                   这里减去自车车速换算回相对速度：v相对 = v绝对 - v自车；
    //   无输入：雷达认为自车静止，输出的就是相对速度，不需要换算。
    // 因此两种情况下发布的 relative_velocity 都是相对自车的速度。
    // 注意：这里只扣除纵向车速，没有扣除偏航率带来的自车横向速度，转弯时 vy 会有残差。
    if (!param_.input_ego_motion) {
        return vrel_long;
    }
    const EgoMotion ego = egoMotion();
    if (ego.gear == ars408::kGearReverse) {
        return vrel_long + ego.speed;  // 倒挡时自车速度为负
    }
    if (ego.gear == ars408::kGearNeutral) {
        return vrel_long;
    }
    return vrel_long - ego.speed;
}

EgoMotion Ars408Driver::egoMotion() const
{
    std::lock_guard<std::mutex> lock(ego_mutex_);
    return ego_;
}

bool Ars408Driver::writeFrame(const can_frame& frame)
{
    if (socket_fd_ < 0) {
        return false;  // CAN 口尚未打开
    }
    if (write(socket_fd_, &frame, sizeof(frame)) != sizeof(frame)) {
        ROS_ERROR("[%s] failed to send CAN 0x%03X: %s", name_.c_str(), frame.can_id, strerror(errno));
        return false;
    }
    return true;
}

}  // namespace radar_ros

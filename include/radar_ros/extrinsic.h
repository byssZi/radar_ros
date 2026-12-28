#ifndef RADAR_ROS_EXTRINSIC_H
#define RADAR_ROS_EXTRINSIC_H

#include <geometry_msgs/Point.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Transform.h>
#include <geometry_msgs/Vector3.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace radar_ros {

// 雷达坐标系 → 车体坐标系 的外参（标定位姿）
// p_base = R * p_radar + t，R = Rz(yaw)·Ry(pitch)·Rx(roll)，与 tf2 的 RPY 约定一致
class Extrinsic
{
public:
    Extrinsic() = default;
    Extrinsic(double x, double y, double z, double roll_deg, double pitch_deg, double yaw_deg);

    void transformPoint(geometry_msgs::Point& point) const;             // 位置：旋转 + 平移
    void transformVector(geometry_msgs::Vector3& vector) const;         // 速度/加速度等自由向量：只旋转
    geometry_msgs::Quaternion transformOrientation(                     // 朝向：q_base = R * q_radar
        const geometry_msgs::Quaternion& orientation) const;
    geometry_msgs::Transform toTransform() const;                       // base ← radar 的 TF

private:
    tf2::Quaternion rotation_{0.0, 0.0, 0.0, 1.0};                  // 用于朝向合成与 TF
    tf2::Matrix3x3 rotation_matrix_ = tf2::Matrix3x3::getIdentity();  // 同一旋转的矩阵形式，用于旋转向量
    tf2::Vector3 translation_{0.0, 0.0, 0.0};
};

// 朝向四元数绕 z 轴的偏航角，单位 deg
double yawDegree(const geometry_msgs::Quaternion& orientation);

}  // namespace radar_ros

#endif

#include "radar_ros/extrinsic.h"

#include <cmath>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace radar_ros {

Extrinsic::Extrinsic(double x, double y, double z, double roll_deg, double pitch_deg, double yaw_deg)
    : translation_(x, y, z)
{
    rotation_.setRPY(roll_deg * M_PI / 180.0, pitch_deg * M_PI / 180.0, yaw_deg * M_PI / 180.0);
    rotation_matrix_ = tf2::Matrix3x3(rotation_);
}

void Extrinsic::transformPoint(geometry_msgs::Point& point) const
{
    const tf2::Vector3 p = rotation_matrix_ * tf2::Vector3(point.x, point.y, point.z) + translation_;
    point.x = p.x();
    point.y = p.y();
    point.z = p.z();
}

void Extrinsic::transformVector(geometry_msgs::Vector3& vector) const
{
    const tf2::Vector3 v = rotation_matrix_ * tf2::Vector3(vector.x, vector.y, vector.z);
    vector.x = v.x();
    vector.y = v.y();
    vector.z = v.z();
}

geometry_msgs::Quaternion Extrinsic::transformOrientation(
    const geometry_msgs::Quaternion& orientation) const
{
    tf2::Quaternion q;
    tf2::fromMsg(orientation, q);
    return tf2::toMsg(rotation_ * q);
}

geometry_msgs::Transform Extrinsic::toTransform() const
{
    geometry_msgs::Transform transform;
    transform.translation = tf2::toMsg(translation_);
    transform.rotation = tf2::toMsg(rotation_);
    return transform;
}

double yawDegree(const geometry_msgs::Quaternion& orientation)
{
    tf2::Quaternion q;
    tf2::fromMsg(orientation, q);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    return yaw * 180.0 / M_PI;
}

}  // namespace radar_ros

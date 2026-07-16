#include "nautilus_location/pose_tools.hpp"

#include <cmath>

namespace nautilus_location
{

double YawFromPose(const geometry_msgs::msg::Pose & pose)
{
  const auto & q = pose.orientation;
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

void SetPoseYaw(const double yaw, geometry_msgs::msg::Pose * pose)
{
  if (pose == nullptr) {
    return;
  }
  pose->orientation.x = 0.0;
  pose->orientation.y = 0.0;
  pose->orientation.z = std::sin(yaw * 0.5);
  pose->orientation.w = std::cos(yaw * 0.5);
}

double NormalizeAngle(const double angle)
{
  return std::remainder(angle, 2.0 * M_PI);
}

geometry_msgs::msg::PoseStamped ApplyMapFrameOffset(
  const geometry_msgs::msg::PoseStamped & reference,
  const double offset_x,
  const double offset_y,
  const double offset_yaw)
{
  auto result = reference;
  result.pose.position.x += offset_x;
  result.pose.position.y += offset_y;
  SetPoseYaw(NormalizeAngle(YawFromPose(reference.pose) + offset_yaw), &result.pose);
  return result;
}

bool IsFinitePose(const geometry_msgs::msg::PoseStamped & pose)
{
  const auto & p = pose.pose.position;
  const auto & q = pose.pose.orientation;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w);
}

}  // namespace nautilus_location

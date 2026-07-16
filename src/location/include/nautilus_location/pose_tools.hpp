#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>

namespace nautilus_location
{

double YawFromPose(const geometry_msgs::msg::Pose & pose);
void SetPoseYaw(double yaw, geometry_msgs::msg::Pose * pose);
double NormalizeAngle(double angle);

geometry_msgs::msg::PoseStamped ApplyMapFrameOffset(
  const geometry_msgs::msg::PoseStamped & reference,
  double offset_x,
  double offset_y,
  double offset_yaw);

bool IsFinitePose(const geometry_msgs::msg::PoseStamped & pose);

}  // namespace nautilus_location

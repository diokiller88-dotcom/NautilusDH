#pragma once

#include <cstddef>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "nautilus_location/location_algorithm.hpp"

namespace nautilus_location
{

struct SurfaceSamplingConfig
{
  double max_distance{10.0};
  double min_z{0.2};
  double max_z{2.5};
  double thickness{0.2};
  std::size_t yaw_bins{720};
  std::size_t z_bins{50};
};

bool LoadPriorPcd(
  const std::string & path,
  PointCloud * output,
  std::string * error_message = nullptr);

bool ConvertLivoxToPointCloud(
  const livox_ros_driver2::msg::CustomMsg & message,
  PointCloud * output,
  std::string * error_message = nullptr);

PointCloud::Ptr ExtractSurfaceCloud(
  const PointCloud::ConstPtr & prior_map,
  const geometry_msgs::msg::PoseStamped & reference_pose,
  const SurfaceSamplingConfig & config);

PointCloud::Ptr TransformLocalCloudToMap(
  const PointCloud::ConstPtr & local_cloud,
  const geometry_msgs::msg::PoseStamped & map_pose);

sensor_msgs::msg::PointCloud2 ToPointCloud2(
  const PointCloud & cloud,
  const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp);

}  // namespace nautilus_location

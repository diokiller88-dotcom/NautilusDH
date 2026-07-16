#pragma once

#include <string>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace nautilus_map
{

using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

bool LoadPcdFile(
  const std::string & path,
  PointCloud * output,
  std::string * error_message = nullptr);

bool ConvertPointCloud2(
  const sensor_msgs::msg::PointCloud2 & message,
  PointCloud * output,
  std::string * error_message = nullptr);

}  // namespace nautilus_map

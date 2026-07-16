#include "nautilus_map/point_cloud_io.hpp"

#include <exception>

#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

namespace nautilus_map
{
namespace
{

void SetError(std::string * error_message, const std::string & value)
{
  if (error_message != nullptr) {
    *error_message = value;
  }
}

}  // namespace

bool LoadPcdFile(
  const std::string & path,
  PointCloud * output,
  std::string * error_message)
{
  if (path.empty() || output == nullptr) {
    SetError(error_message, "PCD path is empty or output cloud is null");
    return false;
  }

  PointCloud cloud;
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(path, cloud) < 0) {
    SetError(error_message, "failed to load PCD file: " + path);
    return false;
  }
  if (cloud.empty()) {
    SetError(error_message, "PCD file contains no points: " + path);
    return false;
  }

  *output = std::move(cloud);
  return true;
}

bool ConvertPointCloud2(
  const sensor_msgs::msg::PointCloud2 & message,
  PointCloud * output,
  std::string * error_message)
{
  if (output == nullptr) {
    SetError(error_message, "output cloud is null");
    return false;
  }

  try {
    PointCloud cloud;
    pcl::fromROSMsg(message, cloud);
    if (cloud.empty()) {
      SetError(error_message, "PointCloud2 message contains no points");
      return false;
    }
    *output = std::move(cloud);
    return true;
  } catch (const std::exception & error) {
    SetError(error_message, std::string("PointCloud2 conversion failed: ") + error.what());
    return false;
  }
}

}  // namespace nautilus_map

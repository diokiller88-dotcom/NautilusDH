#include "nautilus_location/point_cloud_tools.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include "nautilus_location/pose_tools.hpp"

namespace nautilus_location
{
namespace
{

void SetError(std::string * error_message, const std::string & value)
{
  if (error_message != nullptr) {
    *error_message = value;
  }
}

bool IsValidSamplingConfig(const SurfaceSamplingConfig & config)
{
  return config.max_distance > 0.0 && config.min_z <= config.max_z &&
         config.thickness >= 0.0 && config.yaw_bins > 0 && config.z_bins > 0;
}

}  // namespace

bool LoadPriorPcd(
  const std::string & path,
  PointCloud * output,
  std::string * error_message)
{
  if (path.empty() || output == nullptr) {
    SetError(error_message, "PCD path is empty or output cloud is null");
    return false;
  }
  PointCloud cloud;
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(path, cloud) < 0 || cloud.empty()) {
    SetError(error_message, "failed to load a non-empty PCD file: " + path);
    return false;
  }
  *output = std::move(cloud);
  return true;
}

bool ConvertLivoxToPointCloud(
  const livox_ros_driver2::msg::CustomMsg & message,
  PointCloud * output,
  std::string * error_message)
{
  if (output == nullptr) {
    SetError(error_message, "output cloud is null");
    return false;
  }

  PointCloud cloud;
  cloud.reserve(message.points.size());
  for (const auto & point : message.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    cloud.push_back(pcl::PointXYZ(point.x, point.y, point.z));
  }
  if (cloud.empty()) {
    SetError(error_message, "Livox message contains no finite points");
    return false;
  }
  cloud.width = static_cast<std::uint32_t>(cloud.size());
  cloud.height = 1;
  cloud.is_dense = true;
  *output = std::move(cloud);
  return true;
}

PointCloud::Ptr ExtractSurfaceCloud(
  const PointCloud::ConstPtr & prior_map,
  const geometry_msgs::msg::PoseStamped & reference_pose,
  const SurfaceSamplingConfig & config)
{
  auto local_cloud = std::make_shared<PointCloud>();
  if (!prior_map || prior_map->empty() || !IsFinitePose(reference_pose) ||
    !IsValidSamplingConfig(config))
  {
    return local_cloud;
  }

  const double span_z = std::max(config.max_z - config.min_z, 1e-6);
  const double yaw = YawFromPose(reference_pose.pose);
  const double cosine = std::cos(yaw);
  const double sine = std::sin(yaw);
  const double center_x = reference_pose.pose.position.x;
  const double center_y = reference_pose.pose.position.y;
  const std::size_t buffer_size = config.yaw_bins * config.z_bins;
  std::vector<float> nearest_depth(
    buffer_size, static_cast<float>(config.max_distance));

  const auto bin_for = [&](const pcl::PointXYZ & point, std::size_t * bin) {
      const double dx = point.x - center_x;
      const double dy = point.y - center_y;
      const double distance = std::hypot(dx, dy);
      if (distance > config.max_distance || point.z < config.min_z || point.z > config.max_z) {
        return false;
      }
      double angle = std::atan2(dy, dx);
      if (angle < 0.0) {
        angle += 2.0 * M_PI;
      }
      const auto yaw_index = std::min(
        config.yaw_bins - 1,
        static_cast<std::size_t>(angle / (2.0 * M_PI) * config.yaw_bins));
      const auto z_index = std::min(
        config.z_bins - 1,
        static_cast<std::size_t>((point.z - config.min_z) / span_z * config.z_bins));
      *bin = yaw_index * config.z_bins + z_index;
      return true;
    };

  for (const auto & point : prior_map->points) {
    std::size_t bin = 0;
    if (bin_for(point, &bin)) {
      const float distance = static_cast<float>(
        std::hypot(point.x - center_x, point.y - center_y));
      nearest_depth[bin] = std::min(nearest_depth[bin], distance);
    }
  }

  local_cloud->reserve(prior_map->size());
  for (const auto & point : prior_map->points) {
    std::size_t bin = 0;
    if (!bin_for(point, &bin)) {
      continue;
    }
    const double dx = point.x - center_x;
    const double dy = point.y - center_y;
    const double distance = std::hypot(dx, dy);
    if (distance > nearest_depth[bin] + config.thickness) {
      continue;
    }
    pcl::PointXYZ local;
    local.x = static_cast<float>(dx * cosine + dy * sine);
    local.y = static_cast<float>(-dx * sine + dy * cosine);
    local.z = point.z;
    local_cloud->push_back(local);
  }
  local_cloud->width = static_cast<std::uint32_t>(local_cloud->size());
  local_cloud->height = 1;
  local_cloud->is_dense = prior_map->is_dense;
  return local_cloud;
}

PointCloud::Ptr TransformLocalCloudToMap(
  const PointCloud::ConstPtr & local_cloud,
  const geometry_msgs::msg::PoseStamped & map_pose)
{
  auto transformed = std::make_shared<PointCloud>();
  if (!local_cloud || !IsFinitePose(map_pose)) {
    return transformed;
  }
  const double yaw = YawFromPose(map_pose.pose);
  const double cosine = std::cos(yaw);
  const double sine = std::sin(yaw);
  transformed->reserve(local_cloud->size());
  for (const auto & point : local_cloud->points) {
    pcl::PointXYZ map_point;
    map_point.x = static_cast<float>(
      map_pose.pose.position.x + point.x * cosine - point.y * sine);
    map_point.y = static_cast<float>(
      map_pose.pose.position.y + point.x * sine + point.y * cosine);
    map_point.z = static_cast<float>(map_pose.pose.position.z + point.z);
    transformed->push_back(map_point);
  }
  transformed->width = static_cast<std::uint32_t>(transformed->size());
  transformed->height = 1;
  transformed->is_dense = local_cloud->is_dense;
  return transformed;
}

sensor_msgs::msg::PointCloud2 ToPointCloud2(
  const PointCloud & cloud,
  const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp)
{
  sensor_msgs::msg::PointCloud2 message;
  pcl::toROSMsg(cloud, message);
  message.header.frame_id = frame_id;
  message.header.stamp = stamp;
  return message;
}

}  // namespace nautilus_location

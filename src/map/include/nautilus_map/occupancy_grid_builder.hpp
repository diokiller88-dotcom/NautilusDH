#pragma once

#include <memory>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace nautilus_map
{

struct OccupancyGridConfig
{
  double resolution{0.05};
  double min_z{0.10};
  double max_z{1.50};
  std::string frame_id{"map"};
};

enum class BuildStatus
{
  kSuccess,
  kNotImplemented,
  kInvalidInput,
  kFailure
};

const char * ToString(BuildStatus status);

class OccupancyGridBuilder
{
public:
  using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

  virtual ~OccupancyGridBuilder() = default;
  virtual std::string Name() const = 0;
  virtual BuildStatus Build(
    const PointCloud::ConstPtr & cloud,
    const builtin_interfaces::msg::Time & stamp,
    const OccupancyGridConfig & config,
    nav_msgs::msg::OccupancyGrid * output) = 0;
};

// Deliberately contains no point-cloud-to-occupancy-grid algorithm.
class InterfaceOnlyOccupancyGridBuilder final : public OccupancyGridBuilder
{
public:
  std::string Name() const override;
  BuildStatus Build(
    const PointCloud::ConstPtr & cloud,
    const builtin_interfaces::msg::Time & stamp,
    const OccupancyGridConfig & config,
    nav_msgs::msg::OccupancyGrid * output) override;
};

}  // namespace nautilus_map

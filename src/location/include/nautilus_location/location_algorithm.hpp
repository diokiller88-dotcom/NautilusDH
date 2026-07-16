#pragma once

#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace nautilus_location
{

using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

struct LocationRequest
{
  PointCloud::ConstPtr prior_map;
  PointCloud::ConstPtr query_cloud;
  geometry_msgs::msg::PoseStamped initial_pose;
};

struct LocationResult
{
  geometry_msgs::msg::PoseStamped final_pose;
};

enum class LocationStatus
{
  kSuccess,
  kNotImplemented,
  kInvalidInput,
  kNoMatch,
  kFailure
};

const char * ToString(LocationStatus status);

class LocationAlgorithm
{
public:
  virtual ~LocationAlgorithm() = default;
  virtual std::string Name() const = 0;
  virtual void Reset() = 0;
  virtual LocationStatus Locate(
    const LocationRequest & request,
    LocationResult * output) = 0;
};

// Teaching placeholder. No descriptor search, ICP/GICP, scan matching, or
// pose optimization is implemented.
class InterfaceOnlyLocationAlgorithm final : public LocationAlgorithm
{
public:
  std::string Name() const override;
  void Reset() override;
  LocationStatus Locate(
    const LocationRequest & request,
    LocationResult * output) override;
};

}  // namespace nautilus_location

#include "nautilus_map/occupancy_grid_builder.hpp"

namespace nautilus_map
{

const char * ToString(const BuildStatus status)
{
  switch (status) {
    case BuildStatus::kSuccess:
      return "success";
    case BuildStatus::kNotImplemented:
      return "not_implemented";
    case BuildStatus::kInvalidInput:
      return "invalid_input";
    case BuildStatus::kFailure:
      return "failure";
  }
  return "unknown";
}

std::string InterfaceOnlyOccupancyGridBuilder::Name() const
{
  return "interface_only";
}

BuildStatus InterfaceOnlyOccupancyGridBuilder::Build(
  const PointCloud::ConstPtr & cloud,
  const builtin_interfaces::msg::Time &,
  const OccupancyGridConfig & config,
  nav_msgs::msg::OccupancyGrid * output)
{
  if (!cloud || cloud->empty() || output == nullptr || config.resolution <= 0.0 ||
    config.min_z > config.max_z)
  {
    return BuildStatus::kInvalidInput;
  }

  return BuildStatus::kNotImplemented;
}

}  // namespace nautilus_map

#include "nautilus_location/location_algorithm.hpp"

#include "nautilus_location/pose_tools.hpp"

namespace nautilus_location
{

const char * ToString(const LocationStatus status)
{
  switch (status) {
    case LocationStatus::kSuccess:
      return "success";
    case LocationStatus::kNotImplemented:
      return "not_implemented";
    case LocationStatus::kInvalidInput:
      return "invalid_input";
    case LocationStatus::kNoMatch:
      return "no_match";
    case LocationStatus::kFailure:
      return "failure";
  }
  return "unknown";
}

std::string InterfaceOnlyLocationAlgorithm::Name() const
{
  return "interface_only";
}

void InterfaceOnlyLocationAlgorithm::Reset()
{
}

LocationStatus InterfaceOnlyLocationAlgorithm::Locate(
  const LocationRequest & request,
  LocationResult * output)
{
  if (!request.prior_map || request.prior_map->empty() ||
    !request.query_cloud || request.query_cloud->empty() || output == nullptr ||
    !IsFinitePose(request.initial_pose) || request.initial_pose.header.frame_id.empty())
  {
    return LocationStatus::kInvalidInput;
  }

  return LocationStatus::kNotImplemented;
}

}  // namespace nautilus_location

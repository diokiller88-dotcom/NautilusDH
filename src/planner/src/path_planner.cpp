#include "nautilus_planner/path_planner.hpp"

namespace nautilus_planner
{

const char * ToString(const PlanStatus status)
{
  switch (status) {
    case PlanStatus::kSuccess:
      return "success";
    case PlanStatus::kNotImplemented:
      return "not_implemented";
    case PlanStatus::kInvalidInput:
      return "invalid_input";
    case PlanStatus::kNoPath:
      return "no_path";
    case PlanStatus::kFailure:
      return "failure";
  }
  return "unknown";
}

std::string InterfaceOnlyPathPlanner::Name() const
{
  return "interface_only";
}

PlanStatus InterfaceOnlyPathPlanner::Plan(
  const PlanRequest & request,
  nav_msgs::msg::Path * output)
{
  const auto expected_map_size =
    static_cast<std::size_t>(request.map.info.width) *
    static_cast<std::size_t>(request.map.info.height);
  if (output == nullptr || request.map.info.width == 0 || request.map.info.height == 0 ||
    request.map.info.resolution <= 0.0F || request.map.data.size() != expected_map_size ||
    request.start.header.frame_id.empty() || request.goal.header.frame_id.empty())
  {
    return PlanStatus::kInvalidInput;
  }

  return PlanStatus::kNotImplemented;
}

}  // namespace nautilus_planner

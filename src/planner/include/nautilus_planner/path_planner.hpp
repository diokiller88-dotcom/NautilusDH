#pragma once

#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>

namespace nautilus_planner
{

struct PlanRequest
{
  nav_msgs::msg::OccupancyGrid map;
  geometry_msgs::msg::PoseStamped start;
  geometry_msgs::msg::PoseStamped goal;
};

enum class PlanStatus
{
  kSuccess,
  kNotImplemented,
  kInvalidInput,
  kNoPath,
  kFailure
};

const char * ToString(PlanStatus status);

class PathPlanner
{
public:
  virtual ~PathPlanner() = default;
  virtual std::string Name() const = 0;
  virtual PlanStatus Plan(const PlanRequest & request, nav_msgs::msg::Path * output) = 0;
};

// Teaching placeholder. No A*, Dijkstra, JPS, sampling, smoothing, or other
// path-search/planning algorithm is implemented here.
class InterfaceOnlyPathPlanner final : public PathPlanner
{
public:
  std::string Name() const override;
  PlanStatus Plan(const PlanRequest & request, nav_msgs::msg::Path * output) override;
};

}  // namespace nautilus_planner

#include <gtest/gtest.h>

#include "nautilus_planner/path_planner.hpp"

namespace
{

nautilus_planner::PlanRequest MakeValidRequest()
{
  nautilus_planner::PlanRequest request;
  request.map.header.frame_id = "map";
  request.map.info.width = 2;
  request.map.info.height = 2;
  request.map.info.resolution = 0.05F;
  request.map.data = {0, 0, 0, 0};
  request.start.header.frame_id = "map";
  request.goal.header.frame_id = "map";
  request.goal.pose.position.x = 1.0;
  return request;
}

TEST(InterfaceOnlyPathPlanner, ReturnsNotImplementedForValidRequest)
{
  nautilus_planner::InterfaceOnlyPathPlanner planner;
  auto request = MakeValidRequest();
  nav_msgs::msg::Path path;

  EXPECT_EQ(planner.Name(), "interface_only");
  EXPECT_EQ(
    planner.Plan(request, &path),
    nautilus_planner::PlanStatus::kNotImplemented);
  EXPECT_TRUE(path.poses.empty());
}

TEST(InterfaceOnlyPathPlanner, RejectsInvalidRequest)
{
  nautilus_planner::InterfaceOnlyPathPlanner planner;
  nautilus_planner::PlanRequest request;
  nav_msgs::msg::Path path;
  EXPECT_EQ(
    planner.Plan(request, &path),
    nautilus_planner::PlanStatus::kInvalidInput);
  EXPECT_EQ(
    planner.Plan(MakeValidRequest(), nullptr),
    nautilus_planner::PlanStatus::kInvalidInput);
}

}  // namespace

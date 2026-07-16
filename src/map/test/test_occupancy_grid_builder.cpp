#include <memory>

#include <gtest/gtest.h>

#include "nautilus_map/occupancy_grid_builder.hpp"

namespace
{

TEST(InterfaceOnlyOccupancyGridBuilder, ReturnsNotImplementedForValidInput)
{
  nautilus_map::InterfaceOnlyOccupancyGridBuilder builder;
  auto cloud = std::make_shared<nautilus_map::OccupancyGridBuilder::PointCloud>();
  cloud->push_back(pcl::PointXYZ(1.0F, 2.0F, 0.5F));
  nautilus_map::OccupancyGridConfig config;
  builtin_interfaces::msg::Time stamp;
  nav_msgs::msg::OccupancyGrid output;

  EXPECT_EQ(builder.Name(), "interface_only");
  EXPECT_EQ(
    builder.Build(cloud, stamp, config, &output),
    nautilus_map::BuildStatus::kNotImplemented);
}

TEST(InterfaceOnlyOccupancyGridBuilder, RejectsInvalidInput)
{
  nautilus_map::InterfaceOnlyOccupancyGridBuilder builder;
  nautilus_map::OccupancyGridConfig config;
  builtin_interfaces::msg::Time stamp;
  nav_msgs::msg::OccupancyGrid output;

  EXPECT_EQ(
    builder.Build(nullptr, stamp, config, &output),
    nautilus_map::BuildStatus::kInvalidInput);
}

}  // namespace

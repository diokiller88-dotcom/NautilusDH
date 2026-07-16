#include <memory>

#include <gtest/gtest.h>

#include "nautilus_location/location_algorithm.hpp"
#include "nautilus_location/pose_tools.hpp"

namespace
{

TEST(InterfaceOnlyLocationAlgorithm, ReturnsNotImplementedForValidInput)
{
  nautilus_location::InterfaceOnlyLocationAlgorithm algorithm;
  nautilus_location::LocationRequest request;
  auto prior_map = std::make_shared<nautilus_location::PointCloud>();
  auto query_cloud = std::make_shared<nautilus_location::PointCloud>();
  prior_map->push_back(pcl::PointXYZ(1.0F, 0.0F, 0.5F));
  query_cloud->push_back(pcl::PointXYZ(1.0F, 0.0F, 0.5F));
  request.prior_map = prior_map;
  request.query_cloud = query_cloud;
  request.initial_pose.header.frame_id = "map";
  nautilus_location::SetPoseYaw(0.0, &request.initial_pose.pose);
  nautilus_location::LocationResult output;

  EXPECT_EQ(algorithm.Name(), "interface_only");
  EXPECT_EQ(
    algorithm.Locate(request, &output),
    nautilus_location::LocationStatus::kNotImplemented);
}

TEST(InterfaceOnlyLocationAlgorithm, RejectsInvalidInput)
{
  nautilus_location::InterfaceOnlyLocationAlgorithm algorithm;
  nautilus_location::LocationRequest request;
  nautilus_location::LocationResult output;
  EXPECT_EQ(
    algorithm.Locate(request, &output),
    nautilus_location::LocationStatus::kInvalidInput);
}

}  // namespace

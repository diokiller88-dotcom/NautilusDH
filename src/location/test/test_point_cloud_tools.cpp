#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gtest/gtest.h>

#include "nautilus_location/point_cloud_tools.hpp"
#include "nautilus_location/pose_tools.hpp"

namespace
{

TEST(PointCloudTools, LoadsMigratedPriorMap)
{
  const auto path =
    std::filesystem::path(ament_index_cpp::get_package_share_directory("data")) /
    "pcd" / "1.pcd";
  nautilus_location::PointCloud cloud;
  std::string error_message;
  ASSERT_TRUE(
    nautilus_location::LoadPriorPcd(path.string(), &cloud, &error_message)) << error_message;
  EXPECT_FALSE(cloud.empty());
}

TEST(PointCloudTools, ConvertsFiniteLivoxPoints)
{
  livox_ros_driver2::msg::CustomMsg message;
  message.points.resize(2);
  message.points[0].x = 1.0F;
  message.points[0].y = 2.0F;
  message.points[0].z = 3.0F;
  message.points[1].x = std::numeric_limits<float>::quiet_NaN();
  nautilus_location::PointCloud cloud;
  ASSERT_TRUE(nautilus_location::ConvertLivoxToPointCloud(message, &cloud));
  ASSERT_EQ(cloud.size(), 1U);
  EXPECT_FLOAT_EQ(cloud.front().x, 1.0F);
}

TEST(PointCloudTools, ExtractsNearestSurfaceAndUsesReferenceYaw)
{
  auto prior = std::make_shared<nautilus_location::PointCloud>();
  prior->push_back(pcl::PointXYZ(2.0F, 0.0F, 0.5F));
  prior->push_back(pcl::PointXYZ(3.0F, 0.0F, 0.5F));
  prior->push_back(pcl::PointXYZ(0.0F, 2.0F, 0.5F));
  prior->push_back(pcl::PointXYZ(20.0F, 0.0F, 0.5F));

  geometry_msgs::msg::PoseStamped reference;
  reference.header.frame_id = "map";
  nautilus_location::SetPoseYaw(M_PI_2, &reference.pose);
  nautilus_location::SurfaceSamplingConfig config;
  config.max_distance = 10.0;
  config.min_z = 0.0;
  config.max_z = 1.0;
  config.thickness = 0.1;
  config.yaw_bins = 4;
  config.z_bins = 1;

  const auto local = nautilus_location::ExtractSurfaceCloud(prior, reference, config);
  ASSERT_EQ(local->size(), 2U);
  EXPECT_NEAR(local->points[0].x, 0.0F, 1e-5F);
  EXPECT_NEAR(local->points[0].y, -2.0F, 1e-5F);
}

TEST(PointCloudTools, TransformsLocalCloudAtPose)
{
  auto local = std::make_shared<nautilus_location::PointCloud>();
  local->push_back(pcl::PointXYZ(1.0F, 0.0F, 0.5F));
  geometry_msgs::msg::PoseStamped pose;
  pose.pose.position.x = 2.0;
  pose.pose.position.y = 3.0;
  nautilus_location::SetPoseYaw(M_PI_2, &pose.pose);

  const auto map = nautilus_location::TransformLocalCloudToMap(local, pose);
  ASSERT_EQ(map->size(), 1U);
  EXPECT_NEAR(map->front().x, 2.0F, 1e-5F);
  EXPECT_NEAR(map->front().y, 4.0F, 1e-5F);
}

}  // namespace

#include <filesystem>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gtest/gtest.h>

#include "nautilus_map/point_cloud_io.hpp"

namespace
{

TEST(PointCloudIo, LoadsMigratedPcdIntoPclPointCloud)
{
  const auto pcd_path =
    std::filesystem::path(ament_index_cpp::get_package_share_directory("data")) /
    "pcd" / "1.pcd";
  nautilus_map::PointCloud cloud;
  std::string error_message;

  ASSERT_TRUE(
    nautilus_map::LoadPcdFile(pcd_path.string(), &cloud, &error_message)) <<
    error_message;
  EXPECT_FALSE(cloud.empty());
  EXPECT_EQ(cloud.width * cloud.height, cloud.size());
}

TEST(PointCloudIo, RejectsMissingPcd)
{
  nautilus_map::PointCloud cloud;
  EXPECT_FALSE(
    nautilus_map::LoadPcdFile("/path/that/does/not/exist.pcd", &cloud));
}

}  // namespace

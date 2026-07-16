#include <filesystem>
#include <fstream>
#include <string>

#include <gtest/gtest.h>

#include "nautilus_planner/pgm_map_loader.hpp"

namespace
{

TEST(PgmMapLoader, LoadsBinaryPgmAndRestoresOccupancyGridOrientation)
{
  const auto path =
    std::filesystem::temp_directory_path() / "nautilus_planner_binary_test.pgm";
  {
    std::ofstream stream(path, std::ios::binary | std::ios::trunc);
    stream << "P5\n# test map\n2 2\n255\n";
    const char pixels[] = {
      static_cast<char>(205), static_cast<char>(205),
      static_cast<char>(254), static_cast<char>(0)};
    stream.write(pixels, 4);
  }

  nautilus_planner::PgmMapConfig config;
  config.resolution = 0.10;
  config.origin_x = -1.0;
  config.origin_y = -2.0;
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 42;
  nav_msgs::msg::OccupancyGrid grid;
  std::string error_message;

  ASSERT_TRUE(
    nautilus_planner::LoadPgmAsOccupancyGrid(
      path.string(), config, stamp, &grid, &error_message)) << error_message;
  EXPECT_EQ(grid.info.width, 2U);
  EXPECT_EQ(grid.info.height, 2U);
  EXPECT_FLOAT_EQ(grid.info.resolution, 0.10F);
  EXPECT_DOUBLE_EQ(grid.info.origin.position.x, -1.0);
  EXPECT_DOUBLE_EQ(grid.info.origin.position.y, -2.0);
  EXPECT_EQ(grid.header.frame_id, "map");
  EXPECT_EQ(grid.header.stamp.sec, 42);
  ASSERT_EQ(grid.data.size(), 4U);
  EXPECT_EQ(grid.data[0], 0);
  EXPECT_EQ(grid.data[1], 100);
  EXPECT_EQ(grid.data[2], -1);
  EXPECT_EQ(grid.data[3], -1);

  std::filesystem::remove(path);
}

TEST(PgmMapLoader, LoadsAsciiPgm)
{
  const auto path =
    std::filesystem::temp_directory_path() / "nautilus_planner_ascii_test.pgm";
  {
    std::ofstream stream(path, std::ios::trunc);
    stream << "P2\n2 1\n255\n0 254\n";
  }

  nautilus_planner::PgmMapConfig config;
  nav_msgs::msg::OccupancyGrid grid;
  builtin_interfaces::msg::Time stamp;
  ASSERT_TRUE(nautilus_planner::LoadPgmAsOccupancyGrid(
    path.string(), config, stamp, &grid));
  ASSERT_EQ(grid.data.size(), 2U);
  EXPECT_EQ(grid.data[0], 100);
  EXPECT_EQ(grid.data[1], 0);
  std::filesystem::remove(path);
}

TEST(PgmMapLoader, RejectsMissingOrMalformedFile)
{
  nautilus_planner::PgmMapConfig config;
  nav_msgs::msg::OccupancyGrid grid;
  builtin_interfaces::msg::Time stamp;
  EXPECT_FALSE(nautilus_planner::LoadPgmAsOccupancyGrid(
    "/not/a/real/map.pgm", config, stamp, &grid));
}

}  // namespace

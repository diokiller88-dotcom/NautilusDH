#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "nautilus_map/pgm_writer.hpp"

namespace
{

TEST(PgmWriter, WritesBinaryPgmAndFlipsOccupancyGridVertically)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = 2;
  grid.info.height = 2;
  grid.info.resolution = 0.05F;
  grid.data = {0, 100, -1, 50};

  const auto path =
    std::filesystem::temp_directory_path() / "nautilus_map_test.pgm";
  std::string error_message;
  ASSERT_TRUE(
    nautilus_map::SaveOccupancyGridAsPgm(grid, path.string(), &error_message)) <<
    error_message;

  std::ifstream stream(path, std::ios::binary);
  ASSERT_TRUE(stream.is_open());
  const std::vector<std::uint8_t> bytes{
    std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
  const std::string marker = "\n255\n";
  const auto marker_position = std::search(
    bytes.begin(), bytes.end(), marker.begin(), marker.end());
  ASSERT_NE(marker_position, bytes.end());
  const auto pixel_begin = marker_position + static_cast<std::ptrdiff_t>(marker.size());
  ASSERT_EQ(std::distance(pixel_begin, bytes.end()), 4);
  EXPECT_EQ(pixel_begin[0], 205);
  EXPECT_EQ(pixel_begin[1], 205);
  EXPECT_EQ(pixel_begin[2], 254);
  EXPECT_EQ(pixel_begin[3], 0);

  std::filesystem::remove(path);
}

TEST(PgmWriter, RejectsMalformedGrid)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = 2;
  grid.info.height = 2;
  grid.data = {0};
  EXPECT_FALSE(
    nautilus_map::SaveOccupancyGridAsPgm(grid, "/tmp/invalid_map.pgm"));
}

}  // namespace

#pragma once

#include <cstdint>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

namespace nautilus_planner
{

struct PgmMapConfig
{
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_yaw{0.0};
  std::string frame_id{"map"};
  std::uint8_t occupied_pixel_threshold{65};
  std::uint8_t free_pixel_threshold{250};
};

bool LoadPgmAsOccupancyGrid(
  const std::string & path,
  const PgmMapConfig & config,
  const builtin_interfaces::msg::Time & stamp,
  nav_msgs::msg::OccupancyGrid * output,
  std::string * error_message = nullptr);

}  // namespace nautilus_planner

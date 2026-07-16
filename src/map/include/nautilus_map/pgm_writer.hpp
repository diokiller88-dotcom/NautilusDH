#pragma once

#include <string>

#include <nav_msgs/msg/occupancy_grid.hpp>

namespace nautilus_map
{

bool SaveOccupancyGridAsPgm(
  const nav_msgs::msg::OccupancyGrid & grid,
  const std::string & path,
  std::string * error_message = nullptr);

}  // namespace nautilus_map

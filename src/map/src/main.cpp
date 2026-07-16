#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "nautilus_map/map_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<nautilus_map::MapNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("map_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

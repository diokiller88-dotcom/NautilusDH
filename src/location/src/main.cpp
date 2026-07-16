#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "nautilus_location/location_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<nautilus_location::LocationNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("location_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

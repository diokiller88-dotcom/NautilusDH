#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "nautilus_planner/planner_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nautilus_planner::PlannerNode>());
  rclcpp::shutdown();
  return 0;
}

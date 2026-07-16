#pragma once

#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

#include "nautilus_planner/path_planner.hpp"
#include "nautilus_planner/pgm_map_loader.hpp"

namespace nautilus_planner
{

class PlannerNode : public rclcpp::Node
{
public:
  explicit PlannerNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<PathPlanner> planner = nullptr);

private:
  std::string ResolveMapPath(const std::string & path) const;
  bool LoadMap(const std::string & path);
  void InitialPoseCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg);
  void GoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
  void TryPlan();
  bool ValidatePath(const nav_msgs::msg::Path & path) const;

  std::shared_ptr<PathPlanner> planner_;
  nav_msgs::msg::OccupancyGrid map_;
  geometry_msgs::msg::PoseStamped start_;
  geometry_msgs::msg::PoseStamped goal_;
  bool has_map_{false};
  bool has_start_{false};
  bool has_goal_{false};

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    initial_pose_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_subscription_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
};

}  // namespace nautilus_planner

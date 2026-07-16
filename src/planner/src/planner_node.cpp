#include "nautilus_planner/planner_node.hpp"

#include <cmath>
#include <filesystem>
#include <utility>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace nautilus_planner
{

PlannerNode::PlannerNode(
  const rclcpp::NodeOptions & options,
  std::shared_ptr<PathPlanner> planner)
: Node("planner_node", options), planner_(std::move(planner))
{
  if (!planner_) {
    planner_ = std::make_shared<InterfaceOnlyPathPlanner>();
  }

  const auto map_file = declare_parameter<std::string>("map_file", "map.pgm");
  const auto map_topic = declare_parameter<std::string>("map_topic", "map");
  const auto path_topic = declare_parameter<std::string>("path_topic", "planner/path");
  const auto initial_pose_topic =
    declare_parameter<std::string>("initial_pose_topic", "/initialpose");
  const auto goal_topic = declare_parameter<std::string>("goal_topic", "/goal_pose");
  declare_parameter<double>("resolution", 0.05);
  declare_parameter<double>("origin_x", 0.0);
  declare_parameter<double>("origin_y", 0.0);
  declare_parameter<double>("origin_yaw", 0.0);
  declare_parameter<std::string>("frame_id", "map");

  rclcpp::QoS latched_qos(1);
  latched_qos.reliable().transient_local();
  map_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(map_topic, latched_qos);
  path_publisher_ = create_publisher<nav_msgs::msg::Path>(path_topic, latched_qos);

  initial_pose_subscription_ =
    create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    initial_pose_topic, rclcpp::QoS(10),
    std::bind(&PlannerNode::InitialPoseCallback, this, std::placeholders::_1));
  goal_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    goal_topic, rclcpp::QoS(10),
    std::bind(&PlannerNode::GoalCallback, this, std::placeholders::_1));

  const auto resolved_map = ResolveMapPath(map_file);
  LoadMap(resolved_map);

  RCLCPP_INFO(
    get_logger(),
    "Planner interface ready. map='%s', start='%s', goal='%s', path='%s', planner='%s'",
    resolved_map.c_str(), initial_pose_topic.c_str(), goal_topic.c_str(),
    path_topic.c_str(), planner_->Name().c_str());
  RCLCPP_WARN(
    get_logger(),
    "The default path planner is intentionally not implemented; no path will be published until Plan() is implemented.");
}

std::string PlannerNode::ResolveMapPath(const std::string & path) const
{
  const std::filesystem::path input(path);
  if (input.is_absolute() || std::filesystem::exists(input)) {
    return input.string();
  }
  return (
    std::filesystem::path(ament_index_cpp::get_package_share_directory("data")) /
    "occmap" / input).string();
}

bool PlannerNode::LoadMap(const std::string & path)
{
  PgmMapConfig config;
  config.resolution = get_parameter("resolution").as_double();
  config.origin_x = get_parameter("origin_x").as_double();
  config.origin_y = get_parameter("origin_y").as_double();
  config.origin_yaw = get_parameter("origin_yaw").as_double();
  config.frame_id = get_parameter("frame_id").as_string();

  std::string error_message;
  const builtin_interfaces::msg::Time stamp = now();
  if (!LoadPgmAsOccupancyGrid(path, config, stamp, &map_, &error_message)) {
    RCLCPP_ERROR(
      get_logger(),
      "Failed to load planner PGM map: %s. The node will remain alive and wait for a valid map file on restart.",
      error_message.c_str());
    has_map_ = false;
    return false;
  }

  has_map_ = true;
  map_publisher_->publish(map_);
  RCLCPP_INFO(
    get_logger(), "Loaded PGM map: %u x %u cells, resolution %.3f m/cell",
    map_.info.width, map_.info.height, map_.info.resolution);
  return true;
}

void PlannerNode::InitialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
{
  if (!msg) {
    return;
  }
  start_.header = msg->header;
  start_.pose = msg->pose.pose;
  if (start_.header.frame_id.empty() && has_map_) {
    start_.header.frame_id = map_.header.frame_id;
  }
  has_start_ = true;
  RCLCPP_INFO(
    get_logger(), "Received RViz start: (%.3f, %.3f)",
    start_.pose.position.x, start_.pose.position.y);
  TryPlan();
}

void PlannerNode::GoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
{
  if (!msg) {
    return;
  }
  goal_ = *msg;
  if (goal_.header.frame_id.empty() && has_map_) {
    goal_.header.frame_id = map_.header.frame_id;
  }
  has_goal_ = true;
  RCLCPP_INFO(
    get_logger(), "Received RViz goal: (%.3f, %.3f)",
    goal_.pose.position.x, goal_.pose.position.y);
  TryPlan();
}

void PlannerNode::TryPlan()
{
  if (!has_map_ || !has_start_ || !has_goal_) {
    return;
  }
  if (start_.header.frame_id != map_.header.frame_id ||
    goal_.header.frame_id != map_.header.frame_id)
  {
    RCLCPP_ERROR(
      get_logger(), "Start and goal must use map frame '%s'",
      map_.header.frame_id.c_str());
    return;
  }

  PlanRequest request;
  request.map = map_;
  request.start = start_;
  request.goal = goal_;

  nav_msgs::msg::Path path;
  const auto status = planner_->Plan(request, &path);
  if (status != PlanStatus::kSuccess) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Path planner '%s' returned '%s'; no path was published",
      planner_->Name().c_str(), ToString(status));
    return;
  }
  if (!ValidatePath(path)) {
    RCLCPP_ERROR(get_logger(), "Path planner returned an invalid path");
    return;
  }
  if (path.header.frame_id.empty()) {
    path.header.frame_id = map_.header.frame_id;
  }
  if (path.header.stamp.sec == 0 && path.header.stamp.nanosec == 0) {
    path.header.stamp = now();
  }
  path_publisher_->publish(path);
}

bool PlannerNode::ValidatePath(const nav_msgs::msg::Path & path) const
{
  if (path.poses.empty()) {
    return false;
  }
  for (const auto & pose : path.poses) {
    if (!std::isfinite(pose.pose.position.x) || !std::isfinite(pose.pose.position.y)) {
      return false;
    }
  }
  return true;
}

}  // namespace nautilus_planner

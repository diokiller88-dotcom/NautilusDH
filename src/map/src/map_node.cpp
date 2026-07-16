#include "nautilus_map/map_node.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <stdexcept>
#include <utility>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "nautilus_map/pgm_writer.hpp"

namespace nautilus_map
{

MapNode::MapNode(
  const rclcpp::NodeOptions & options,
  std::shared_ptr<OccupancyGridBuilder> builder)
: Node("map_node", options),
  builder_(std::move(builder)),
  mode_(ParseMode(declare_parameter<std::string>("mode", "offline"))),
  save_pgm_(declare_parameter<bool>("save_pgm", true))
{
  if (!builder_) {
    builder_ = std::make_shared<InterfaceOnlyOccupancyGridBuilder>();
  }

  config_.resolution = declare_parameter<double>("resolution", 0.05);
  config_.min_z = declare_parameter<double>("min_z", 0.10);
  config_.max_z = declare_parameter<double>("max_z", 1.50);
  config_.frame_id = declare_parameter<std::string>("frame_id", "map");

  const auto input_cloud_topic =
    declare_parameter<std::string>("input_cloud_topic", "cloud_registered");
  const auto output_map_topic =
    declare_parameter<std::string>("output_map_topic", "map");
  const auto pcd_file = declare_parameter<std::string>("pcd_file", "1.pcd");
  output_pgm_path_ = ResolveOutputPgmPath(
    declare_parameter<std::string>("output_pgm_file", "map.pgm"));

  rclcpp::QoS map_qos(1);
  map_qos.reliable().transient_local();
  map_publisher_ =
    create_publisher<nav_msgs::msg::OccupancyGrid>(output_map_topic, map_qos);

  if (mode_ == InputMode::kOnline) {
    cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_cloud_topic,
      rclcpp::SensorDataQoS(),
      std::bind(&MapNode::OnlineCloudCallback, this, std::placeholders::_1));
    RCLCPP_INFO(
      get_logger(),
      "Map interface ready in online mode. input='%s', output='%s', builder='%s'",
      input_cloud_topic.c_str(), output_map_topic.c_str(), builder_->Name().c_str());
  } else {
    const auto resolved_pcd = ResolvePcdPath(pcd_file);
    RCLCPP_INFO(
      get_logger(),
      "Map interface ready in offline mode. pcd='%s', output='%s', builder='%s'",
      resolved_pcd.c_str(), output_map_topic.c_str(), builder_->Name().c_str());
    LoadOfflineMap(resolved_pcd);
  }

  RCLCPP_WARN(
    get_logger(),
    "The default point-cloud-to-occupancy-grid builder is intentionally not implemented; no map or PGM will be produced until Build() is implemented.");
}

MapNode::InputMode MapNode::ParseMode(const std::string & mode)
{
  std::string normalized = mode;
  std::transform(
    normalized.begin(), normalized.end(), normalized.begin(),
    [](const unsigned char value) {return static_cast<char>(std::tolower(value));});

  if (normalized == "online") {
    return InputMode::kOnline;
  }
  if (normalized == "offline") {
    return InputMode::kOffline;
  }
  throw std::invalid_argument("map mode must be 'online' or 'offline', got: " + mode);
}

std::string MapNode::ResolvePcdPath(const std::string & path) const
{
  const std::filesystem::path input(path);
  if (input.is_absolute() || std::filesystem::exists(input)) {
    return input.string();
  }
  return (
    std::filesystem::path(ament_index_cpp::get_package_share_directory("data")) /
    "pcd" / input).string();
}

std::string MapNode::ResolveOutputPgmPath(const std::string & path) const
{
  std::filesystem::path output(path);
  if (!output.is_absolute()) {
    output = std::filesystem::path(
      ament_index_cpp::get_package_share_directory("data")) / "occmap" / output;
  }
  if (output.extension() != ".pgm") {
    output.replace_extension(".pgm");
  }
  return output.string();
}

void MapNode::LoadOfflineMap(const std::string & path)
{
  auto cloud = std::make_shared<PointCloud>();
  std::string error_message;
  if (!LoadPcdFile(path, cloud.get(), &error_message)) {
    RCLCPP_ERROR(get_logger(), "Offline PCD load failed: %s", error_message.c_str());
    return;
  }

  RCLCPP_INFO(get_logger(), "Loaded offline PCD with %zu points", cloud->size());
  const builtin_interfaces::msg::Time stamp = now();
  ProcessPointCloud(cloud, stamp);
}

void MapNode::OnlineCloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  auto cloud = std::make_shared<PointCloud>();
  std::string error_message;
  if (!msg || !ConvertPointCloud2(*msg, cloud.get(), &error_message)) {
    RCLCPP_WARN(get_logger(), "Online PointCloud2 conversion failed: %s", error_message.c_str());
    return;
  }
  ProcessPointCloud(cloud, msg->header.stamp);
}

void MapNode::ProcessPointCloud(
  const PointCloud::ConstPtr & cloud,
  const builtin_interfaces::msg::Time & stamp)
{
  nav_msgs::msg::OccupancyGrid grid;
  const auto status = builder_->Build(cloud, stamp, config_, &grid);
  if (status != BuildStatus::kSuccess) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Occupancy-grid builder '%s' returned '%s'; no map was published or saved",
      builder_->Name().c_str(), ToString(status));
    return;
  }

  if (grid.header.frame_id.empty()) {
    grid.header.frame_id = config_.frame_id;
  }
  if (grid.header.stamp.sec == 0 && grid.header.stamp.nanosec == 0) {
    grid.header.stamp = stamp;
  }
  if (!ValidateGrid(grid)) {
    RCLCPP_ERROR(get_logger(), "Builder returned an invalid OccupancyGrid");
    return;
  }

  map_publisher_->publish(grid);
  if (save_pgm_) {
    std::string error_message;
    if (SaveOccupancyGridAsPgm(grid, output_pgm_path_, &error_message)) {
      RCLCPP_INFO(get_logger(), "Saved occupancy map to %s", output_pgm_path_.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "PGM save failed: %s", error_message.c_str());
    }
  }
}

bool MapNode::ValidateGrid(const nav_msgs::msg::OccupancyGrid & grid) const
{
  const auto expected_size =
    static_cast<std::size_t>(grid.info.width) * static_cast<std::size_t>(grid.info.height);
  return grid.info.width > 0 && grid.info.height > 0 && grid.info.resolution > 0.0 &&
         grid.data.size() == expected_size;
}

}  // namespace nautilus_map

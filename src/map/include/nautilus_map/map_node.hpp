#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "nautilus_map/occupancy_grid_builder.hpp"
#include "nautilus_map/point_cloud_io.hpp"

namespace nautilus_map
{

class MapNode : public rclcpp::Node
{
public:
  explicit MapNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<OccupancyGridBuilder> builder = nullptr);

private:
  enum class InputMode
  {
    kOnline,
    kOffline
  };

  static InputMode ParseMode(const std::string & mode);
  std::string ResolvePcdPath(const std::string & path) const;
  std::string ResolveOutputPgmPath(const std::string & path) const;
  void LoadOfflineMap(const std::string & path);
  void OnlineCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void ProcessPointCloud(
    const PointCloud::ConstPtr & cloud,
    const builtin_interfaces::msg::Time & stamp);
  bool ValidateGrid(const nav_msgs::msg::OccupancyGrid & grid) const;

  std::shared_ptr<OccupancyGridBuilder> builder_;
  InputMode mode_;
  OccupancyGridConfig config_;
  bool save_pgm_;
  std::string output_pgm_path_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_publisher_;
};

}  // namespace nautilus_map

#pragma once

#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "nautilus_location/location_algorithm.hpp"
#include "nautilus_location/point_cloud_tools.hpp"

namespace nautilus_location
{

class LocationNode : public rclcpp::Node
{
public:
  explicit LocationNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<LocationAlgorithm> algorithm = nullptr);

private:
  enum class Mode
  {
    kOnline,
    kOffline
  };

  static Mode ParseMode(const std::string & mode);
  std::string ResolvePcdPath(const std::string & path) const;
  void InitialPoseCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg);
  void LivoxCallback(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg);
  void RunLocation(
    const PointCloud::ConstPtr & query_cloud,
    const builtin_interfaces::msg::Time & stamp);
  void PublishInitialAndReference();
  void PublishMarkers();
  void PublishQueryCloud(
    const PointCloud::ConstPtr & query_cloud,
    const geometry_msgs::msg::PoseStamped & pose,
    const builtin_interfaces::msg::Time & stamp,
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & publisher);

  visualization_msgs::msg::Marker MakePoseArrow(
    int id,
    const std::string & name,
    const geometry_msgs::msg::PoseStamped & pose,
    float red,
    float green,
    float blue) const;
  visualization_msgs::msg::Marker MakePoseLabel(
    int id,
    const std::string & name,
    const geometry_msgs::msg::PoseStamped & pose,
    float red,
    float green,
    float blue) const;

  Mode mode_;
  std::shared_ptr<LocationAlgorithm> algorithm_;
  PointCloud::Ptr prior_map_;
  SurfaceSamplingConfig sampling_config_;
  std::string frame_id_;
  std::string sensor_frame_id_;
  double offset_x_;
  double offset_y_;
  double offset_yaw_;
  geometry_msgs::msg::PoseStamped initial_pose_;
  geometry_msgs::msg::PoseStamped reference_pose_;
  geometry_msgs::msg::PoseStamped final_pose_;
  bool has_initial_pose_{false};
  bool has_reference_pose_{false};
  bool has_final_pose_{false};

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    initial_pose_subscription_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr livox_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr prior_map_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr query_cloud_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_cloud_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr initial_pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr reference_pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr final_pose_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
};

}  // namespace nautilus_location

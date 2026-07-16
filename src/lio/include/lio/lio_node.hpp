#pragma once

#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "lio/lio_algorithm.hpp"
#include "lio/measurement_synchronizer.hpp"

namespace lio
{

class LioNode : public rclcpp::Node
{
public:
  explicit LioNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<LioAlgorithm> algorithm = nullptr);

private:
  void ImuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void LidarCallback(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg);
  void ProcessReadyMeasurements();
  void PublishOutput(
    const LioInput & input,
    LioOutput output);

  std::shared_ptr<LioAlgorithm> algorithm_;
  MeasurementSynchronizer synchronizer_;
  std::mutex buffer_mutex_;
  std::mutex process_mutex_;

  std::string odom_frame_id_;
  std::string base_frame_id_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar_subscription_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
};

}  // namespace lio

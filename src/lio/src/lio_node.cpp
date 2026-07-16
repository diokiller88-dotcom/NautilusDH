#include "lio/lio_node.hpp"

#include <algorithm>
#include <cstdint>
#include <utility>

namespace lio
{

LioNode::LioNode(
  const rclcpp::NodeOptions & options,
  std::shared_ptr<LioAlgorithm> algorithm)
: Node("lio_node", options),
  algorithm_(std::move(algorithm)),
  synchronizer_(
    static_cast<std::size_t>(std::max(
      std::int64_t{1},
      declare_parameter<std::int64_t>("max_imu_buffer_size", 4000))),
    static_cast<std::size_t>(std::max(
      std::int64_t{1},
      declare_parameter<std::int64_t>("max_lidar_buffer_size", 10))))
{
  if (!algorithm_) {
    algorithm_ = std::make_shared<InterfaceOnlyLioAlgorithm>();
  }

  const auto lidar_topic =
    declare_parameter<std::string>("input_lidar_topic", "livox/lidar");
  const auto imu_topic =
    declare_parameter<std::string>("input_imu_topic", "livox/imu");
  const auto odometry_topic =
    declare_parameter<std::string>("output_odometry_topic", "aft_mapped_to_init");
  const auto cloud_topic =
    declare_parameter<std::string>("output_cloud_topic", "cloud_registered");
  odom_frame_id_ = declare_parameter<std::string>("odom_frame_id", "camera_init");
  base_frame_id_ = declare_parameter<std::string>("base_frame_id", "aft_mapped");

  odometry_publisher_ =
    create_publisher<nav_msgs::msg::Odometry>(odometry_topic, rclcpp::QoS(20));
  cloud_publisher_ =
    create_publisher<sensor_msgs::msg::PointCloud2>(cloud_topic, rclcpp::SensorDataQoS());

  imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
    imu_topic,
    rclcpp::SensorDataQoS(),
    std::bind(&LioNode::ImuCallback, this, std::placeholders::_1));
  lidar_subscription_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
    lidar_topic,
    rclcpp::SensorDataQoS(),
    std::bind(&LioNode::LidarCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_logger(),
    "LIO interface ready. lidar='%s', imu='%s', odometry='%s', cloud='%s', algorithm='%s'",
    lidar_topic.c_str(), imu_topic.c_str(), odometry_topic.c_str(), cloud_topic.c_str(),
    algorithm_->Name().c_str());
  RCLCPP_WARN(
    get_logger(),
    "The default LIO algorithm is intentionally not implemented; no odometry or fused cloud will be published until Process() is implemented.");
}

void LioNode::ImuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    if (!synchronizer_.PushImu(msg)) {
      RCLCPP_WARN(get_logger(), "Rejected null or out-of-order IMU measurement");
      return;
    }
  }
  ProcessReadyMeasurements();
}

void LioNode::LidarCallback(
  const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg)
{
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    if (!synchronizer_.PushLidar(msg)) {
      RCLCPP_WARN(get_logger(), "Rejected null or out-of-order Livox scan");
      return;
    }
  }
  ProcessReadyMeasurements();
}

void LioNode::ProcessReadyMeasurements()
{
  std::lock_guard<std::mutex> processing_lock(process_mutex_);

  while (rclcpp::ok()) {
    std::optional<LioInput> input;
    {
      std::lock_guard<std::mutex> buffer_lock(buffer_mutex_);
      input = synchronizer_.PopReady();
    }

    if (!input) {
      return;
    }

    LioOutput output;
    const auto status = algorithm_->Process(*input, &output);
    if (status == ProcessStatus::kSuccess) {
      PublishOutput(*input, std::move(output));
      continue;
    }

    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "LIO algorithm '%s' returned '%s'; this scan produced no output",
      algorithm_->Name().c_str(), ToString(status));
  }
}

void LioNode::PublishOutput(const LioInput & input, LioOutput output)
{
  if (output.odometry.header.frame_id.empty()) {
    output.odometry.header.frame_id = odom_frame_id_;
  }
  if (output.odometry.child_frame_id.empty()) {
    output.odometry.child_frame_id = base_frame_id_;
  }
  if (output.fused_cloud.header.frame_id.empty()) {
    output.fused_cloud.header.frame_id = odom_frame_id_;
  }

  if (input.lidar) {
    if (output.odometry.header.stamp.sec == 0 &&
      output.odometry.header.stamp.nanosec == 0)
    {
      output.odometry.header.stamp = input.lidar->header.stamp;
    }
    if (output.fused_cloud.header.stamp.sec == 0 &&
      output.fused_cloud.header.stamp.nanosec == 0)
    {
      output.fused_cloud.header.stamp = input.lidar->header.stamp;
    }
  }

  odometry_publisher_->publish(output.odometry);
  cloud_publisher_->publish(output.fused_cloud);
}

}  // namespace lio

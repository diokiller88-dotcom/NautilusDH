#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "lio/lio_algorithm.hpp"

namespace lio
{

// Collects all IMU samples whose timestamps are no later than the end of a
// Livox scan. This class only prepares measurements; it contains no LIO math.
class MeasurementSynchronizer
{
public:
  MeasurementSynchronizer(
    std::size_t max_imu_buffer_size = 4000,
    std::size_t max_lidar_buffer_size = 10);

  bool PushImu(const sensor_msgs::msg::Imu::ConstSharedPtr & imu);
  bool PushLidar(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr & lidar);
  std::optional<LioInput> PopReady();
  void Reset();

  std::size_t BufferedImuCount() const;
  std::size_t BufferedLidarCount() const;

  static std::int64_t ScanEndTimeNanoseconds(
    const livox_ros_driver2::msg::CustomMsg & lidar);

private:
  static std::int64_t StampNanoseconds(const builtin_interfaces::msg::Time & stamp);

  std::size_t max_imu_buffer_size_;
  std::size_t max_lidar_buffer_size_;
  std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer_;
  std::deque<livox_ros_driver2::msg::CustomMsg::ConstSharedPtr> lidar_buffer_;
  std::int64_t last_imu_stamp_ns_;
  std::int64_t last_lidar_stamp_ns_;
};

}  // namespace lio

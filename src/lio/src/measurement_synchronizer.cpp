#include "lio/measurement_synchronizer.hpp"

#include <algorithm>
#include <limits>

namespace lio
{

MeasurementSynchronizer::MeasurementSynchronizer(
  const std::size_t max_imu_buffer_size,
  const std::size_t max_lidar_buffer_size)
: max_imu_buffer_size_(std::max<std::size_t>(1, max_imu_buffer_size)),
  max_lidar_buffer_size_(std::max<std::size_t>(1, max_lidar_buffer_size)),
  last_imu_stamp_ns_(std::numeric_limits<std::int64_t>::min()),
  last_lidar_stamp_ns_(std::numeric_limits<std::int64_t>::min())
{
}

bool MeasurementSynchronizer::PushImu(
  const sensor_msgs::msg::Imu::ConstSharedPtr & imu)
{
  if (!imu) {
    return false;
  }

  const auto stamp_ns = StampNanoseconds(imu->header.stamp);
  if (stamp_ns < last_imu_stamp_ns_) {
    return false;
  }

  last_imu_stamp_ns_ = stamp_ns;
  imu_buffer_.push_back(imu);
  while (imu_buffer_.size() > max_imu_buffer_size_) {
    imu_buffer_.pop_front();
  }
  return true;
}

bool MeasurementSynchronizer::PushLidar(
  const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr & lidar)
{
  if (!lidar) {
    return false;
  }

  const auto stamp_ns = StampNanoseconds(lidar->header.stamp);
  if (stamp_ns < last_lidar_stamp_ns_) {
    return false;
  }

  last_lidar_stamp_ns_ = stamp_ns;
  lidar_buffer_.push_back(lidar);
  while (lidar_buffer_.size() > max_lidar_buffer_size_) {
    lidar_buffer_.pop_front();
  }
  return true;
}

std::optional<LioInput> MeasurementSynchronizer::PopReady()
{
  if (lidar_buffer_.empty() || imu_buffer_.empty()) {
    return std::nullopt;
  }

  const auto lidar_end_ns = ScanEndTimeNanoseconds(*lidar_buffer_.front());
  if (StampNanoseconds(imu_buffer_.back()->header.stamp) < lidar_end_ns) {
    return std::nullopt;
  }

  LioInput input;
  input.lidar = lidar_buffer_.front();
  lidar_buffer_.pop_front();

  while (!imu_buffer_.empty() &&
    StampNanoseconds(imu_buffer_.front()->header.stamp) <= lidar_end_ns)
  {
    input.imu_samples.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }

  return input;
}

void MeasurementSynchronizer::Reset()
{
  imu_buffer_.clear();
  lidar_buffer_.clear();
  last_imu_stamp_ns_ = std::numeric_limits<std::int64_t>::min();
  last_lidar_stamp_ns_ = std::numeric_limits<std::int64_t>::min();
}

std::size_t MeasurementSynchronizer::BufferedImuCount() const
{
  return imu_buffer_.size();
}

std::size_t MeasurementSynchronizer::BufferedLidarCount() const
{
  return lidar_buffer_.size();
}

std::int64_t MeasurementSynchronizer::ScanEndTimeNanoseconds(
  const livox_ros_driver2::msg::CustomMsg & lidar)
{
  std::uint32_t max_offset_ns = 0;
  for (const auto & point : lidar.points) {
    max_offset_ns = std::max(max_offset_ns, point.offset_time);
  }
  return StampNanoseconds(lidar.header.stamp) +
         static_cast<std::int64_t>(max_offset_ns);
}

std::int64_t MeasurementSynchronizer::StampNanoseconds(
  const builtin_interfaces::msg::Time & stamp)
{
  constexpr std::int64_t nanoseconds_per_second = 1000000000LL;
  return static_cast<std::int64_t>(stamp.sec) * nanoseconds_per_second +
         static_cast<std::int64_t>(stamp.nanosec);
}

}  // namespace lio

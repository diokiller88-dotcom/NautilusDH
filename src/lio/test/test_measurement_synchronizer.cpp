#include <cstdint>
#include <memory>

#include <gtest/gtest.h>

#include "lio/measurement_synchronizer.hpp"

namespace
{

constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;

builtin_interfaces::msg::Time MakeStamp(const std::int64_t nanoseconds)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<std::int32_t>(nanoseconds / kNanosecondsPerSecond);
  stamp.nanosec = static_cast<std::uint32_t>(nanoseconds % kNanosecondsPerSecond);
  return stamp;
}

sensor_msgs::msg::Imu::ConstSharedPtr MakeImu(const std::int64_t stamp_ns)
{
  auto imu = std::make_shared<sensor_msgs::msg::Imu>();
  imu->header.stamp = MakeStamp(stamp_ns);
  return imu;
}

livox_ros_driver2::msg::CustomMsg::ConstSharedPtr MakeLidar(
  const std::int64_t stamp_ns,
  const std::uint32_t final_point_offset_ns)
{
  auto lidar = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  lidar->header.stamp = MakeStamp(stamp_ns);
  livox_ros_driver2::msg::CustomPoint point;
  point.offset_time = final_point_offset_ns;
  lidar->points.push_back(point);
  lidar->point_num = 1;
  return lidar;
}

TEST(MeasurementSynchronizer, WaitsForImuBeyondTheEndOfTheScan)
{
  lio::MeasurementSynchronizer synchronizer;
  const std::int64_t scan_start = 10 * kNanosecondsPerSecond;

  ASSERT_TRUE(synchronizer.PushLidar(MakeLidar(scan_start, 10000000U)));
  ASSERT_TRUE(synchronizer.PushImu(MakeImu(scan_start - 1000000)));
  ASSERT_TRUE(synchronizer.PushImu(MakeImu(scan_start + 5000000)));
  EXPECT_FALSE(synchronizer.PopReady().has_value());

  ASSERT_TRUE(synchronizer.PushImu(MakeImu(scan_start + 11000000)));
  auto measurement = synchronizer.PopReady();

  ASSERT_TRUE(measurement.has_value());
  ASSERT_NE(measurement->lidar, nullptr);
  EXPECT_EQ(measurement->imu_samples.size(), 2U);
  EXPECT_EQ(synchronizer.BufferedLidarCount(), 0U);
  EXPECT_EQ(synchronizer.BufferedImuCount(), 1U);
}

TEST(MeasurementSynchronizer, RejectsTimestampRegression)
{
  lio::MeasurementSynchronizer synchronizer;
  ASSERT_TRUE(synchronizer.PushImu(MakeImu(100)));
  EXPECT_FALSE(synchronizer.PushImu(MakeImu(99)));

  ASSERT_TRUE(synchronizer.PushLidar(MakeLidar(200, 0)));
  EXPECT_FALSE(synchronizer.PushLidar(MakeLidar(199, 0)));
}

TEST(MeasurementSynchronizer, ComputesScanEndFromLargestPointOffset)
{
  livox_ros_driver2::msg::CustomMsg lidar;
  lidar.header.stamp = MakeStamp(kNanosecondsPerSecond);
  lidar.points.resize(3);
  lidar.points[0].offset_time = 10;
  lidar.points[1].offset_time = 30;
  lidar.points[2].offset_time = 20;

  EXPECT_EQ(
    lio::MeasurementSynchronizer::ScanEndTimeNanoseconds(lidar),
    kNanosecondsPerSecond + 30);
}

}  // namespace

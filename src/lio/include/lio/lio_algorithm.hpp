#pragma once

#include <memory>
#include <string>
#include <vector>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace lio
{

struct LioInput
{
  livox_ros_driver2::msg::CustomMsg::ConstSharedPtr lidar;
  std::vector<sensor_msgs::msg::Imu::ConstSharedPtr> imu_samples;
};

struct LioOutput
{
  nav_msgs::msg::Odometry odometry;
  sensor_msgs::msg::PointCloud2 fused_cloud;
};

enum class ProcessStatus
{
  kSuccess,
  kNotImplemented,
  kInvalidInput,
  kFailure
};

const char * ToString(ProcessStatus status);

class LioAlgorithm
{
public:
  virtual ~LioAlgorithm() = default;

  virtual std::string Name() const = 0;
  virtual void Reset() = 0;
  virtual ProcessStatus Process(const LioInput & input, LioOutput * output) = 0;
};

// Default teaching implementation. It deliberately performs no odometry,
// registration, deskewing, filtering, or point-cloud fusion.
class InterfaceOnlyLioAlgorithm final : public LioAlgorithm
{
public:
  std::string Name() const override;
  void Reset() override;
  ProcessStatus Process(const LioInput & input, LioOutput * output) override;
};

}  // namespace lio

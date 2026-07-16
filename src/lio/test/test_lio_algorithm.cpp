#include <memory>

#include <gtest/gtest.h>

#include "lio/lio_algorithm.hpp"

namespace
{

TEST(InterfaceOnlyLioAlgorithm, AdvertisesThatTheAlgorithmIsNotImplemented)
{
  lio::InterfaceOnlyLioAlgorithm algorithm;
  lio::LioInput input;
  input.lidar = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  input.imu_samples.push_back(std::make_shared<sensor_msgs::msg::Imu>());
  lio::LioOutput output;

  EXPECT_EQ(algorithm.Name(), "interface_only");
  EXPECT_EQ(
    algorithm.Process(input, &output),
    lio::ProcessStatus::kNotImplemented);
}

TEST(InterfaceOnlyLioAlgorithm, RejectsIncompleteInput)
{
  lio::InterfaceOnlyLioAlgorithm algorithm;
  lio::LioInput input;
  lio::LioOutput output;

  EXPECT_EQ(
    algorithm.Process(input, &output),
    lio::ProcessStatus::kInvalidInput);
  EXPECT_EQ(
    algorithm.Process(input, nullptr),
    lio::ProcessStatus::kInvalidInput);
}

}  // namespace

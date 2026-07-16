#include <cmath>

#include <gtest/gtest.h>

#include "nautilus_location/pose_tools.hpp"

namespace
{

TEST(PoseTools, AppliesManualOffsetInMapFrame)
{
  geometry_msgs::msg::PoseStamped reference;
  reference.header.frame_id = "map";
  reference.pose.position.x = 2.0;
  reference.pose.position.y = 3.0;
  nautilus_location::SetPoseYaw(0.25, &reference.pose);

  const auto offset = nautilus_location::ApplyMapFrameOffset(
    reference, 0.5, -0.8, 0.4);
  EXPECT_DOUBLE_EQ(offset.pose.position.x, 2.5);
  EXPECT_DOUBLE_EQ(offset.pose.position.y, 2.2);
  EXPECT_NEAR(nautilus_location::YawFromPose(offset.pose), 0.65, 1e-12);
}

TEST(PoseTools, NormalizesYaw)
{
  EXPECT_NEAR(std::abs(nautilus_location::NormalizeAngle(3.0 * M_PI)), M_PI, 1e-12);
}

}  // namespace

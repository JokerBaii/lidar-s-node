#include "cloud_fusion_pkg/sync_policy.hpp"

#include "gtest/gtest.h"

TEST(SyncPolicyTest, AcceptsTimestampsAtToleranceBoundary)
{
  cloud_fusion_pkg::SyncPolicy policy(0.1);
  const rclcpp::Time base(10, 0, RCL_ROS_TIME);
  const auto boundary = base + rclcpp::Duration(0, 100000000);
  const auto outside = base + rclcpp::Duration(0, 100000001);

  EXPECT_TRUE(policy.isWithinTolerance(base, boundary));
  EXPECT_TRUE(policy.isWithinTolerance(boundary, base));
  EXPECT_FALSE(policy.isWithinTolerance(base, outside));
}

TEST(SyncPolicyTest, ClampsNegativeToleranceToZero)
{
  cloud_fusion_pkg::SyncPolicy policy(-1.0);
  const rclcpp::Time base(10, 0, RCL_ROS_TIME);
  const auto one_ns_later = base + rclcpp::Duration(0, 1);

  EXPECT_TRUE(policy.isWithinTolerance(base, base));
  EXPECT_FALSE(policy.isWithinTolerance(base, one_ns_later));
}

TEST(SyncPolicyTest, AllowsRuntimeToleranceUpdate)
{
  cloud_fusion_pkg::SyncPolicy policy(0.01);
  const rclcpp::Time base(10, 0, RCL_ROS_TIME);
  const auto fifty_ms_later = base + rclcpp::Duration(0, 50000000);

  EXPECT_FALSE(policy.isWithinTolerance(base, fifty_ms_later));
  policy.setMaxInterval(0.05);
  EXPECT_TRUE(policy.isWithinTolerance(base, fifty_ms_later));
}

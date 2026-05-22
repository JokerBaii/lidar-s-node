#include "mapping_runtime_pkg/fusion/sync_policy.hpp"

#include "gtest/gtest.h"

TEST(SyncPolicyTest, AcceptsTimestampsAtToleranceBoundary)
{
  mapping_runtime::fusion::SyncPolicy policy(0.1);
  const rclcpp::Time base(10, 0, RCL_ROS_TIME);
  const auto boundary = base + rclcpp::Duration(0, 100000000);
  const auto outside = base + rclcpp::Duration(0, 100000001);

  EXPECT_TRUE(policy.isWithinTolerance(base, boundary));
  EXPECT_TRUE(policy.isWithinTolerance(boundary, base));
  EXPECT_FALSE(policy.isWithinTolerance(base, outside));
}

TEST(SyncPolicyTest, ClampsNegativeToleranceToZero)
{
  mapping_runtime::fusion::SyncPolicy policy(-1.0);
  const rclcpp::Time base(10, 0, RCL_ROS_TIME);
  const auto one_ns_later = base + rclcpp::Duration(0, 1);

  EXPECT_TRUE(policy.isWithinTolerance(base, base));
  EXPECT_FALSE(policy.isWithinTolerance(base, one_ns_later));
}

TEST(SyncPolicyTest, AllowsRuntimeToleranceUpdate)
{
  mapping_runtime::fusion::SyncPolicy policy(0.01);
  const rclcpp::Time base(10, 0, RCL_ROS_TIME);
  const auto fifty_ms_later = base + rclcpp::Duration(0, 50000000);

  EXPECT_FALSE(policy.isWithinTolerance(base, fifty_ms_later));
  policy.setMaxInterval(0.05);
  EXPECT_TRUE(policy.isWithinTolerance(base, fifty_ms_later));
}

TEST(SyncPolicyTest, SelectsClosestCandidateWithinTolerance)
{
  mapping_runtime::fusion::SyncPolicy policy(0.05);
  const rclcpp::Time lidar(10, 0, RCL_ROS_TIME);
  const std::vector<rclcpp::Time> camera_stamps{
    lidar + rclcpp::Duration(0, 45000000),
    lidar - rclcpp::Duration(0, 10000000),
    lidar + rclcpp::Duration(0, 20000000)};

  const auto selected = policy.selectClosest(lidar, camera_stamps);

  ASSERT_TRUE(selected.has_value());
  EXPECT_EQ(*selected, 1U);
}

TEST(SyncPolicyTest, RejectsClosestCandidateOutsideTolerance)
{
  mapping_runtime::fusion::SyncPolicy policy(0.01);
  const rclcpp::Time lidar(10, 0, RCL_ROS_TIME);
  const std::vector<rclcpp::Time> camera_stamps{
    lidar - rclcpp::Duration(0, 11000000),
    lidar + rclcpp::Duration(0, 20000000)};

  EXPECT_FALSE(policy.selectClosest(lidar, camera_stamps).has_value());
}

#pragma once

#include "rclcpp/rclcpp.hpp"

namespace cloud_fusion_pkg
{

class SyncPolicy
{
public:
  explicit SyncPolicy(double max_interval_sec = 0.1);

  void setMaxInterval(double max_interval_sec);
  bool isWithinTolerance(const rclcpp::Time & lhs, const rclcpp::Time & rhs) const;

private:
  rclcpp::Duration max_interval_;
};

}  // namespace cloud_fusion_pkg

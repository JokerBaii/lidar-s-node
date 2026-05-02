#include "cloud_fusion_pkg/sync_policy.hpp"

#include <algorithm>
#include <cmath>

namespace cloud_fusion_pkg
{

SyncPolicy::SyncPolicy(double max_interval_sec)
: max_interval_(0, 0)
{
  setMaxInterval(max_interval_sec);
}

void SyncPolicy::setMaxInterval(double max_interval_sec)
{
  const auto safe_value = std::max(0.0, max_interval_sec);
  max_interval_ = rclcpp::Duration::from_seconds(safe_value);
}

bool SyncPolicy::isWithinTolerance(const rclcpp::Time & lhs, const rclcpp::Time & rhs) const
{
  // 融合只关心两帧时间戳的绝对差，不要求相机帧一定早于或晚于雷达帧。
  const auto delta_ns = std::llabs((lhs - rhs).nanoseconds());
  return delta_ns <= max_interval_.nanoseconds();
}

}  // namespace cloud_fusion_pkg

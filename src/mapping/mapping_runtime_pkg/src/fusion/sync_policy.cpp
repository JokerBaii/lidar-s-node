#include "mapping_runtime_pkg/fusion/sync_policy.hpp"

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <limits>

namespace mapping_runtime::fusion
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

std::optional<std::size_t> SyncPolicy::selectClosest(
  const rclcpp::Time & target,
  const std::vector<rclcpp::Time> & candidates) const
{
  if (candidates.empty()) {
    return std::nullopt;
  }

  std::size_t best_index = 0U;
  auto best_delta = std::numeric_limits<std::int64_t>::max();
  for (std::size_t i = 0U; i < candidates.size(); ++i) {
    const auto delta = std::llabs((candidates[i] - target).nanoseconds());
    if (delta < best_delta) {
      best_delta = delta;
      best_index = i;
    }
  }

  if (best_delta > max_interval_.nanoseconds()) {
    return std::nullopt;
  }
  return best_index;
}

}  // namespace mapping_runtime::fusion

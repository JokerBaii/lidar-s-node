#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace mapping_runtime::fusion
{

class SyncPolicy
{
public:
  /**
   * @brief 构造时间同步策略。
   *
   * @param max_interval_sec 两帧传感器数据允许匹配的最大时间差，单位秒。
   */
  explicit SyncPolicy(double max_interval_sec = 0.1);

  /**
   * @brief 更新最大同步时间差。
   */
  void setMaxInterval(double max_interval_sec);

  /**
   * @brief 判断两个 ROS 时间戳是否处于同步容差内。
   *
   * @return 时间差绝对值不超过 max_interval 时返回 true。
   */
  bool isWithinTolerance(const rclcpp::Time & lhs, const rclcpp::Time & rhs) const;

  /**
   * @brief 从候选时间戳中选择距离 target 最近且满足同步容差的索引。
   *
   * 候选可以乱序；没有候选或最近候选超出 max_interval 时返回空。
   */
  std::optional<std::size_t> selectClosest(
    const rclcpp::Time & target,
    const std::vector<rclcpp::Time> & candidates) const;

private:
  rclcpp::Duration max_interval_;  ///< 两帧数据允许匹配的最大时间差。
};

}  // namespace mapping_runtime::fusion

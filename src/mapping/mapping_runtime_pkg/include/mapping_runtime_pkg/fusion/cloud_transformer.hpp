#pragma once

#include <memory>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace mapping_runtime::fusion
{

class CloudTransformer
{
public:
  /**
   * @brief 构造点云 TF 变换工具。
   *
   * 工具复用节点时钟、日志和 TF 缓存，统一处理 PointCloud2 的坐标系转换。
   */
  explicit CloudTransformer(rclcpp::Node & node, double tf_lookup_timeout_sec = 0.05);

  /**
   * @brief 将点云转换到目标坐标系。
   *
   * target_frame 为空或与输入 frame_id 相同时直接透传；否则按点云时间戳查询 TF。
   *
   * @return 变换成功返回 true；TF 缺失或超时返回 false。
   */
  bool transform(
    const sensor_msgs::msg::PointCloud2 & input,
    const std::string & target_frame,
    sensor_msgs::msg::PointCloud2 & output);

  /**
   * @brief 查询 origin_frame 原点在 target_frame 坐标系中的位置。
   */
  bool lookupFrameOrigin(
    const std::string & target_frame,
    const std::string & origin_frame,
    const builtin_interfaces::msg::Time & stamp,
    double & x,
    double & y,
    double & z);

private:
  rclcpp::Node & node_;  ///< 复用的 ROS 节点引用，用于时钟、日志和参数上下文。
  double tf_lookup_timeout_sec_;  ///< TF 查询等待时间，单位秒。
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;  ///< TF 查询缓存。
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;  ///< TF 监听器。
};

}  // namespace mapping_runtime::fusion

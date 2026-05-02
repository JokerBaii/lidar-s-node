#pragma once

#include <string>
#include <vector>

#include "model_bridge_pkg/types.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace model_bridge_pkg
{

class CloudSerializer
{
public:
  /**
   * @brief 将 ModelCloud 序列化为建模端可解析的二进制数据包。
   *
   * 数据包格式为：4 字节大端 header 长度 + UTF-8 文本 header + PointCloud2 原始
   * payload。header 内包含字段布局、payload 长度和 CRC32 校验值。
   */
  static std::vector<u8> serialize(const robot_interfaces::msg::ModelCloud & msg);

  /**
   * @brief 用普通 PointCloud2 构造 ModelCloud 包装消息。
   */
  static robot_interfaces::msg::ModelCloud fromPointCloud(
    const sensor_msgs::msg::PointCloud2 & cloud,
    const std::string & cloud_type,
    u32 cloud_id);
};

}  // namespace model_bridge_pkg

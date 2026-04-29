#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "robot_interfaces/msg/model_cloud.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace model_bridge_pkg
{

class CloudSerializer
{
public:
  static std::vector<uint8_t> serialize(const robot_interfaces::msg::ModelCloud & msg);

  static robot_interfaces::msg::ModelCloud fromPointCloud(
    const sensor_msgs::msg::PointCloud2 & cloud,
    const std::string & cloud_type,
    uint32_t cloud_id);
};

}  // namespace model_bridge_pkg

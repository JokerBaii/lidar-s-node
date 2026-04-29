#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "cloud_fusion_pkg/cloud_transformer.hpp"
#include "cloud_fusion_pkg/sync_policy.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace cloud_fusion_pkg
{

class CloudFusionNode : public rclcpp::Node
{
public:
  explicit CloudFusionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void lidarCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void cameraCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  bool mergeCloudsAsXYZ(
    const sensor_msgs::msg::PointCloud2 & lidar_cloud,
    const sensor_msgs::msg::PointCloud2 & camera_cloud,
    sensor_msgs::msg::PointCloud2 & fused_cloud);
  void publishModelCloud(const sensor_msgs::msg::PointCloud2 & cloud);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr camera_cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fused_cloud_pub_;
  rclcpp::Publisher<robot_interfaces::msg::ModelCloud>::SharedPtr model_cloud_pub_;

  std::unique_ptr<CloudTransformer> transformer_;
  SyncPolicy sync_policy_;

  mutable std::mutex camera_mutex_;
  sensor_msgs::msg::PointCloud2 latest_camera_cloud_;
  bool has_camera_cloud_;

  std::string output_frame_id_;
  std::string cloud_type_;
  bool enable_camera_fusion_;
  bool publish_model_cloud_;
  uint32_t cloud_id_;
};

}  // namespace cloud_fusion_pkg

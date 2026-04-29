#pragma once

#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace depth_camera_pkg
{

class DepthToCloudNode : public rclcpp::Node
{
public:
  explicit DepthToCloudNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void depthImageCallback(const sensor_msgs::msg::Image::SharedPtr msg);
  bool getDepthValue(
    const sensor_msgs::msg::Image & image,
    int u,
    int v,
    float & depth_m) const;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;

  sensor_msgs::msg::CameraInfo latest_camera_info_;
  bool has_camera_info_;
  std::mutex camera_info_mutex_;

  std::string camera_name_;
  std::string depth_topic_;
  std::string depth_info_topic_;
  std::string output_cloud_topic_;
  std::string output_frame_id_;

  double min_depth_m_;
  double max_depth_m_;
  double depth_scale_;
  bool publish_cloud_;
};

}  // namespace depth_camera_pkg

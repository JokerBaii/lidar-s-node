#include "cloud_fusion_pkg/cloud_fusion_node.hpp"

#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"

namespace cloud_fusion_pkg
{

namespace
{

bool toXYZCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  pcl::PointCloud<pcl::PointXYZ> & output)
{
  try {
    pcl::fromROSMsg(input, output);
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

}  // namespace

CloudFusionNode::CloudFusionNode(const rclcpp::NodeOptions & options)
: Node("cloud_fusion_node", options),
  sync_policy_(declare_parameter<double>("max_sync_interval_sec", 0.1)),
  has_camera_cloud_(false),
  cloud_id_(0)
{
  const auto lidar_cloud_topic =
    declare_parameter<std::string>("lidar_cloud_topic", "/fusion/cloud");
  const auto camera_cloud_topic =
    declare_parameter<std::string>("camera_cloud_topic", "/depth_camera/points");
  const auto output_cloud_topic =
    declare_parameter<std::string>("output_cloud_topic", "/fusion/cloud/fused");
  const auto output_model_cloud_topic =
    declare_parameter<std::string>("output_model_cloud_topic", "/model/cloud");

  output_frame_id_ = declare_parameter<std::string>("output_frame_id", "");
  cloud_type_ = declare_parameter<std::string>("cloud_type", "fused_cloud");
  enable_camera_fusion_ = declare_parameter<bool>("enable_camera_fusion", true);
  publish_model_cloud_ = declare_parameter<bool>("publish_model_cloud", false);

  transformer_ = std::make_unique<CloudTransformer>(*this);

  const auto qos = rclcpp::SensorDataQoS();
  fused_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_cloud_topic, qos);

  if (publish_model_cloud_) {
    model_cloud_pub_ = create_publisher<robot_interfaces::msg::ModelCloud>(
      output_model_cloud_topic, qos);
  }

  lidar_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    lidar_cloud_topic,
    qos,
    std::bind(&CloudFusionNode::lidarCloudCallback, this, std::placeholders::_1));

  if (enable_camera_fusion_) {
    camera_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      camera_cloud_topic,
      qos,
      std::bind(&CloudFusionNode::cameraCloudCallback, this, std::placeholders::_1));
  }

  RCLCPP_INFO(
    get_logger(),
    "Cloud fusion started: lidar='%s', camera='%s', output='%s'",
    lidar_cloud_topic.c_str(),
    enable_camera_fusion_ ? camera_cloud_topic.c_str() : "(disabled)",
    output_cloud_topic.c_str());
}

void CloudFusionNode::cameraCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(camera_mutex_);
  latest_camera_cloud_ = *msg;
  has_camera_cloud_ = true;
}

bool CloudFusionNode::mergeCloudsAsXYZ(
  const sensor_msgs::msg::PointCloud2 & lidar_cloud,
  const sensor_msgs::msg::PointCloud2 & camera_cloud,
  sensor_msgs::msg::PointCloud2 & fused_cloud)
{
  pcl::PointCloud<pcl::PointXYZ> lidar_xyz;
  pcl::PointCloud<pcl::PointXYZ> camera_xyz;

  if (!toXYZCloud(lidar_cloud, lidar_xyz)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert lidar cloud to XYZ for fusion.");
    return false;
  }

  if (!toXYZCloud(camera_cloud, camera_xyz)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert camera cloud to XYZ for fusion.");
    return false;
  }

  pcl::PointCloud<pcl::PointXYZ> merged;
  merged.reserve(lidar_xyz.size() + camera_xyz.size());
  merged += lidar_xyz;
  merged += camera_xyz;
  merged.width = static_cast<uint32_t>(merged.size());
  merged.height = 1;
  merged.is_dense = false;

  pcl::toROSMsg(merged, fused_cloud);
  fused_cloud.header = lidar_cloud.header;
  return true;
}

void CloudFusionNode::lidarCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  sensor_msgs::msg::PointCloud2 lidar_cloud;
  if (!transformer_->transform(*msg, output_frame_id_, lidar_cloud)) {
    return;
  }

  sensor_msgs::msg::PointCloud2 camera_snapshot;
  bool use_camera = false;

  if (enable_camera_fusion_) {
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (has_camera_cloud_) {
      const rclcpp::Time lidar_stamp(msg->header.stamp);
      const rclcpp::Time camera_stamp(latest_camera_cloud_.header.stamp);
      if (sync_policy_.isWithinTolerance(lidar_stamp, camera_stamp)) {
        camera_snapshot = latest_camera_cloud_;
        use_camera = true;
      }
    }
  }

  sensor_msgs::msg::PointCloud2 output_cloud;
  if (use_camera) {
    sensor_msgs::msg::PointCloud2 transformed_camera;
    if (transformer_->transform(camera_snapshot, lidar_cloud.header.frame_id, transformed_camera) &&
        mergeCloudsAsXYZ(lidar_cloud, transformed_camera, output_cloud))
    {
      output_cloud.header.stamp = msg->header.stamp;
      output_cloud.header.frame_id = lidar_cloud.header.frame_id;
    } else {
      output_cloud = std::move(lidar_cloud);
    }
  } else {
    output_cloud = std::move(lidar_cloud);
  }

  fused_cloud_pub_->publish(output_cloud);
  publishModelCloud(output_cloud);
}

void CloudFusionNode::publishModelCloud(const sensor_msgs::msg::PointCloud2 & cloud)
{
  if (!publish_model_cloud_ || !model_cloud_pub_) {
    return;
  }

  robot_interfaces::msg::ModelCloud model_cloud;
  model_cloud.header = cloud.header;
  model_cloud.cloud = cloud;
  model_cloud.cloud_type = cloud_type_;
  model_cloud.cloud_id = cloud_id_++;
  model_cloud_pub_->publish(std::move(model_cloud));
}

}  // namespace cloud_fusion_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cloud_fusion_pkg::CloudFusionNode>());
  rclcpp::shutdown();
  return 0;
}

#include <memory>

#include "depth_camera_pkg/depth_to_cloud_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<depth_camera_pkg::DepthToCloudNode>());
  rclcpp::shutdown();
  return 0;
}

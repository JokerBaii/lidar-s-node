#pragma once

#include <atomic>
#include <condition_variable>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "pcl/PolygonMesh.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_interfaces/action/build_model.hpp"
#include "robot_interfaces/msg/model_cloud.hpp"
#include "robot_interfaces/msg/system_state.hpp"
#include "robot_interfaces/srv/reset_system.hpp"
#include "robot_interfaces/srv/save_map.hpp"
#include "robot_interfaces/srv/start_mapping.hpp"
#include "robot_interfaces/srv/stop_mapping.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "mapping_runtime_pkg/reconstruction/reconstruction_utils.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace mapping_runtime::reconstruction
{

class SystemManagerNode : public rclcpp::Node
{
public:
  /**
   * @brief 构造系统管理节点。
   *
   * 节点统一管理建图状态、地图保存、系统重置和建模 action，并在本机维护
   * `/model/cloud` 的增量重建结果与网格预览。
   */
  explicit SystemManagerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  ~SystemManagerNode() override;

private:
  using StartMapping = robot_interfaces::srv::StartMapping;
  using StopMapping = robot_interfaces::srv::StopMapping;
  using SaveMap = robot_interfaces::srv::SaveMap;
  using ResetSystem = robot_interfaces::srv::ResetSystem;
  using BuildModel = robot_interfaces::action::BuildModel;
  using GoalHandleBuildModel = rclcpp_action::ServerGoalHandle<BuildModel>;

  struct ModelArtifactPaths
  {
    std::filesystem::path cloud_path;
    std::filesystem::path mesh_path;
    std::filesystem::path metadata_path;
  };

  void publishState();

  void setState(const std::string & state, const std::string & message, float progress);

  void handleStartMapping(
    const std::shared_ptr<StartMapping::Request> request,
    std::shared_ptr<StartMapping::Response> response);

  void handleStopMapping(
    const std::shared_ptr<StopMapping::Request> request,
    std::shared_ptr<StopMapping::Response> response);

  void handleSaveMap(
    const std::shared_ptr<SaveMap::Request> request,
    std::shared_ptr<SaveMap::Response> response);

  void handleResetSystem(
    const std::shared_ptr<ResetSystem::Request> request,
    std::shared_ptr<ResetSystem::Response> response);

  rclcpp_action::GoalResponse handleBuildModelGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const BuildModel::Goal> goal);

  rclcpp_action::CancelResponse handleBuildModelCancel(
    const std::shared_ptr<GoalHandleBuildModel> goal_handle);

  void handleBuildAccepted(const std::shared_ptr<GoalHandleBuildModel> goal_handle);

  void executeBuildModel(const std::shared_ptr<GoalHandleBuildModel> goal_handle);

  std::string defaultMapPath(const std::string & requested_path, const std::string & format) const;

  ModelArtifactPaths resolveModelArtifactPaths(
    const std::string & requested_path,
    const std::string & model_name) const;

  void modelCloudCallback(robot_interfaces::msg::ModelCloud::ConstSharedPtr msg);

  void reconstructionWorkerLoop();

  bool snapshotAccumulatedCloud(
    sensor_msgs::msg::PointCloud2 & cloud,
    std::string & cloud_type,
    std::string & error_message) const;

  bool buildModelArtifacts(
    sensor_msgs::msg::PointCloud2 & cloud,
    pcl::PolygonMesh & mesh,
    std::string & cloud_type,
    std::size_t & triangle_count,
    std::string & error_message) const;

  void clearReconstructionLocked();

  void clearPublishedReconstructionLocked();

  void publishClearedReconstruction();

  bool writeMetadataFile(
    const std::filesystem::path & path,
    const std::string & artifact_type,
    std::string & error_message) const;

  bool writeModelMetadataFile(
    const std::filesystem::path & path,
    const std::string & model_name,
    const ModelArtifactPaths & artifact_paths,
    const std::string & cloud_type,
    std::size_t point_count,
    std::size_t triangle_count,
    std::string & error_message) const;

  void appendHistoryLocked(const std::string & state, const std::string & message);

  std::string sanitizeArtifactName(const std::string & value, const std::string & fallback) const;

  std::string normalizeMapFormat(const std::string & format) const;

  bool clearCache(std::string & error_message) const;

  std::string currentWallTimeString() const;

  rclcpp::Publisher<robot_interfaces::msg::SystemState>::SharedPtr state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr accumulated_cloud_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr mesh_preview_pub_;
  rclcpp::Subscription<robot_interfaces::msg::ModelCloud>::SharedPtr model_cloud_sub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::Service<StartMapping>::SharedPtr start_mapping_srv_;
  rclcpp::Service<StopMapping>::SharedPtr stop_mapping_srv_;
  rclcpp::Service<SaveMap>::SharedPtr save_map_srv_;
  rclcpp::Service<ResetSystem>::SharedPtr reset_system_srv_;
  rclcpp_action::Server<BuildModel>::SharedPtr build_model_server_;

  mutable std::mutex state_mutex_;
  mutable std::mutex reconstruction_mutex_;
  std::condition_variable reconstruction_cv_;
  std::string state_;
  std::string message_;
  std::string active_map_name_;
  std::vector<std::string> state_history_;
  float progress_;
  bool mapping_active_;
  bool building_model_;
  std::atomic_bool shutdown_requested_;
  std::mutex build_thread_mutex_;
  std::thread build_thread_;
  std::thread reconstruction_thread_;

  std::string map_directory_;
  std::string cache_directory_;
  std::string default_map_format_;
  std::string model_input_topic_;
  std::string model_output_directory_;
  std::string default_model_format_;
  std::size_t state_history_limit_;
  double reconstruction_voxel_leaf_size_m_;
  std::size_t reconstruction_max_voxels_;
  double mesh_rebuild_period_sec_;
  std::size_t mesh_min_points_;
  double mesh_search_radius_m_;
  double mesh_mu_;
  int mesh_max_nearest_neighbors_;
  bool mesh_preview_enabled_;
  std::size_t mesh_preview_max_triangles_;
  bool reconstruction_only_while_mapping_;

  IncrementalReconstruction reconstruction_;
  std::string latest_cloud_type_;
  pcl::PolygonMesh latest_mesh_;
  bool reconstruction_dirty_;
  std::string last_published_frame_id_;
  builtin_interfaces::msg::Time last_published_stamp_;
};

}  // namespace mapping_runtime::reconstruction

#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_interfaces/action/build_model.hpp"
#include "robot_interfaces/msg/system_state.hpp"
#include "robot_interfaces/srv/reset_system.hpp"
#include "robot_interfaces/srv/save_map.hpp"
#include "robot_interfaces/srv/start_mapping.hpp"
#include "robot_interfaces/srv/stop_mapping.hpp"

namespace system_manager_pkg
{

class SystemManagerNode : public rclcpp::Node
{
public:
  explicit SystemManagerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using StartMapping = robot_interfaces::srv::StartMapping;
  using StopMapping = robot_interfaces::srv::StopMapping;
  using SaveMap = robot_interfaces::srv::SaveMap;
  using ResetSystem = robot_interfaces::srv::ResetSystem;
  using BuildModel = robot_interfaces::action::BuildModel;
  using GoalHandleBuildModel = rclcpp_action::ServerGoalHandle<BuildModel>;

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
  void handleBuildModelAccepted(const std::shared_ptr<GoalHandleBuildModel> goal_handle);
  void executeBuildModel(const std::shared_ptr<GoalHandleBuildModel> goal_handle);

  std::string defaultMapPath(const std::string & requested_path, const std::string & format) const;
  bool writeMetadataFile(
    const std::string & path,
    const std::string & artifact_type,
    std::string & error_message) const;

  rclcpp::Publisher<robot_interfaces::msg::SystemState>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::Service<StartMapping>::SharedPtr start_mapping_srv_;
  rclcpp::Service<StopMapping>::SharedPtr stop_mapping_srv_;
  rclcpp::Service<SaveMap>::SharedPtr save_map_srv_;
  rclcpp::Service<ResetSystem>::SharedPtr reset_system_srv_;
  rclcpp_action::Server<BuildModel>::SharedPtr build_model_action_server_;

  mutable std::mutex state_mutex_;
  std::string state_;
  std::string message_;
  std::string active_map_name_;
  float progress_;
  bool building_model_;

  std::string map_directory_;
  std::string default_map_format_;
  double model_build_duration_sec_;
};

}  // namespace system_manager_pkg

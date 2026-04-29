#include "system_manager_pkg/system_manager_node.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <filesystem>
#include <functional>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace system_manager_pkg
{

using namespace std::chrono_literals;

namespace
{

std::string nonEmptyOrDefault(const std::string & value, const std::string & fallback)
{
  return value.empty() ? fallback : value;
}

}  // namespace

SystemManagerNode::SystemManagerNode(const rclcpp::NodeOptions & options)
: Node("system_manager_node", options),
  state_("idle"),
  message_("System is ready."),
  active_map_name_("default_map"),
  progress_(0.0F),
  building_model_(false)
{
  const auto state_topic =
    declare_parameter<std::string>("state_topic", "/system/state");
  const auto start_service =
    declare_parameter<std::string>("start_mapping_service", "/mapping/start");
  const auto stop_service =
    declare_parameter<std::string>("stop_mapping_service", "/mapping/stop");
  const auto save_service =
    declare_parameter<std::string>("save_map_service", "/mapping/save");
  const auto reset_service =
    declare_parameter<std::string>("reset_system_service", "/system/reset");
  const auto build_model_action =
    declare_parameter<std::string>("build_model_action", "/model/build");
  const auto state_publish_period_sec =
    declare_parameter<double>("state_publish_period_sec", 1.0);

  map_directory_ = declare_parameter<std::string>("map_directory", "data/maps");
  default_map_format_ = declare_parameter<std::string>("default_map_format", "pcd");
  model_build_duration_sec_ = declare_parameter<double>("model_build_duration_sec", 5.0);

  state_pub_ = create_publisher<robot_interfaces::msg::SystemState>(state_topic, 10);
  state_timer_ = create_wall_timer(
    std::chrono::duration<double>(state_publish_period_sec),
    std::bind(&SystemManagerNode::publishState, this));

  start_mapping_srv_ = create_service<StartMapping>(
    start_service,
    std::bind(
      &SystemManagerNode::handleStartMapping,
      this,
      std::placeholders::_1,
      std::placeholders::_2));

  stop_mapping_srv_ = create_service<StopMapping>(
    stop_service,
    std::bind(
      &SystemManagerNode::handleStopMapping,
      this,
      std::placeholders::_1,
      std::placeholders::_2));

  save_map_srv_ = create_service<SaveMap>(
    save_service,
    std::bind(
      &SystemManagerNode::handleSaveMap,
      this,
      std::placeholders::_1,
      std::placeholders::_2));

  reset_system_srv_ = create_service<ResetSystem>(
    reset_service,
    std::bind(
      &SystemManagerNode::handleResetSystem,
      this,
      std::placeholders::_1,
      std::placeholders::_2));

  build_model_action_server_ = rclcpp_action::create_server<BuildModel>(
    this,
    build_model_action,
    std::bind(
      &SystemManagerNode::handleBuildModelGoal,
      this,
      std::placeholders::_1,
      std::placeholders::_2),
    std::bind(
      &SystemManagerNode::handleBuildModelCancel,
      this,
      std::placeholders::_1),
    std::bind(
      &SystemManagerNode::handleBuildModelAccepted,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "System manager started.");
}

void SystemManagerNode::publishState()
{
  robot_interfaces::msg::SystemState msg;
  msg.header.stamp = get_clock()->now();

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    msg.state = state_;
    msg.message = message_;
    msg.progress = progress_;
  }

  state_pub_->publish(std::move(msg));
}

void SystemManagerNode::setState(
  const std::string & state,
  const std::string & message,
  float progress)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  state_ = state;
  message_ = message;
  progress_ = std::clamp(progress, 0.0F, 1.0F);
}

void SystemManagerNode::handleStartMapping(
  const std::shared_ptr<StartMapping::Request> request,
  std::shared_ptr<StartMapping::Response> response)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_ == "mapping") {
      response->success = false;
      response->message = "Mapping is already running.";
      return;
    }

    active_map_name_ = nonEmptyOrDefault(request->map_name, "default_map");
    state_ = "mapping";
    message_ = "Mapping started: " + active_map_name_;
    progress_ = 0.0F;
  }

  response->success = true;
  response->message = "Mapping started.";
  publishState();
}

void SystemManagerNode::handleStopMapping(
  const std::shared_ptr<StopMapping::Request> request,
  std::shared_ptr<StopMapping::Response> response)
{
  if (request->save_before_stop) {
    std::string error_message;
    const auto path = defaultMapPath("", default_map_format_);
    if (!writeMetadataFile(path, "map", error_message)) {
      setState("error", error_message, 1.0F);
      response->success = false;
      response->message = error_message;
      publishState();
      return;
    }
  }

  setState("stopped", "Mapping stopped.", 1.0F);
  response->success = true;
  response->message = "Mapping stopped.";
  publishState();
}

void SystemManagerNode::handleSaveMap(
  const std::shared_ptr<SaveMap::Request> request,
  std::shared_ptr<SaveMap::Response> response)
{
  const auto format = nonEmptyOrDefault(request->file_format, default_map_format_);
  const auto path = defaultMapPath(request->file_path, format);

  setState("saving", "Saving map to " + path, 0.5F);

  std::string error_message;
  if (!writeMetadataFile(path, "map", error_message)) {
    setState("error", error_message, 1.0F);
    response->success = false;
    response->message = error_message;
    publishState();
    return;
  }

  setState("mapping", "Map saved to " + path, 1.0F);
  response->success = true;
  response->message = "Map saved to " + path;
  publishState();
}

void SystemManagerNode::handleResetSystem(
  const std::shared_ptr<ResetSystem::Request> request,
  std::shared_ptr<ResetSystem::Response> response)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    active_map_name_ = "default_map";
    state_ = "idle";
    message_ = request->clear_cache ? "System reset and cache cleared." : "System reset.";
    progress_ = 0.0F;
    building_model_ = false;
  }

  response->success = true;
  response->message = "System reset.";
  publishState();
}

rclcpp_action::GoalResponse SystemManagerNode::handleBuildModelGoal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const BuildModel::Goal> goal)
{
  (void)uuid;

  std::lock_guard<std::mutex> lock(state_mutex_);
  if (building_model_) {
    RCLCPP_WARN(get_logger(), "Rejecting build model goal: another build is running.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  RCLCPP_INFO(
    get_logger(),
    "Accepted build model goal: model='%s', output='%s'",
    goal->model_name.c_str(),
    goal->output_path.c_str());
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse SystemManagerNode::handleBuildModelCancel(
  const std::shared_ptr<GoalHandleBuildModel> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void SystemManagerNode::handleBuildModelAccepted(
  const std::shared_ptr<GoalHandleBuildModel> goal_handle)
{
  std::thread{std::bind(&SystemManagerNode::executeBuildModel, this, goal_handle)}.detach();
}

void SystemManagerNode::executeBuildModel(
  const std::shared_ptr<GoalHandleBuildModel> goal_handle)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    building_model_ = true;
    state_ = "building_model";
    message_ = "Building model.";
    progress_ = 0.0F;
  }

  const auto goal = goal_handle->get_goal();
  const std::vector<std::string> stages {
    "collecting_clouds",
    "filtering",
    "meshing",
    "optimizing",
    "exporting"
  };

  const auto total_steps = std::max(1, static_cast<int>(model_build_duration_sec_ * 10.0));
  rclcpp::Rate rate(10.0);

  for (int step = 0; step <= total_steps; ++step) {
    if (goal_handle->is_canceling()) {
      auto result = std::make_shared<BuildModel::Result>();
      result->success = false;
      result->message = "Build model goal canceled.";
      goal_handle->canceled(result);
      setState("idle", result->message, 0.0F);
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        building_model_ = false;
      }
      return;
    }

    const auto progress = static_cast<float>(step) / static_cast<float>(total_steps);
    const auto stage_index = std::min<std::size_t>(
      stages.size() - 1U,
      static_cast<std::size_t>(progress * static_cast<float>(stages.size())));

    auto feedback = std::make_shared<BuildModel::Feedback>();
    feedback->progress = progress;
    feedback->current_stage = stages[stage_index];
    goal_handle->publish_feedback(feedback);
    setState("building_model", "Building model: " + feedback->current_stage, progress);

    rate.sleep();
  }

  std::string error_message;
  if (!goal->output_path.empty()) {
    const auto model_name = nonEmptyOrDefault(goal->model_name, "model");
    const auto path = (std::filesystem::path(goal->output_path) / (model_name + ".model.txt")).string();
    if (!writeMetadataFile(path, "model", error_message)) {
      auto result = std::make_shared<BuildModel::Result>();
      result->success = false;
      result->message = error_message;
      goal_handle->abort(result);
      setState("error", error_message, 1.0F);
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        building_model_ = false;
      }
      return;
    }
  }

  auto result = std::make_shared<BuildModel::Result>();
  result->success = true;
  result->message = "Model build finished.";
  goal_handle->succeed(result);

  setState("idle", result->message, 1.0F);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    building_model_ = false;
  }
}

std::string SystemManagerNode::defaultMapPath(
  const std::string & requested_path,
  const std::string & format) const
{
  if (!requested_path.empty()) {
    return requested_path;
  }

  std::string map_name;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    map_name = active_map_name_;
  }

  const auto extension = format.empty() ? default_map_format_ : format;
  return (std::filesystem::path(map_directory_) / (map_name + "." + extension)).string();
}

bool SystemManagerNode::writeMetadataFile(
  const std::string & path,
  const std::string & artifact_type,
  std::string & error_message) const
{
  try {
    const std::filesystem::path output_path(path);
    if (output_path.has_parent_path()) {
      std::filesystem::create_directories(output_path.parent_path());
    }

    std::ofstream file(output_path);
    if (!file) {
      error_message = "Cannot open output file: " + path;
      return false;
    }

    std::string state_snapshot;
    std::string map_snapshot;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_snapshot = state_;
      map_snapshot = active_map_name_;
    }

    file << "artifact_type: " << artifact_type << '\n';
    file << "map_name: " << map_snapshot << '\n';
    file << "state: " << state_snapshot << '\n';
    file << "created_by: system_manager_node\n";
    return true;
  } catch (const std::exception & ex) {
    error_message = "Failed to write " + artifact_type + " metadata: " + ex.what();
    return false;
  }
}

}  // namespace system_manager_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<system_manager_pkg::SystemManagerNode>());
  rclcpp::shutdown();
  return 0;
}

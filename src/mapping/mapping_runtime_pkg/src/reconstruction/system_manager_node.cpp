#include "mapping_runtime_pkg/reconstruction/system_manager_node.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstddef>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "pcl_conversions/pcl_conversions.h"
#include "mapping_runtime_pkg/reconstruction/model_export_utils.hpp"
#include "mapping_runtime_pkg/common/types.hpp"

namespace mapping_runtime::reconstruction
{

using namespace std::chrono_literals;

namespace
{

std::string nonEmptyOrDefault(const std::string & value, const std::string & fallback)
{
  return value.empty() ? fallback : value;
}

std::string lowerCopy(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return value;
}

bool supportedMapFormat(const std::string & format)
{
  return format == "pcd" || format == "ply" || format == "txt" ||
         format == "yaml" || format == "map";
}

bool supportedModelFormat(const std::string & format)
{
  return format == "pcd" || format == "ply";
}

std::filesystem::path normalizedAbsolutePath(const std::filesystem::path & path)
{
  const auto absolute_path = path.is_absolute() ?
    path :
    std::filesystem::current_path() / path;
  return std::filesystem::weakly_canonical(absolute_path);
}

std::filesystem::path absoluteLexicallyNormalPath(const std::filesystem::path & path)
{
  const auto absolute_path = path.is_absolute() ?
    path :
    std::filesystem::current_path() / path;
  return absolute_path.lexically_normal();
}

bool pathIsStrictChildOf(
  const std::filesystem::path & child,
  const std::filesystem::path & parent)
{
  const auto child_text = child.lexically_normal().generic_string();
  auto parent_text = parent.lexically_normal().generic_string();
  if (parent_text.empty()) {
    return false;
  }
  if (parent_text.back() != '/') {
    parent_text.push_back('/');
  }
  return child_text.rfind(parent_text, 0) == 0;
}

bool validateNoSymlinkComponentUnderRoot(
  const std::filesystem::path & root,
  const std::filesystem::path & child,
  std::string & error_message)
{
  auto relative_path = child.lexically_relative(root);
  if (relative_path.empty()) {
    error_message = "Refusing to clear cache path outside working directory: " + child.string();
    return false;
  }

  std::filesystem::path current = root;
  for (const auto & component : relative_path) {
    if (component.empty() || component == ".") {
      continue;
    }

    current /= component;

    std::error_code status_error;
    const auto status = std::filesystem::symlink_status(current, status_error);
    if (status.type() == std::filesystem::file_type::not_found) {
      break;
    }
    if (status_error) {
      error_message = "Failed to inspect cache path component: " + current.string();
      return false;
    }
    if (std::filesystem::is_symlink(status)) {
      error_message = "Refusing to clear symlinked cache path: " + current.string();
      return false;
    }
  }

  return true;
}

bool validateRemovableCachePath(
  const std::string & configured_path,
  std::filesystem::path & cache_path,
  std::string & error_message)
{
  if (configured_path.empty()) {
    return true;
  }

  cache_path = absoluteLexicallyNormalPath(configured_path);
  const auto allowed_root = normalizedAbsolutePath(std::filesystem::current_path());
  if (allowed_root.root_path() == allowed_root) {
    error_message = "Refusing to clear cache when working directory is filesystem root.";
    return false;
  }

  if (!pathIsStrictChildOf(cache_path, allowed_root)) {
    error_message =
      "Refusing to clear cache outside working directory: " + cache_path.string();
    return false;
  }

  if (cache_path == allowed_root || cache_path.root_path() == cache_path) {
    error_message = "Refusing to clear unsafe cache path: " + cache_path.string();
    return false;
  }

  if (!validateNoSymlinkComponentUnderRoot(allowed_root, cache_path, error_message)) {
    return false;
  }

  const auto resolved_cache_path = normalizedAbsolutePath(cache_path);
  if (!pathIsStrictChildOf(resolved_cache_path, allowed_root)) {
    error_message =
      "Refusing to clear cache resolving outside working directory: " +
      resolved_cache_path.string();
    return false;
  }

  if (resolved_cache_path == allowed_root ||
    resolved_cache_path.root_path() == resolved_cache_path)
  {
    error_message = "Refusing to clear unsafe cache path: " + resolved_cache_path.string();
    return false;
  }

  return true;
}

std::string steadyStateFromSnapshot(bool mapping_active, const std::string & prior_state)
{
  if (mapping_active) {
    return "mapping";
  }
  if (prior_state == "stopped") {
    return "stopped";
  }
  return "idle";
}

}  // namespace

SystemManagerNode::SystemManagerNode(const rclcpp::NodeOptions & options)
: Node("system_manager_node", options),
  state_("idle"),
  message_("System is ready."),
  active_map_name_("default_map"),
  progress_(0.0F),
  mapping_active_(false),
  building_model_(false),
  shutdown_requested_(false),
  state_history_limit_(0U),
  reconstruction_voxel_leaf_size_m_(0.05),
  reconstruction_max_voxels_(500000U),
  mesh_rebuild_period_sec_(1.0),
  mesh_min_points_(1000U),
  mesh_search_radius_m_(0.10),
  mesh_mu_(2.5),
  mesh_max_nearest_neighbors_(50),
  mesh_preview_enabled_(true),
  mesh_preview_max_triangles_(20000U),
  reconstruction_only_while_mapping_(false),
  reconstruction_(reconstruction_voxel_leaf_size_m_, reconstruction_max_voxels_),
  reconstruction_dirty_(false)
{
  const auto state_topic =
    declare_parameter<std::string>("state_topic", "/system/state");
  model_input_topic_ =
    declare_parameter<std::string>("model_input_topic", "/model/cloud");
  const auto accumulated_cloud_topic =
    declare_parameter<std::string>("accumulated_cloud_topic", "/model/cloud/accumulated");
  const auto mesh_preview_topic =
    declare_parameter<std::string>("mesh_preview_topic", "/model/mesh_preview");
  const auto start_service =
    declare_parameter<std::string>("start_mapping_service", "/mapping/start");
  const auto stop_service =
    declare_parameter<std::string>("stop_mapping_service", "/mapping/stop");
  const auto save_service =
    declare_parameter<std::string>("save_map_service", "/mapping/save");
  const auto reset_service =
    declare_parameter<std::string>("reset_system_service", "/system/reset");
  const auto build_action =
    declare_parameter<std::string>("build_model_action", "/model/build");
  const auto state_pub_sec =
    declare_parameter<double>("state_publish_period_sec", 1.0);

  map_directory_ = declare_parameter<std::string>("map_directory", "data/maps");
  model_output_directory_ =
    declare_parameter<std::string>("model_output_directory", "data/models");
  cache_directory_ = declare_parameter<std::string>("cache_directory", "data/cache");
  default_map_format_ = declare_parameter<std::string>("default_map_format", "pcd");
  default_model_format_ = declare_parameter<std::string>("default_model_format", "ply");
  state_history_limit_ = static_cast<std::size_t>(
    std::max<i64>(1, declare_parameter<int>("state_history_limit", 50)));
  reconstruction_voxel_leaf_size_m_ = declare_parameter<double>(
    "reconstruction_voxel_leaf_size_m", 0.05);
  reconstruction_max_voxels_ = static_cast<std::size_t>(
    std::max<i64>(1, declare_parameter<int>("reconstruction_max_voxels", 500000)));
  mesh_rebuild_period_sec_ = declare_parameter<double>("mesh_rebuild_period_sec", 1.0);
  mesh_min_points_ = static_cast<std::size_t>(
    std::max<i64>(3, declare_parameter<int>("mesh_min_points", 1000)));
  mesh_search_radius_m_ = declare_parameter<double>("mesh_search_radius_m", 0.10);
  mesh_mu_ = declare_parameter<double>("mesh_mu", 2.5);
  mesh_max_nearest_neighbors_ =
    declare_parameter<int>("mesh_max_nearest_neighbors", 50);
  mesh_preview_enabled_ = declare_parameter<bool>("mesh_preview_enabled", true);
  mesh_preview_max_triangles_ = static_cast<std::size_t>(
    std::max<i64>(1, declare_parameter<int>("mesh_preview_max_triangles", 20000)));
  reconstruction_only_while_mapping_ =
    declare_parameter<bool>("reconstruction_only_while_mapping", false);

  default_map_format_ = normalizeMapFormat(default_map_format_);
  default_model_format_ = lowerCopy(nonEmptyOrDefault(default_model_format_, "ply"));
  if (!supportedModelFormat(default_model_format_)) {
    RCLCPP_WARN(
      get_logger(),
      "Unsupported default model format '%s', falling back to 'ply'.",
      default_model_format_.c_str());
    default_model_format_ = "ply";
  }

  reconstruction_voxel_leaf_size_m_ = std::max(1.0e-4, reconstruction_voxel_leaf_size_m_);
  reconstruction_max_voxels_ = std::max<std::size_t>(1U, reconstruction_max_voxels_);
  mesh_rebuild_period_sec_ = std::max(0.0, mesh_rebuild_period_sec_);
  mesh_min_points_ = std::max<std::size_t>(3U, mesh_min_points_);
  mesh_search_radius_m_ = std::max(1.0e-3, mesh_search_radius_m_);
  mesh_mu_ = std::max(1.0, mesh_mu_);
  mesh_max_nearest_neighbors_ = std::max(3, mesh_max_nearest_neighbors_);

  reconstruction_.configure(reconstruction_voxel_leaf_size_m_, reconstruction_max_voxels_);

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    appendHistoryLocked(state_, message_);
  }

  state_pub_ = create_publisher<robot_interfaces::msg::SystemState>(state_topic, 10);
  accumulated_cloud_pub_ =
    create_publisher<sensor_msgs::msg::PointCloud2>(accumulated_cloud_topic, 10);
  mesh_preview_pub_ =
    create_publisher<visualization_msgs::msg::Marker>(mesh_preview_topic, 10);
  model_cloud_sub_ = create_subscription<robot_interfaces::msg::ModelCloud>(
    model_input_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&SystemManagerNode::modelCloudCallback, this, std::placeholders::_1));
  state_timer_ = create_wall_timer(
    std::chrono::duration<double>(state_pub_sec),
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

  build_model_server_ = rclcpp_action::create_server<BuildModel>(
    this,
    build_action,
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
      &SystemManagerNode::handleBuildAccepted,
      this,
      std::placeholders::_1));

  reconstruction_thread_ = std::thread(&SystemManagerNode::reconstructionWorkerLoop, this);

  RCLCPP_INFO(
    get_logger(),
    "System manager started: model_input='%s', accumulated='%s', mesh_preview='%s'",
    model_input_topic_.c_str(),
    accumulated_cloud_topic.c_str(),
    mesh_preview_topic.c_str());
  RCLCPP_INFO(
    get_logger(),
    "reconstruction voxel=%.3f m max_voxels=%zu mesh_min_points=%zu mesh_period=%.3f s",
    reconstruction_voxel_leaf_size_m_,
    reconstruction_max_voxels_,
    mesh_min_points_,
    mesh_rebuild_period_sec_);
}

SystemManagerNode::~SystemManagerNode()
{
  shutdown_requested_.store(true);
  reconstruction_cv_.notify_all();

  if (reconstruction_thread_.joinable()) {
    reconstruction_thread_.join();
  }

  std::thread thread_to_join;
  {
    std::lock_guard<std::mutex> lock(build_thread_mutex_);
    if (build_thread_.joinable()) {
      thread_to_join = std::move(build_thread_);
    }
  }

  if (thread_to_join.joinable()) {
    thread_to_join.join();
  }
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
  appendHistoryLocked(state_, message_);
}

void SystemManagerNode::handleStartMapping(
  const std::shared_ptr<StartMapping::Request> request,
  std::shared_ptr<StartMapping::Response> response)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (mapping_active_) {
      response->success = false;
      response->message = "Mapping is already running.";
      return;
    }
    if (building_model_) {
      response->success = false;
      response->message = "Cannot start mapping while model building is running.";
      return;
    }
  }

  {
    std::lock_guard<std::mutex> lock(reconstruction_mutex_);
    clearReconstructionLocked();
  }
  publishClearedReconstruction();

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    active_map_name_ = sanitizeArtifactName(request->map_name, "default_map");
    state_ = "mapping";
    message_ = "Mapping started: " + active_map_name_;
    progress_ = 0.0F;
    mapping_active_ = true;
    appendHistoryLocked(state_, message_);
  }

  response->success = true;
  response->message = "Mapping started.";
  publishState();
}

void SystemManagerNode::handleStopMapping(
  const std::shared_ptr<StopMapping::Request> request,
  std::shared_ptr<StopMapping::Response> response)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!mapping_active_) {
      response->success = false;
      response->message = "Mapping is not running.";
      return;
    }
  }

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

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_ = "stopped";
    message_ = "Mapping stopped.";
    progress_ = 1.0F;
    mapping_active_ = false;
    appendHistoryLocked(state_, message_);
  }

  response->success = true;
  response->message = "Mapping stopped.";
  publishState();
}

void SystemManagerNode::handleSaveMap(
  const std::shared_ptr<SaveMap::Request> request,
  std::shared_ptr<SaveMap::Response> response)
{
  const auto format = normalizeMapFormat(
    nonEmptyOrDefault(
      request->file_format,
      default_map_format_));
  const auto path = defaultMapPath(request->file_path, format);
  bool was_mapping_active = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    was_mapping_active = mapping_active_;
  }

  setState("saving", "Saving map to " + path, 0.5F);

  std::string error_message;
  if (!writeMetadataFile(path, "map", error_message)) {
    setState("error", error_message, 1.0F);
    response->success = false;
    response->message = error_message;
    publishState();
    return;
  }

  setState(was_mapping_active ? "mapping" : "idle", "Map saved to " + path, 1.0F);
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
    if (building_model_) {
      response->success = false;
      response->message = "Cannot reset while model building is running.";
      return;
    }
  }

  if (request->clear_cache) {
    std::string error_message;
    if (!clearCache(error_message)) {
      setState("error", error_message, 1.0F);
      response->success = false;
      response->message = error_message;
      publishState();
      return;
    }
  }

  {
    std::lock_guard<std::mutex> lock(reconstruction_mutex_);
    clearReconstructionLocked();
  }
  publishClearedReconstruction();

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    active_map_name_ = "default_map";
    state_ = "idle";
    message_ = request->clear_cache ? "System reset and cache cleared." : "System reset.";
    progress_ = 0.0F;
    mapping_active_ = false;
    building_model_ = false;
    appendHistoryLocked(state_, message_);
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
  building_model_ = true;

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

void SystemManagerNode::handleBuildAccepted(
  const std::shared_ptr<GoalHandleBuildModel> goal_handle)
{
  std::lock_guard<std::mutex> lock(build_thread_mutex_);
  if (build_thread_.joinable()) {
    build_thread_.join();
  }

  build_thread_ = std::thread(&SystemManagerNode::executeBuildModel, this, goal_handle);
}

void SystemManagerNode::executeBuildModel(
  const std::shared_ptr<GoalHandleBuildModel> goal_handle)
{
  std::string prior_state;
  bool mapping_active_snapshot = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    prior_state = state_;
    mapping_active_snapshot = mapping_active_;
    state_ = "building_model";
    message_ = "Building model.";
    progress_ = 0.0F;
    appendHistoryLocked(state_, message_);
  }
  const auto steady_state_after_build =
    steadyStateFromSnapshot(mapping_active_snapshot, prior_state);

  auto finishWithResult =
    [this](
    const std::shared_ptr<GoalHandleBuildModel> & handle,
    bool success,
    const std::string & state,
    const std::string & message,
    float progress) {
      auto result = std::make_shared<BuildModel::Result>();
      result->success = success;
      result->message = message;
      if (success) {
        handle->succeed(result);
      } else if (handle->is_canceling()) {
        handle->canceled(result);
      } else {
        handle->abort(result);
      }
      setState(state, message, progress);
      std::lock_guard<std::mutex> lock(state_mutex_);
      building_model_ = false;
    };

  auto publishFeedback =
    [this, &goal_handle](
    float progress,
    const std::string & stage,
    const std::string & message) {
      auto feedback = std::make_shared<BuildModel::Feedback>();
      feedback->progress = progress;
      feedback->current_stage = stage;
      goal_handle->publish_feedback(feedback);
      setState("building_model", message, progress);
    };

  auto canceledOrInterrupted =
    [this, &goal_handle, &finishWithResult, &steady_state_after_build]() -> bool {
      if (shutdown_requested_.load()) {
        finishWithResult(
          goal_handle,
          false,
          steady_state_after_build,
          "Build model interrupted by shutdown.",
          0.0F);
        return true;
      }
      if (goal_handle->is_canceling()) {
        finishWithResult(
          goal_handle,
          false,
          steady_state_after_build,
          "Build model goal canceled.",
          0.0F);
        return true;
      }
      return false;
    };

  if (canceledOrInterrupted()) {
    return;
  }

  publishFeedback(0.10F, "snapshotting", "Building model: snapshotting accumulated cloud");

  sensor_msgs::msg::PointCloud2 model_cloud;
  pcl::PolygonMesh model_mesh;
  std::string cloud_type;
  std::size_t triangle_count = 0U;
  std::string error_message;
  if (!buildModelArtifacts(
      model_cloud,
      model_mesh,
      cloud_type,
      triangle_count,
      error_message))
  {
    finishWithResult(goal_handle, false, "error", error_message, 1.0F);
    return;
  }

  if (canceledOrInterrupted()) {
    return;
  }

  const auto model_name = sanitizeArtifactName(goal_handle->get_goal()->model_name, "model");
  const auto artifact_paths =
    resolveModelArtifactPaths(goal_handle->get_goal()->output_path, model_name);

  publishFeedback(
    0.45F,
    "exporting_cloud",
    "Building model: exporting accumulated cloud to " + artifact_paths.cloud_path.string());

  if (!exportPointCloudFile(model_cloud, artifact_paths.cloud_path, error_message)) {
    finishWithResult(goal_handle, false, "error", error_message, 1.0F);
    return;
  }

  if (canceledOrInterrupted()) {
    return;
  }

  publishFeedback(
    0.75F,
    "exporting_mesh",
    "Building model: exporting mesh to " + artifact_paths.mesh_path.string());

  if (!exportPolygonMeshFile(model_mesh, artifact_paths.mesh_path, error_message)) {
    finishWithResult(goal_handle, false, "error", error_message, 1.0F);
    return;
  }

  if (canceledOrInterrupted()) {
    return;
  }

  publishFeedback(0.90F, "writing_metadata", "Building model: writing metadata");

  if (!writeModelMetadataFile(
      artifact_paths.metadata_path,
      model_name,
      artifact_paths,
      cloud_type,
      pointCount(model_cloud),
      triangle_count,
      error_message))
  {
    finishWithResult(goal_handle, false, "error", error_message, 1.0F);
    return;
  }

  std::ostringstream message;
  message << "Model build finished: cloud=" << artifact_paths.cloud_path.string()
          << ", mesh=" << artifact_paths.mesh_path.string()
          << " (" << pointCount(model_cloud) << " points, "
          << triangle_count << " triangles";
  if (!cloud_type.empty()) {
    message << ", type=" << cloud_type;
  }
  message << ")";
  finishWithResult(goal_handle, true, steady_state_after_build, message.str(), 1.0F);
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

  const auto extension = normalizeMapFormat(format.empty() ? default_map_format_ : format);
  return (std::filesystem::path(map_directory_) /
         (sanitizeArtifactName(map_name, "default_map") + "." + extension)).string();
}

SystemManagerNode::ModelArtifactPaths SystemManagerNode::resolveModelArtifactPaths(
  const std::string & requested_path,
  const std::string & model_name) const
{
  const auto safe_model_name = sanitizeArtifactName(model_name, "model");
  const auto fallback_format = supportedModelFormat(default_model_format_) ?
    default_model_format_ :
    "ply";

  ModelArtifactPaths paths;
  if (requested_path.empty()) {
    const auto base_dir = std::filesystem::path(model_output_directory_);
    paths.cloud_path = base_dir / (safe_model_name + ".cloud." + fallback_format);
    paths.mesh_path = base_dir / (safe_model_name + ".mesh.ply");
    paths.metadata_path = base_dir / (safe_model_name + ".model.txt");
    return paths;
  }

  const auto requested = std::filesystem::path(requested_path);
  auto extension = lowerCopy(requested.extension().string());
  while (!extension.empty() && extension.front() == '.') {
    extension.erase(extension.begin());
  }

  if (supportedModelFormat(extension)) {
    const auto stem = sanitizeArtifactName(requested.stem().string(), safe_model_name);
    const auto parent =
      requested.has_parent_path() ? requested.parent_path() : std::filesystem::path(".");
    paths.cloud_path = requested;
    paths.mesh_path = parent / (stem + ".mesh.ply");
    paths.metadata_path = parent / (stem + ".model.txt");
    return paths;
  }

  if (requested.has_extension()) {
    const auto stem = sanitizeArtifactName(requested.stem().string(), safe_model_name);
    const auto parent =
      requested.has_parent_path() ? requested.parent_path() : std::filesystem::path(".");
    paths.cloud_path = parent / (stem + ".cloud." + fallback_format);
    paths.mesh_path = parent / (stem + ".mesh.ply");
    paths.metadata_path = parent / (stem + ".model.txt");
    return paths;
  }

  const auto base_dir = requested;
  paths.cloud_path = base_dir / (safe_model_name + ".cloud." + fallback_format);
  paths.mesh_path = base_dir / (safe_model_name + ".mesh.ply");
  paths.metadata_path = base_dir / (safe_model_name + ".model.txt");
  return paths;
}

void SystemManagerNode::modelCloudCallback(robot_interfaces::msg::ModelCloud::ConstSharedPtr msg)
{
  if (!msg || pointCount(msg->cloud) == 0U) {
    return;
  }

  if (msg->cloud.header.frame_id.empty()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      5000,
      "Ignoring /model/cloud message with empty frame_id.");
    return;
  }

  if (reconstruction_only_while_mapping_) {
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    if (!mapping_active_) {
      return;
    }
  }

  pcl::PointCloud<pcl::PointXYZRGB> input_cloud;
  std::string error_message;
  if (!toPointXYZRGBCloud(msg->cloud, input_cloud, error_message)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      3000,
      "Failed to convert /model/cloud for reconstruction: %s",
      error_message.c_str());
    return;
  }
  if (input_cloud.empty()) {
    return;
  }

  bool frame_changed = false;
  {
    std::lock_guard<std::mutex> lock(reconstruction_mutex_);
    if (!reconstruction_.empty() && reconstruction_.frameId() != msg->cloud.header.frame_id) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "Accumulated reconstruction frame changed from '%s' to '%s'; clearing old model.",
        reconstruction_.frameId().c_str(),
        msg->cloud.header.frame_id.c_str());
      clearReconstructionLocked();
      frame_changed = true;
    }

    reconstruction_.accumulate(
      input_cloud,
      msg->cloud.header.frame_id,
      msg->cloud.header.stamp);
    if (!msg->cloud_type.empty()) {
      latest_cloud_type_ = msg->cloud_type;
    }
    reconstruction_dirty_ = true;
  }

  if (frame_changed) {
    publishClearedReconstruction();
  }
  reconstruction_cv_.notify_one();
}

void SystemManagerNode::reconstructionWorkerLoop()
{
  auto last_publish_time = std::chrono::steady_clock::time_point::min();

  while (rclcpp::ok() && !shutdown_requested_.load()) {
    std::unique_lock<std::mutex> lock(reconstruction_mutex_);
    reconstruction_cv_.wait(
      lock, [this]() {
        return shutdown_requested_.load() || reconstruction_dirty_;
      });

    if (shutdown_requested_.load()) {
      return;
    }

    if (mesh_rebuild_period_sec_ > 0.0 &&
      last_publish_time != std::chrono::steady_clock::time_point::min())
    {
      const auto deadline =
        last_publish_time + std::chrono::duration<double>(mesh_rebuild_period_sec_);
      if (std::chrono::steady_clock::now() < deadline) {
        reconstruction_cv_.wait_until(
          lock,
          deadline,
          [this]() {
            return shutdown_requested_.load();
          });
        if (shutdown_requested_.load()) {
          return;
        }
      }
    }

    auto snapshot = reconstruction_.snapshotCloud();
    const auto frame_id = reconstruction_.frameId();
    const auto stamp = reconstruction_.stamp();
    reconstruction_dirty_ = false;
    lock.unlock();

    sensor_msgs::msg::PointCloud2 accumulated_cloud_msg;
    pcl::toROSMsg(*snapshot, accumulated_cloud_msg);
    accumulated_cloud_msg.header.frame_id = frame_id;
    accumulated_cloud_msg.header.stamp = stamp;
    accumulated_cloud_pub_->publish(accumulated_cloud_msg);

    pcl::PolygonMesh mesh;
    bool have_mesh = false;
    if (mesh_preview_enabled_ && snapshot->size() >= mesh_min_points_) {
      std::string mesh_error;
      if (buildGreedyProjectionMesh(
          *snapshot,
          mesh_search_radius_m_,
          mesh_mu_,
          mesh_max_nearest_neighbors_,
          mesh,
          mesh_error))
      {
        mesh_preview_pub_->publish(
          makeMeshPreviewMarker(mesh, frame_id, stamp, mesh_preview_max_triangles_));
        have_mesh = true;
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          5000,
          "Realtime mesh preview update failed: %s",
          mesh_error.c_str());
      }
    }

    if (mesh_preview_enabled_ && !have_mesh) {
      mesh_preview_pub_->publish(makeMeshPreviewDeleteMarker(frame_id, stamp));
    }

    {
      std::lock_guard<std::mutex> publish_lock(reconstruction_mutex_);
      last_published_frame_id_ = frame_id;
      last_published_stamp_ = stamp;
      latest_mesh_ = have_mesh ? mesh : pcl::PolygonMesh{};
    }
    last_publish_time = std::chrono::steady_clock::now();
  }
}

bool SystemManagerNode::snapshotAccumulatedCloud(
  sensor_msgs::msg::PointCloud2 & cloud,
  std::string & cloud_type,
  std::string & error_message) const
{
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr snapshot;
  std::string frame_id;
  builtin_interfaces::msg::Time stamp;
  {
    std::lock_guard<std::mutex> lock(reconstruction_mutex_);
    if (reconstruction_.empty()) {
      error_message = "No accumulated /model/cloud data is available for model export.";
      return false;
    }
    snapshot = reconstruction_.snapshotCloud();
    frame_id = reconstruction_.frameId();
    stamp = reconstruction_.stamp();
    cloud_type = latest_cloud_type_;
  }

  if (!snapshot || snapshot->empty()) {
    error_message = "Accumulated reconstruction is empty after voxel filtering.";
    return false;
  }

  pcl::toROSMsg(*snapshot, cloud);
  cloud.header.frame_id = frame_id;
  cloud.header.stamp = stamp;
  if (cloud_type.empty()) {
    cloud_type = "accumulated_cloud";
  }
  return true;
}

bool SystemManagerNode::buildModelArtifacts(
  sensor_msgs::msg::PointCloud2 & cloud,
  pcl::PolygonMesh & mesh,
  std::string & cloud_type,
  std::size_t & triangle_count,
  std::string & error_message) const
{
  triangle_count = 0U;
  if (!snapshotAccumulatedCloud(cloud, cloud_type, error_message)) {
    return false;
  }

  const auto points = pointCount(cloud);
  if (points < mesh_min_points_) {
    std::ostringstream message;
    message << "Accumulated reconstruction has only " << points
            << " points, below mesh threshold " << mesh_min_points_ << '.';
    error_message = message.str();
    return false;
  }

  pcl::PointCloud<pcl::PointXYZRGB> pcl_cloud;
  if (!toPointXYZRGBCloud(cloud, pcl_cloud, error_message)) {
    return false;
  }

  if (!buildGreedyProjectionMesh(
      pcl_cloud,
      mesh_search_radius_m_,
      mesh_mu_,
      mesh_max_nearest_neighbors_,
      mesh,
      error_message))
  {
    return false;
  }

  triangle_count = countMeshTriangles(mesh);
  if (triangle_count == 0U) {
    error_message = "Mesh generation finished but produced no triangles.";
    return false;
  }

  return true;
}

void SystemManagerNode::clearReconstructionLocked()
{
  reconstruction_.clear();
  latest_cloud_type_.clear();
  latest_mesh_ = pcl::PolygonMesh{};
  reconstruction_dirty_ = false;
}

void SystemManagerNode::clearPublishedReconstructionLocked()
{
  last_published_frame_id_.clear();
  last_published_stamp_ = builtin_interfaces::msg::Time{};
  latest_mesh_ = pcl::PolygonMesh{};
}

void SystemManagerNode::publishClearedReconstruction()
{
  std::string frame_id;
  builtin_interfaces::msg::Time stamp;
  {
    std::lock_guard<std::mutex> lock(reconstruction_mutex_);
    frame_id = last_published_frame_id_;
    stamp = last_published_stamp_;
    clearPublishedReconstructionLocked();
  }

  if (frame_id.empty()) {
    return;
  }
  if (stamp.sec == 0 && stamp.nanosec == 0U) {
    stamp = get_clock()->now();
  }

  pcl::PointCloud<pcl::PointXYZRGB> empty_cloud;
  sensor_msgs::msg::PointCloud2 empty_cloud_msg;
  pcl::toROSMsg(empty_cloud, empty_cloud_msg);
  empty_cloud_msg.header.frame_id = frame_id;
  empty_cloud_msg.header.stamp = stamp;
  accumulated_cloud_pub_->publish(empty_cloud_msg);
  mesh_preview_pub_->publish(makeMeshPreviewDeleteMarker(frame_id, stamp));
}

bool SystemManagerNode::writeMetadataFile(
  const std::filesystem::path & path,
  const std::string & artifact_type,
  std::string & error_message) const
{
  try {
    if (path.has_parent_path()) {
      std::filesystem::create_directories(path.parent_path());
    }

    std::ofstream file(path);
    if (!file) {
      error_message = "Cannot open output file: " + path.string();
      return false;
    }

    std::string state_snapshot;
    std::string map_snapshot;
    std::vector<std::string> history_snapshot;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_snapshot = state_;
      map_snapshot = active_map_name_;
      history_snapshot = state_history_;
    }

    file << "artifact_type: " << artifact_type << '\n';
    file << "map_name: " << map_snapshot << '\n';
    file << "state: " << state_snapshot << '\n';
    file << "created_at: " << currentWallTimeString() << '\n';
    file << "created_by: system_manager_node\n";
    file << "history:\n";
    for (const auto & entry : history_snapshot) {
      file << "  - " << entry << '\n';
    }
    return true;
  } catch (const std::exception & ex) {
    error_message = "Failed to write " + artifact_type + " metadata: " + ex.what();
    return false;
  }
}

bool SystemManagerNode::writeModelMetadataFile(
  const std::filesystem::path & path,
  const std::string & model_name,
  const ModelArtifactPaths & artifact_paths,
  const std::string & cloud_type,
  std::size_t point_count,
  std::size_t triangle_count,
  std::string & error_message) const
{
  try {
    if (path.has_parent_path()) {
      std::filesystem::create_directories(path.parent_path());
    }

    std::ofstream file(path);
    if (!file) {
      error_message = "Cannot open model metadata file: " + path.string();
      return false;
    }

    std::string state_snapshot;
    std::string map_snapshot;
    std::vector<std::string> history_snapshot;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_snapshot = state_;
      map_snapshot = active_map_name_;
      history_snapshot = state_history_;
    }

    file << "artifact_type: model\n";
    file << "model_name: " << model_name << '\n';
    file << "map_name: " << map_snapshot << '\n';
    file << "state: " << state_snapshot << '\n';
    file << "created_at: " << currentWallTimeString() << '\n';
    file << "created_by: system_manager_node\n";
    file << "cloud_path: " << artifact_paths.cloud_path.string() << '\n';
    file << "mesh_path: " << artifact_paths.mesh_path.string() << '\n';
    file << "metadata_path: " << artifact_paths.metadata_path.string() << '\n';
    file << "point_count: " << point_count << '\n';
    file << "triangle_count: " << triangle_count << '\n';
    file << "cloud_type: " << nonEmptyOrDefault(cloud_type, "accumulated_cloud") << '\n';
    file << "history:\n";
    for (const auto & entry : history_snapshot) {
      file << "  - " << entry << '\n';
    }
    return true;
  } catch (const std::exception & ex) {
    error_message = "Failed to write model metadata: " + std::string(ex.what());
    return false;
  }
}

void SystemManagerNode::appendHistoryLocked(
  const std::string & state,
  const std::string & message)
{
  std::ostringstream entry;
  entry << currentWallTimeString() << " | " << state << " | " << message;
  state_history_.push_back(entry.str());
  if (state_history_.size() > state_history_limit_) {
    state_history_.erase(
      state_history_.begin(),
      state_history_.begin() + static_cast<std::ptrdiff_t>(
        state_history_.size() - state_history_limit_));
  }
}

std::string SystemManagerNode::sanitizeArtifactName(
  const std::string & value,
  const std::string & fallback) const
{
  std::string output;
  output.reserve(value.size());

  for (const auto c : value) {
    const auto uc = static_cast<unsigned char>(c);
    if (std::isalnum(uc) || c == '_' || c == '-' || c == '.') {
      output.push_back(c);
    } else if (std::isspace(uc)) {
      output.push_back('_');
    }
  }

  while (!output.empty() && output.front() == '.') {
    output.erase(output.begin());
  }
  while (!output.empty() && output.back() == '.') {
    output.pop_back();
  }
  if (output.empty()) {
    output = fallback;
  }
  if (output.size() > 80U) {
    output.resize(80U);
  }
  return output;
}

std::string SystemManagerNode::normalizeMapFormat(const std::string & format) const
{
  auto normalized = lowerCopy(nonEmptyOrDefault(format, "pcd"));
  while (!normalized.empty() && normalized.front() == '.') {
    normalized.erase(normalized.begin());
  }

  if (supportedMapFormat(normalized)) {
    return normalized;
  }

  const auto default_format = lowerCopy(default_map_format_);
  const auto fallback = supportedMapFormat(default_format) ? default_format : "pcd";
  RCLCPP_WARN(
    get_logger(),
    "Unsupported map format '%s', falling back to '%s'.",
    format.c_str(),
    fallback.c_str());
  return fallback;
}

bool SystemManagerNode::clearCache(std::string & error_message) const
{
  try {
    if (cache_directory_.empty()) {
      return true;
    }

    std::filesystem::path cache_path;
    if (!validateRemovableCachePath(cache_directory_, cache_path, error_message)) {
      return false;
    }

    if (std::filesystem::exists(cache_path)) {
      std::filesystem::remove_all(cache_path);
    }
    std::filesystem::create_directories(cache_path);
    return true;
  } catch (const std::exception & ex) {
    error_message = "Failed to clear cache directory: " + std::string(ex.what());
    return false;
  }
}

std::string SystemManagerNode::currentWallTimeString() const
{
  const auto now = std::chrono::system_clock::now();
  const auto now_time = std::chrono::system_clock::to_time_t(now);
  std::tm local_time {};
#ifdef _WIN32
  localtime_s(&local_time, &now_time);
#else
  localtime_r(&now_time, &local_time);
#endif

  std::ostringstream out;
  out << std::put_time(&local_time, "%Y-%m-%d %H:%M:%S");
  return out.str();
}

}  // namespace mapping_runtime::reconstruction

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mapping_runtime::reconstruction::SystemManagerNode>());
  rclcpp::shutdown();
  return 0;
}

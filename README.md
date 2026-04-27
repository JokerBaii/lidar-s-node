# multi_sensor_mapping_ws

三机分布式多传感器建模系统。项目基于 ROS 2 工作空间组织，用于接入深度摄像头和激光雷达，对点云进行滤波、坐标对齐、融合，并通过通信桥发送到建模/可视化端。

当前仓库已经完成多包结构、接口包、配置目录和 launch 目录的搭建；多数节点源码、参数文件和 launch 文件仍处于占位阶段，适合作为后续实现的工程骨架。

## 系统架构

```text
Fedora 传感器端
  depth_camera_pkg
  sensor_bringup
        |
        | depth image / camera cloud
        v
Ubuntu 主控与点云处理端
  lidar_pkg
  cloud_processing_pkg
  cloud_fusion_pkg
  system_manager_pkg
  mapping_bringup
        |
        | fused cloud / key frame / model command
        v
Windows 建模与可视化端
  model_bridge_pkg
  modeling / visualization / export
```

三台机器的职责：

- Fedora：深度摄像头采集，将深度图或相机点云发布到 ROS 2 网络。
- Ubuntu：接入雷达数据，完成点云滤波、降采样、外参对齐、点云融合和系统状态管理。
- Windows：接收融合点云或关键帧数据，进行建模、可视化和模型导出。

## 目录结构

```text
multi_sensor_mapping_ws/
├── README.md
├── scripts/                    # 网络、时间同步、运行脚本入口
├── src/
│   ├── robot_interfaces/        # 自定义 msg/srv/action
│   ├── depth_camera_pkg/        # 深度摄像头采集与深度图转点云
│   ├── lidar_pkg/               # 激光雷达驱动/点云输入
│   ├── cloud_processing_pkg/    # 点云滤波、离群点去除、体素降采样
│   ├── cloud_fusion_pkg/        # 多源点云同步、TF 对齐与融合
│   ├── model_bridge_pkg/        # 点云序列化、TCP/WebSocket 通信桥
│   ├── system_manager_pkg/      # 建图流程、状态和服务控制
│   ├── sensor_bringup/          # 传感器端启动入口
│   └── mapping_bringup/         # 总启动入口和多机启动配置
├── build/                       # colcon 构建产物
├── install/                     # colcon 安装产物
└── log/                         # colcon 日志
```

建议提交代码时只保留 `src/`、`scripts/`、`README.md` 等源文件，`build/`、`install/`、`log/` 通常应加入 `.gitignore`。

## 功能包说明

| 包名 | 作用 |
| --- | --- |
| `robot_interfaces` | 定义系统内部通信接口，包括关键帧、模型点云、系统状态、建图服务和建模 action。 |
| `depth_camera_pkg` | 计划负责深度摄像头数据采集、深度图发布、深度图转点云。 |
| `lidar_pkg` | 计划负责激光雷达数据接入和雷达坐标系 TF。 |
| `cloud_processing_pkg` | 计划负责点云预处理，包括直通滤波、体素降采样、离群点滤波，以及相机/雷达点云过滤节点。 |
| `cloud_fusion_pkg` | 计划负责多传感器点云时间同步、外参变换、坐标统一和融合输出。 |
| `model_bridge_pkg` | 计划负责将融合点云或关键帧序列化，并通过 TCP/WebSocket 发送到建模端。 |
| `system_manager_pkg` | 计划负责开始建图、停止建图、保存地图、重置系统、状态发布等流程控制。 |
| `sensor_bringup` | Fedora 传感器端启动包。 |
| `mapping_bringup` | Ubuntu/Windows/单机调试等总启动入口。 |

## 自定义接口

接口定义位于 `src/robot_interfaces/`。

### Messages

- `KeyFrame.msg`
  - `std_msgs/Header header`
  - `sensor_msgs/PointCloud2 cloud`
  - `geometry_msgs/Pose pose`
  - `uint32 keyframe_id`

- `ModelCloud.msg`
  - `std_msgs/Header header`
  - `sensor_msgs/PointCloud2 cloud`
  - `string cloud_type`
  - `uint32 cloud_id`

- `SystemState.msg`
  - `std_msgs/Header header`
  - `string state`
  - `string message`
  - `float32 progress`

### Services

- `StartMapping.srv`：输入 `map_name`，返回是否成功和消息。
- `StopMapping.srv`：输入 `save_before_stop`，返回是否成功和消息。
- `SaveMap.srv`：输入 `file_path`、`file_format`，返回是否成功和消息。
- `ResetSystem.srv`：输入 `clear_cache`，返回是否成功和消息。

### Actions

- `BuildModel.action`
  - Goal：`model_name`、`output_path`
  - Result：`success`、`message`
  - Feedback：`progress`、`current_stage`

## 环境依赖

推荐环境：

- Ubuntu 22.04
- ROS 2 Humble
- C++17
- colcon
- PCL / pcl_ros / pcl_conversions
- TF2 相关包
- OpenCV 相关包：`image_transport`、`cv_bridge`

安装常用依赖示例：

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  ros-humble-rclcpp \
  ros-humble-std-msgs \
  ros-humble-sensor-msgs \
  ros-humble-geometry-msgs \
  ros-humble-tf2 \
  ros-humble-tf2-ros \
  ros-humble-tf2-sensor-msgs \
  ros-humble-message-filters \
  ros-humble-pcl-ros \
  ros-humble-pcl-conversions \
  ros-humble-image-transport \
  ros-humble-cv-bridge
```

如果使用其他 ROS 2 发行版，请将命令中的 `humble` 替换为对应版本。

## 编译

在工作空间根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

只编译接口包：

```bash
colcon build --packages-select robot_interfaces --symlink-install
source install/setup.bash
```

检查接口是否生成成功：

```bash
ros2 interface list | grep robot_interfaces
ros2 interface show robot_interfaces/msg/KeyFrame
ros2 interface show robot_interfaces/srv/StartMapping
ros2 interface show robot_interfaces/action/BuildModel
```

## 启动规划

当前 `launch/` 文件仍为空文件，下面是预期启动入口：

```bash
# Fedora：启动深度摄像头采集
ros2 launch mapping_bringup fedora_depth_camera.launch.py

# Ubuntu：启动雷达、点云处理、融合、系统管理
ros2 launch mapping_bringup ubuntu_mapping.launch.py

# Windows 或建模端：启动接收桥
ros2 launch mapping_bringup windows_receiver.launch.py

# 单机调试：一次性启动全部节点
ros2 launch mapping_bringup all_in_one.launch.py
```

在 launch 文件补齐前，可以先用 `ros2 run` 按包内节点逐个调试。当前 CMakeLists 中尚未注册可执行节点，后续实现节点时需要添加 `add_executable()`、`ament_target_dependencies()` 和 `install(TARGETS ...)`。

## 配置文件规划

配置文件均已预留在各包的 `config/` 目录中：

| 文件 | 计划内容 |
| --- | --- |
| `src/depth_camera_pkg/config/camera_params.yaml` | 深度摄像头分辨率、帧率、内参、深度尺度、话题名。 |
| `src/depth_camera_pkg/config/camera_tf.yaml` | `camera_link` 到其他坐标系的静态变换。 |
| `src/lidar_pkg/config/lidar_params.yaml` | 雷达型号、扫描频率、点云话题、驱动参数。 |
| `src/lidar_pkg/config/lidar_tf.yaml` | `lidar_link` 到机器人或地图坐标系的静态变换。 |
| `src/cloud_processing_pkg/config/cloud_filter_params.yaml` | 直通滤波范围、体素大小、离群点滤波参数。 |
| `src/cloud_fusion_pkg/config/extrinsic_params.yaml` | 相机、雷达与融合目标坐标系之间的外参。 |
| `src/cloud_fusion_pkg/config/fusion_params.yaml` | 同步策略、时间容差、融合输出 frame、输出话题。 |
| `src/model_bridge_pkg/config/bridge_params.yaml` | TCP/WebSocket 地址、端口、发送频率、序列化格式。 |
| `src/system_manager_pkg/config/system_params.yaml` | 建图状态机、保存路径、超时和流程控制参数。 |
| `src/mapping_bringup/config/topics.yaml` | 全局话题命名约定。 |
| `src/mapping_bringup/config/frames.yaml` | 全局坐标系命名约定。 |
| `src/mapping_bringup/config/qos.yaml` | 点云、状态、服务相关 QoS。 |
| `src/mapping_bringup/config/machine_config.yaml` | 三机 IP、角色、DDS/ROS_DOMAIN_ID 等网络配置。 |
| `src/mapping_bringup/config/common.yaml` | 多包共享参数。 |

## 推荐话题与坐标系

建议后续实现时统一使用以下命名，便于跨包协作：

| 类型 | 建议名称 |
| --- | --- |
| 原始相机点云 | `/camera/cloud/raw` |
| 过滤后相机点云 | `/camera/cloud/filtered` |
| 原始雷达点云 | `/lidar/cloud/raw` |
| 过滤后雷达点云 | `/lidar/cloud/filtered` |
| 融合点云 | `/fusion/cloud` |
| 关键帧 | `/mapping/keyframe` |
| 建模点云 | `/model/cloud` |
| 系统状态 | `/system/state` |
| 地图坐标系 | `map` |
| 机器人基坐标系 | `base_link` |
| 相机坐标系 | `camera_link` |
| 雷达坐标系 | `lidar_link` |

## 开发路线

当前建议按下面顺序推进：

1. 在 `cloud_processing_pkg` 中实现 `lidar_filter_node`，先完成雷达点云滤波和降采样。
2. 在 `cloud_processing_pkg` 中实现 `camera_cloud_filter_node`，完成相机点云滤波。
3. 补齐静态 TF，明确 `map`、`base_link`、`lidar_link`、`camera_link` 的关系。
4. 在 `cloud_fusion_pkg` 中实现 `cloud_fusion_node`，完成点云同步、外参变换和融合发布。
5. 在 `model_bridge_pkg` 中实现 `model_bridge_node`，完成融合点云发送到建模端。
6. 在 `system_manager_pkg` 中实现 `system_manager_node`，完成状态机、服务和 action 控制。
7. 补齐 `mapping_bringup` 和 `sensor_bringup` 的 launch 文件，支持三机启动和单机调试。

## 多机运行注意事项

三台机器需要处在可互相访问的网络中，并保持 ROS 2 DDS 配置一致。

建议检查：

```bash
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

时间同步建议使用 NTP/chrony，避免多传感器时间戳差异过大影响点云同步。

网络连通性检查：

```bash
ping <fedora_ip>
ping <ubuntu_ip>
ping <windows_ip>
```

ROS 2 话题检查：

```bash
ros2 topic list
ros2 topic hz /fusion/cloud
ros2 topic echo /system/state
```

## 当前状态


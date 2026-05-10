# multi_sensor_mapping_ws

三机分布式多传感器建模系统。项目基于 ROS 2 工作空间组织，用于接入深度摄像头和激光雷达。雷达侧建图和点云预处理交给 FAST-LIO2，本工程负责接入 FAST-LIO2 输出、统一话题、融合扩展、系统控制，并通过通信桥发送到建模/可视化端。

当前仓库已经完成多包结构、接口包、核心节点、参数文件和 launch 入口的搭建。深度图转点云、FAST-LIO2 点云桥接、体素与元感知点云融合、模型端 TCP/WebSocket 发送桥，以及系统状态/服务/action 管理都已提供可编译、可联调的工程实现，可作为上机部署和后续算法增强的工程底座。

## 系统架构

```text
Fedora 传感器端
  depth_camera_pkg
  sensor_bringup
        |
        | depth image / camera cloud
        v
Ubuntu 主控与 FAST-LIO2 建图端
  livox_ros_driver2
  fast_lio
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
- Ubuntu：接入雷达/IMU 数据，运行 FAST-LIO2，转发注册点云，并完成融合扩展和系统状态管理。
- Windows：接收融合点云或关键帧数据，进行建模、可视化和模型导出。

## 目录结构

```text
multi_sensor_mapping_ws/
├── README.md
├── Containerfile               # 统一 ROS 2 Humble 容器镜像
├── compose/                    # 三端容器启动示例
├── container/                  # 容器入口脚本
├── scripts/
│   ├── compile/                # 本机/容器内编译脚本
│   ├── container/              # Podman/Docker 镜像和运行脚本
│   ├── ops/                    # 网络、时间同步、运行辅助脚本
│   └── quality/                # 自研包构建、测试和 lint 门禁脚本
├── docs/                       # 部署、联调和开发维护文档
├── src/
│   ├── fedora/                  # Fedora 深度摄像头端源码
│   │   ├── depth_camera_pkg/    # 深度摄像头采集与深度图转点云
│   │   └── sensor_bringup/      # 传感器端启动入口
│   ├── ubuntu/                  # Ubuntu 主控、建图和融合端源码
│   │   ├── robot_interfaces/    # 自定义 msg/srv/action
│   │   ├── cloud_processing_pkg/# FAST-LIO2 输出桥接
│   │   ├── boundary_witness_mesh/ # 边界见证 sketch 与 separator 合成库
│   │   ├── cloud_fusion_pkg/    # 多源点云同步、TF 对齐与融合
│   │   ├── system_manager_pkg/  # 建图流程、状态和服务控制
│   │   ├── mapping_bringup/     # 总启动入口和多机启动配置
│   │   └── third_party/         # FAST-LIO2 和 Livox ROS Driver 2
│   └── windows/                 # Windows 建模接收端源码
│       └── model_bridge_pkg/    # 点云序列化、TCP/WebSocket 通信桥
├── build/                       # colcon 构建产物
├── install/                     # colcon 安装产物
└── log/                         # colcon 日志
```

建议提交代码时只保留 `src/`、`scripts/`、`docs/`、`README.md` 等源文件。
`build/`、`install/`、`log/`、`bags/` 和运行数据已由 `.gitignore` 排除。

## 容器部署

推荐现场使用统一容器，避免三台机器分别配置 ROS 环境。

构建镜像：

```bash
./scripts/container/podman-build.sh
```

三端启动：

```bash
# Fedora 深度摄像头端
./scripts/container/podman-run.sh fedora

# Ubuntu 建图和融合端
./scripts/container/podman-run.sh ubuntu

# Windows/WSL 建模接收端
./scripts/container/podman-run.sh windows
```

完整说明见 `docs/容器部署.md`。

## 功能包说明

| 包名 | 作用 |
| --- | --- |
| `robot_interfaces` | 定义系统内部通信接口，包括关键帧、模型点云、系统状态、建图服务和建模 action。 |
| `depth_camera_pkg` | 负责订阅深度图和相机内参，将深度图转换为 `PointCloud2` 并发布相机点云。 |
| `cloud_processing_pkg` | 接入 FAST-LIO2 输出点云，将 `/cloud_registered` 转发为项目内部统一话题 `/fusion/cloud`。 |
| `boundary_witness_mesh` | 提供 Boundary Witness Mesh 的 SOUND sketch、exactification frontier 和 separator synthesis 算法库。 |
| `cloud_fusion_pkg` | 负责 FAST-LIO 点云和可选相机点云的时间容差匹配、TF 对齐、体素融合、元感知上色、边界见证自适应控制，并默认发布 `/model/cloud`。 |
| `model_bridge_pkg` | 负责将 `ModelCloud` 序列化，并通过 TCP/WebSocket 或日志模式发送到建模端。 |
| `system_manager_pkg` | 负责开始建图、停止建图、保存地图、重置系统、状态发布和建模 action 控制。 |
| `sensor_bringup` | Fedora 传感器端启动包。 |
| `mapping_bringup` | Ubuntu/Windows/单机调试等总启动入口。 |
| `src/ubuntu/third_party/FAST_LIO_ROS2` | 第三方 FAST-LIO2 ROS 2 建图包，ROS 包名为 `fast_lio`。 |
| `src/ubuntu/third_party/livox_ros_driver2` | 第三方 Livox ROS Driver 2，ROS 包名为 `livox_ros_driver2`。 |

`cloud_fusion_pkg` 依赖 `boundary_witness_mesh`，融合节点可将 LiDAR/Camera 当前边界
压缩为 SOUND sketch；sketch 命中风险时触发 exactification 和 separator synthesis，
并自适应收紧相机融合置信度或跳过风险帧相机证据。

## 自定义接口

接口定义位于 `src/ubuntu/robot_interfaces/`。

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
./scripts/compile/all.sh
source install/setup.bash
```

按单机目录编译：

```bash
# Fedora 深度摄像头端
./scripts/compile/fedora.sh

# Ubuntu 建图和融合端
./scripts/compile/ubuntu.sh

# Windows 建模接收端
./scripts/compile/windows.sh

source install/setup.bash
```

注意：`robot_interfaces` 是共享接口包，工作区里只能保留一份。Windows 端单独编译时需要同时编译 `src/ubuntu/robot_interfaces`，已在 `scripts/compile/windows.sh` 中处理。

检查接口是否生成成功：

```bash
ros2 interface list | grep robot_interfaces
ros2 interface show robot_interfaces/msg/KeyFrame
ros2 interface show robot_interfaces/srv/StartMapping
ros2 interface show robot_interfaces/action/BuildModel
```

## 测试与质量门禁

自研包的推荐检查入口：

```bash
./scripts/quality/check-self.sh
```

该脚本会先全量编译 `src/fedora`、`src/ubuntu`、`src/windows`，确认 FAST-LIO2
和 Livox Driver 2 仍可构建；随后只对自研包运行 `colcon test`、gtest 和
`ament_lint_auto`。第三方包保留 build-only 策略，不纳入默认 test/lint 门禁，
避免上游代码风格和 package 元数据噪声阻塞本项目维护。

当前自研包覆盖的单元测试包括：

- `boundary_witness_mesh`：候选计划校验、冲突检测、exactification frontier 和 separator 合成。
- `cloud_fusion_pkg`：`SyncPolicy` 时间容差、负值钳制和运行时更新。
- `model_bridge_pkg`：`CloudSerializer` 包头、字段、CRC、payload 和 `PointCloud2` 包装。

开发维护约定见 `docs/开发维护指南.md`。

## FAST-LIO2 接入

本项目不再自己实现雷达点云滤波、降采样和雷达里程计，FAST-LIO2 已作为第三方源码放入 `src/ubuntu/third_party/FAST_LIO_ROS2`，Livox ROS Driver 2 放入 `src/ubuntu/third_party/livox_ros_driver2`。

默认约定：

| 项目 | 默认值 |
| --- | --- |
| Livox Driver 包名 | `livox_ros_driver2` |
| Livox Driver launch | `msg_MID360_launch.py` |
| FAST-LIO2 包名 | `fast_lio` |
| FAST-LIO2 launch | `mapping.launch.py` |
| FAST-LIO2 默认配置 | `mid360.yaml` |
| FAST-LIO2 注册点云输入 | `/cloud_registered` |
| 项目内部融合点云输出 | `/fusion/cloud` |
| 项目内部建模点云输出 | `/model/cloud` |
| 桥接参数文件 | `src/ubuntu/cloud_processing_pkg/config/fastlio_bridge_params.yaml` |

只启动桥接节点：

```bash
ros2 launch cloud_processing_pkg cloud_processing.launch.py
```

启动 FAST-LIO2 和桥接节点：

```bash
ros2 launch cloud_processing_pkg cloud_processing.launch.py launch_fastlio:=true
```

启动 Livox Driver、FAST-LIO2 和桥接节点：

```bash
ros2 launch mapping_bringup mid360_mapping.launch.py
```

如果要切换 FAST-LIO2 配置目录或配置文件：

```bash
ros2 launch cloud_processing_pkg cloud_processing.launch.py \
  launch_fastlio:=true \
  fastlio_config_path:=/path/to/fast_lio/config \
  fastlio_config_file:=velodyne.yaml
```

MID360 默认使用：

- Livox Driver 配置：`src/ubuntu/third_party/livox_ros_driver2/config/MID360_config.json`
- FAST-LIO2 配置：`src/ubuntu/third_party/FAST_LIO_ROS2/config/mid360.yaml`
- Livox 输出话题：`/livox/lidar`、`/livox/imu`
- FAST-LIO2 输出话题：`/cloud_registered`

上机前需要根据你的网卡和雷达实际地址修改 `MID360_config.json`：

- `host_net_info.*_ip`：Ubuntu 主机接 MID360 的网卡 IP
- `lidar_configs[0].ip`：MID360 的雷达 IP

桥接节点可执行文件：

```bash
ros2 run cloud_processing_pkg fast_lio_bridge_node
```

## 启动入口

当前 `launch/` 文件已经补齐，常用入口如下：

```bash
# Fedora：启动深度摄像头采集
ros2 launch mapping_bringup fedora_depth_camera.launch.py

# Ubuntu：启动雷达/IMU、FAST-LIO2 桥接、融合扩展、系统管理
ros2 launch mapping_bringup ubuntu_mapping.launch.py

# Windows 或建模端：启动接收桥
ros2 launch mapping_bringup windows_receiver.launch.py

# 单机调试：一次性启动全部节点
ros2 launch mapping_bringup all_in_one.launch.py
```

如需单独验证雷达链路，可以通过 `cloud_processing_pkg` 的 launch 拉起
Livox Driver、FAST-LIO2 和桥接节点；总启动入口由 `mapping_bringup` 统一编排。

## 配置文件规划

配置文件集中放在各包的 `config/` 目录中：

| 文件 | 内容 |
| --- | --- |
| `src/fedora/depth_camera_pkg/config/camera_params.yaml` | 深度摄像头分辨率、帧率、内参、深度尺度、话题名、彩色投影和 TF 查询超时。 |
| `src/fedora/depth_camera_pkg/config/camera_tf.yaml` | `camera_link` 到其他坐标系的静态变换。 |
| `src/ubuntu/cloud_processing_pkg/config/fastlio_bridge_params.yaml` | FAST-LIO2 输出话题、项目内部输出话题映射、点云预处理和 TF 查询超时。 |
| `src/ubuntu/cloud_fusion_pkg/config/extrinsic_params.yaml` | 相机、雷达与融合目标坐标系之间的外参。 |
| `src/ubuntu/cloud_fusion_pkg/config/fusion_params.yaml` | 同步策略、时间容差、TF 查询超时、融合输出 frame、输出话题。 |
| `src/windows/model_bridge_pkg/config/bridge_params.yaml` | TCP/WebSocket 地址、端口、发送频率、序列化格式。 |
| `src/ubuntu/system_manager_pkg/config/system_params.yaml` | 建图状态机、保存路径、超时和流程控制参数。 |
| `src/ubuntu/mapping_bringup/config/topics.yaml` | 全局话题命名约定。 |
| `src/ubuntu/mapping_bringup/config/frames.yaml` | 全局坐标系命名约定。 |
| `src/ubuntu/mapping_bringup/config/qos.yaml` | 点云、状态、服务相关 QoS。 |
| `src/ubuntu/mapping_bringup/config/machine_config.yaml` | 三机 IP、角色、DDS/ROS_DOMAIN_ID 等网络配置。 |
| `src/ubuntu/mapping_bringup/config/common.yaml` | 多包共享参数。 |

## 推荐话题与坐标系

建议继续保持以下命名，便于跨包协作：

| 类型 | 建议名称 |
| --- | --- |
| 原始相机点云 | `/camera/cloud/raw` |
| 过滤后相机点云 | `/camera/cloud/filtered` |
| FAST-LIO2 注册点云 | `/cloud_registered` |
| 项目内部融合点云 | `/fusion/cloud` |
| 关键帧 | `/mapping/keyframe` |
| 建模点云 | `/model/cloud` |
| 系统状态 | `/system/state` |
| 地图坐标系 | `map` |
| 机器人基坐标系 | `base_link` |
| 相机坐标系 | `camera_link` |
| 雷达坐标系 | `lidar_link` |

## 开发路线

当前建议按下面顺序推进：

1. 接入外部 FAST-LIO2，确认 `/cloud_registered`、里程计和 TF 正常输出。
2. 使用 `cloud_processing_pkg/fast_lio_bridge_node` 将 FAST-LIO2 点云转到 `/fusion/cloud`。
3. 根据实机安装位置补齐静态 TF，明确 `map`、`base_link`、`lidar_link`、`camera_link` 的关系。
4. 根据现场数据调节 `cloud_fusion_pkg/config/fusion_params.yaml` 中的同步容差、输出坐标系和融合后的 `ModelCloud` 发布参数。
5. 根据 Windows 建模端协议，调整 `model_bridge_pkg/config/bridge_params.yaml` 中的 TCP/WebSocket 地址、端口和发送频率。
6. 将 `system_manager_pkg` 中当前的元数据保存占位逻辑替换为真实地图/模型导出逻辑。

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

当前已知 Fedora 传感器端网络信息：

| 项目 | 值 |
| --- | --- |
| 角色 | Fedora 传感器端 |
| 有线网卡 | `enp4s0` |
| IPv4 地址 | `172.18.8.9/24` |
| 子网 | `172.18.8.0/24` |
| 用途 | 深度摄像头采集与 ROS 2 话题发布 |

Fedora 当前可用的局域网通信接口是 `enp4s0`。调试时建议从 Ubuntu 主控端和 Windows 建模端分别检查：

```bash
ping 172.18.8.9
```

`wlo1` 当前处于 `NO-CARRIER` 状态，可以忽略。`FlClash` 是代理或 VPN 虚拟网卡，调试 ROS 2 DDS 发现和跨机话题通信时，如果出现节点互相发现异常，可以先关闭代理/VPN，或确保 DDS 通信绑定到有线网卡 `enp4s0`。

注意：`172.18.8.9` 是 Fedora 传感器端 IP，不应填入 MID360 的 `host_net_info`，除非 MID360 实际连接在 Fedora 上。按当前架构，MID360 连接 Ubuntu 主控端时，Livox 配置中的主机 IP 应填写 Ubuntu 上连接 MID360 的网卡地址。

当前已知本机/Ubuntu 开发环境网络信息：

| 项目 | 值 |
| --- | --- |
| 主机名 | `ubuntu2204` |
| 角色 | Ubuntu 主控端 / 开发调试机 |
| 当前可用网卡 | `wlp130s0` |
| IPv4 地址 | `192.168.1.124/24` |
| 子网 | `192.168.1.0/24` |
| 默认网关 | `192.168.1.1` |
| 用途 | 本机开发、编译、ROS 2 调试 |

当前本机通过 `wlp130s0` 接入 `192.168.1.0/24` 网络。Fedora 传感器端当前在 `172.18.8.0/24` 网络，两者不在同一子网；如果没有上级路由、静态路由或同一局域网桥接，ROS 2 DDS 自动发现和跨机话题通信可能无法互通。

建议在两台机器之间分别检查：

```bash
# 在本机/Ubuntu 开发环境检查 Fedora
ping 172.18.8.9

# 在 Fedora 检查本机/Ubuntu 开发环境
ping 192.168.1.124
```

如果互相 `ping` 不通，优先把 Fedora、Ubuntu 主控端和 Windows 建模端接入同一网段，或配置明确的路由策略。调试 ROS 2 多机通信时，三台机器除 IP 路由可达外，还需要保持 `ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION` 和防火墙策略一致。

注意：`192.168.1.124` 是当前本机 `wlp130s0` 的地址。如果 MID360 不是连接在这块网卡上，不要把该地址填入 Livox `MID360_config.json` 的 `host_net_info`。MID360 配置应使用实际连接雷达的 Ubuntu 网卡地址，并且该网卡需要和 MID360 雷达 IP 处在可通信的网络中。

ROS 2 话题检查：

```bash
ros2 topic list
ros2 topic hz /fusion/cloud
ros2 topic echo /system/state
```

## 当前状态

- 已完成 ROS 2 工作空间和多包目录规划。
- 已完成 `robot_interfaces` 的 msg/srv/action 定义。
- 已完成 `depth_camera_pkg/depth_camera_node`，用于深度图转点云。
- 已完成 `cloud_processing_pkg/fast_lio_bridge_node`，用于接入 FAST-LIO2 的 `/cloud_registered`。
- 已完成 `cloud_fusion_pkg/cloud_fusion_node`，用于 TF 对齐、体素融合、元感知上色和边界见证自适应控制。
- 已完成 `model_bridge_pkg/model_bridge_node`，用于 TCP/WebSocket/log 模式发送建模点云。
- 已完成 `system_manager_pkg/system_manager_node`，用于状态发布、建图服务和建模 action。
- 已补齐 `mapping_bringup` 和 `sensor_bringup` 的常用启动入口。  
- 已建立自研包质量门禁：全量 build、自研包 test/lint、serializer/sync/boundary 单元测试。
## 注意事项
所有的tf_yaml文件在融合必须要得到精确值再进行试验  

```yaml
x: 相机相对 base_link 或雷达的前后距离，单位 m
y: 左右距离，单位 m
z: 上下高度，单位 m
roll: 绕 x 轴旋转，单位 rad
pitch: 绕 y 轴旋转，单位 rad
yaw: 绕 z 轴旋转，单位 rad
```
比如相机在车体前方 10 cm、上方 15 cm，可以先粗填：  
```yaml
x: 0.10
y: 0.0
z: 0.15
roll: 0.0
pitch: 0.0
yaw: 0.0
```

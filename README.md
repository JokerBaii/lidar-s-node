# multi_sensor_mapping_ws

三机分布式多传感器建模系统，基于 ROS 2 工作空间组织。

FAST-LIO2 负责雷达里程计和注册点云，本工程负责深度相机接入、FAST-LIO2 点云桥接、多源点云融合、系统控制，以及把建模点云发送到建模/可视化端。

## 系统架构

![三机联通架构图](docs/machine-connectivity-architecture.svg)

三台机器职责：

- Fedora：深度摄像头采集，将深度图或相机点云发布到 ROS 2 网络。
- Ubuntu：接入雷达/IMU 数据，运行 FAST-LIO2，转发注册点云，并完成融合扩展和系统状态管理。
- Windows：接收融合点云或关键帧数据，进行建模、可视化和模型导出。

主要数据流：

```text
Fedora 深度摄像头端 -> Ubuntu 主控/建图/融合端 -> Windows 建模端
```

## 目录结构

```text
multi_sensor_mapping_ws/
├── Containerfile               # 统一 ROS 2 Humble 容器镜像
├── compose/                    # 容器启动示例
├── scripts/
│   ├── compile/                # 编译脚本
│   ├── container/              # 镜像构建和容器运行脚本
│   ├── ops/                    # 网络、时间同步和运行辅助脚本
│   └── quality/                # 构建、测试和 lint 检查
├── docs/                       # 部署、联调和开发文档
├── src/
│   ├── fedora/                 # 深度摄像头端
│   ├── ubuntu/                 # 主控、FAST-LIO2、融合和系统管理端
│   └── windows/                # 建模接收端
├── build/                      # colcon 构建产物
├── install/                    # colcon 安装产物
└── log/                        # colcon 日志
```

建议提交代码时只保留 `src/`、`scripts/`、`docs/`、`README.md` 等源文件。
`build/`、`install/`、`log/`、`bags/` 和运行数据已由 `.gitignore` 排除。

## 快速使用

推荐现场使用统一容器，避免三台机器分别配置 ROS 环境。

```bash
# 构建镜像
./scripts/container/podman-build.sh

# Fedora 深度摄像头端
./scripts/container/podman-run.sh fedora

# Ubuntu 建图和融合端
./scripts/container/podman-run.sh ubuntu

# Windows/WSL 建模接收端
./scripts/container/podman-run.sh windows
```

本机编译：

```bash
./scripts/compile/all.sh
source install/setup.bash
```

按端编译：

```bash
./scripts/compile/fedora.sh
./scripts/compile/ubuntu.sh
./scripts/compile/windows.sh
source install/setup.bash
```

质量检查：

```bash
./scripts/quality/check-self.sh
```

完整容器说明见 `docs/容器部署.md`。

## 功能包说明

| 包名 | 作用 |
| --- | --- |
| `depth_camera_pkg` | 深度图转点云，发布相机点云。 |
| `sensor_bringup` | Fedora 传感器端启动入口。 |
| `robot_interfaces` | 自定义 msg/srv/action 接口。 |
| `cloud_processing_pkg` | 接入 FAST-LIO2 的 `/cloud_registered`，转成项目内部点云。 |
| `boundary_witness_mesh` | Boundary Witness Mesh sketch、frontier 和 separator 算法库。 |
| `cloud_fusion_pkg` | 多源点云同步、TF 对齐、体素融合、元感知上色和风险自适应控制。 |
| `system_manager_pkg` | 建图流程、系统状态、服务和 action 管理。 |
| `mapping_bringup` | Ubuntu、Windows、单机调试等总启动入口。 |
| `model_bridge_pkg` | 将建模点云通过 TCP/WebSocket/log 模式发送到建模端。 |

第三方包：

- `src/ubuntu/third_party/FAST_LIO_ROS2`
- `src/ubuntu/third_party/livox_ros_driver2`

## FAST-LIO2 接入

FAST-LIO2 和 Livox ROS Driver 2 已放在 `src/ubuntu/third_party/`。默认链路是：

```text
Livox Driver -> FAST-LIO2 /cloud_registered -> cloud_processing_pkg -> /fusion/cloud -> /model/cloud
```

常用命令：

```bash
# 只启动桥接节点
ros2 launch cloud_processing_pkg cloud_processing.launch.py

# 启动 FAST-LIO2 和桥接节点
ros2 launch cloud_processing_pkg cloud_processing.launch.py launch_fastlio:=true

# 启动 Livox Driver、FAST-LIO2 和桥接节点
ros2 launch mapping_bringup mid360_mapping.launch.py
```

MID360 上机前需要按实际网卡和雷达地址修改 `src/ubuntu/third_party/livox_ros_driver2/config/MID360_config.json`。

## 启动入口

```bash
# Fedora：启动深度摄像头采集
ros2 launch mapping_bringup fedora_depth_camera.launch.py

# Ubuntu：启动雷达/IMU、FAST-LIO2 桥接、融合扩展、系统管理
ros2 launch mapping_bringup ubuntu_mapping.launch.py

# Windows 或建模端：启动接收桥
ros2 launch mapping_bringup windows_receiver.launch.py

# 单机调试：一次性启动全部节点
ros2 launch mapping_bringup all_in_one.launch.py

# MID360：启动 Livox Driver、FAST-LIO2 和桥接节点
ros2 launch mapping_bringup mid360_mapping.launch.py
```

## 配置重点

主要配置文件：

- 相机参数：`src/fedora/depth_camera_pkg/config/camera_params.yaml`
- 相机 TF：`src/fedora/depth_camera_pkg/config/camera_tf.yaml`
- FAST-LIO2 桥接：`src/ubuntu/cloud_processing_pkg/config/fastlio_bridge_params.yaml`
- 融合参数和外参：`src/ubuntu/cloud_fusion_pkg/config/`
- 三机网络和全局话题：`src/ubuntu/mapping_bringup/config/`
- 建模端通信：`src/windows/model_bridge_pkg/config/bridge_params.yaml`
- MID360 配置：`src/ubuntu/third_party/livox_ros_driver2/config/MID360_config.json`
- FAST-LIO2 配置：`src/ubuntu/third_party/FAST_LIO_ROS2/config/mid360.yaml`

融合试验前必须按实机标定确认 TF/外参，尤其是相机、雷达、`base_link` 和 `map` 之间的关系。

## 关键话题与坐标系

| 类型 | 建议名称 |
| --- | --- |
| 原始相机点云 | `/camera/cloud/raw` |
| FAST-LIO2 注册点云 | `/cloud_registered` |
| 项目内部融合点云 | `/fusion/cloud` |
| 建模点云 | `/model/cloud` |
| 系统状态 | `/system/state` |
| 地图坐标系 | `map` |
| 机器人基坐标系 | `base_link` |
| 相机坐标系 | `camera_link` |
| 雷达坐标系 | `lidar_link` |

## 多机运行注意事项

三台机器需要处在可互相访问的网络中，并保持 ROS 2 DDS 配置一致：

- `ROS_DOMAIN_ID`
- `RMW_IMPLEMENTATION`
- 防火墙和组播策略
- NTP/chrony 时间同步

```bash
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

网络和话题检查：

```bash
ping <fedora_ip>
ping <ubuntu_ip>
ping <windows_ip>
ros2 topic list
ros2 topic hz /fusion/cloud
ros2 topic echo /system/state
```

## 注意事项

所有 TF YAML 文件在融合试验前都要填写实机标定值。`x/y/z` 单位为 m，`roll/pitch/yaw` 单位为 rad。

## 文档入口

- 容器部署：`docs/容器部署.md`
- 分布式联调：`docs/分布式联调步骤.md`
- 开发维护：`docs/开发维护指南.md`
- 深度摄像头：`docs/深度摄像头信息.md`

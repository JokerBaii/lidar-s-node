# 本地主链路部署

本文是当前项目的默认部署和验收入口。目标只有一个：在 Ubuntu 本地完成雷达注册点云
预处理、结构感知融合，再把 `/model/cloud` 发送给建模程序。

深度摄像头和远端建模程序都是可选扩展，不再作为默认验收前置条件。

## 1. 实际主链路

默认主链路：

```text
Livox MID360 /livox/lidar + /livox/imu
  -> FAST-LIVO2 /cloud_registered
  -> fast_livo_bridge_node /fusion/cloud
  -> cloud_fusion_node /fusion/cloud/fused
  -> cloud_fusion_node /model/cloud
  -> model_bridge_node TCP/WebSocket/log
```

约定：

- `/fusion/cloud` 是内部预处理点云，输入含 `intensity` / `curvature` 时会保留这些辅助字段。
- `/fusion/cloud/fused` 和 `/model/cloud` 是给建模端的兼容输出，只承诺 `XYZ` 或 `XYZRGB`。
- 不再启动历史中转旁路；建模端只消费 `/model/cloud`。
- `boundary_witness_mesh` 只作为融合后半段的风险门控，不决定 LiDAR 主几何是否成立。

可选相机输入：

```text
/depth_camera/points -> cloud_fusion_node
```

启用相机融合前，必须确认相机点云 frame 能通过 TF 变换到 FAST-LIVO2 输出 frame，
常见目标 frame 是 `camera_init`。

## 2. 编译和环境

```bash
cd /workspace/multi_sensor_mapping_ws
./scripts/compile/all.sh
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
```

如果只在本机跑全部主链路，`ROS_DOMAIN_ID` 只需要避免和其他 ROS 2 系统冲突。
只有相机或建模桥跨主机使用 ROS 2 DDS 时，才需要多台机器保持一致。

## 3. 启动本地主链路

接实机 MID360 时：

```bash
ros2 launch mapping_bringup mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true
```

只启动项目节点，依赖 bag 或其他节点提供 `/cloud_registered` 时：

```bash
ros2 launch mapping_bringup mapping.launch.py \
  launch_livox:=false \
  launch_fastlivo:=false
```

回放 bag 时：

```bash
ros2 bag play bags/mapping_debug --clock

ros2 launch mapping_bringup mapping.launch.py \
  launch_livox:=false \
  launch_fastlivo:=false \
  use_sim_time:=true
```

只验证 MID360、FAST-LIVO2 和桥接时：

```bash
ros2 launch mapping_bringup mid360_mapping.launch.py
```

## 4. 主链路验收

按顺序检查：

```bash
ros2 topic hz /cloud_registered
ros2 topic hz /fusion/cloud
ros2 topic hz /fusion/cloud/fused
ros2 topic hz /model/cloud
ros2 topic echo /system/state --once
```

期望结果：

- `/cloud_registered` 有数据，说明 FAST-LIVO2 已输出注册点云。
- `/fusion/cloud` 有数据，说明 FAST-LIVO2 桥接和字段保留式预处理正常。
- `/fusion/cloud/fused` 有数据，说明融合节点正常输出建模兼容点云。
- `/model/cloud` 有数据，说明建模发送合同未断。

融合模式检查：

```bash
ros2 param get /cloud_fusion_node geometry_fusion_mode
ros2 param get /cloud_fusion_node structure_min_points
ros2 param get /cloud_fusion_node structure_plane_residual_tolerance_m
```

默认应为 `structure_aware`。现场回归对比时可临时切换到 `legacy_centroid`。

## 5. 建模端发送

`model_bridge_node` 订阅 `/model/cloud`，按
`src/bridge/model_bridge_pkg/config/bridge_params.yaml` 发送给建模程序。

本机调试可用 log 模式：

```yaml
protocol: log
```

TCP 模式示例：

```yaml
protocol: tcp
target_host: 127.0.0.1
tcp_port: 9000
```

如果建模程序在另一台机器，只需要保证 Ubuntu 能访问 `target_host:tcp_port`。
这条发送链路不要求建模端改点云协议。

单独启动建模桥：

```bash
ros2 launch model_bridge_pkg model_bridge.launch.py
```

导出当前缓存的建模点云：

```bash
ros2 action send_goal /model/build robot_interfaces/action/BuildModel \
  "{model_name: site_scan, output_path: data/models}"
```

当前 `BuildModel` 会把最近缓存的 `/model/cloud` 合并后导出为真实点云文件，
默认输出到 `data/models/*.ply`；如果 `output_path` 直接给出 `.pcd` 或 `.ply`
文件名，就按该路径写出，并额外生成同目录的 `.model.txt` 元数据 sidecar。

## 6. 可选深度相机输入

相机不是主链路前置条件。需要相机补偿时，再启动：

```bash
ros2 launch mapping_bringup depth_camera_input.launch.py
```

或在相机所在设备容器内启动：

```bash
./scripts/container/podman-run.sh sensors
```

检查相机点云：

```bash
ros2 topic hz /depth_camera/points
ros2 run tf2_ros tf2_echo camera_init camera_depth_frame
```

如果 TF 不通，`cloud_fusion_node` 会跳过或降级相机证据；LiDAR-only 主链路不应因此中断。
如果 RGB 和深度已经同视角但颜色仍有残余错位，可在
`src/sensors/depth_camera_pkg/config/camera_params.yaml` 调整
`color_pixel_shift_u_px` / `color_pixel_shift_v_px`。这两个参数会直接作用在
`/depth_camera/points -> cloud_fusion_node -> /model/cloud -> model_bridge_node`
这条主链路上，因此离线 RGB-D 对齐脚本估出的像素平移量可以直接用于实时建模发送。

## 7. 录包和回放

推荐录主链路关键话题：

```bash
ros2 bag record -o bags/mapping_debug \
  /cloud_registered \
  /fusion/cloud \
  /fusion/cloud/fused \
  /model/cloud \
  /depth_camera/points \
  /system/state
```

如果只验证 LiDAR-only 主链路，可以不录 `/depth_camera/points`。

## 8. 常见问题

### `/cloud_registered` 没数据

检查 Livox 配置和 FAST-LIVO2 输入话题：

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 node list | grep -E 'livox|laserMapping|fast'
```

确认 `src/third_party/livox_ros_driver2/config/MID360_config.json`
里的主机网卡 IP 和雷达 IP 符合现场网络。

### `/fusion/cloud` 没数据

检查桥接节点参数：

```bash
ros2 param get /fast_livo_bridge_node input_cloud_topic
ros2 param get /fast_livo_bridge_node output_cloud_topic
```

默认应为 `/cloud_registered` 到 `/fusion/cloud`。

### `/fusion/cloud/fused` 没数据

检查融合输入：

```bash
ros2 topic hz /fusion/cloud
ros2 param get /cloud_fusion_node enable_camera_fusion
ros2 param get /cloud_fusion_node geometry_fusion_mode
```

如果先做 LiDAR-only 验收，可将 `enable_camera_fusion` 设为 `false`。

### 建模程序收不到数据

先确认 ROS 2 侧有 `/model/cloud`：

```bash
ros2 topic hz /model/cloud
```

如果 ROS 2 侧正常，继续检查 `bridge_params.yaml` 的 `protocol`、`target_host`、
`tcp_port` 和建模程序监听端口。

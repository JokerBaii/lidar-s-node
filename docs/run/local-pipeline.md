# 本地主链路部署

本文是当前项目唯一推荐的运行方式：在 Ubuntu 本地完成雷达注册点云预处理、结构感知融合、本机累计重建和模型导出。
不再维护额外协议层、发送桥和容器部署路径。

## 1. 实际主链路

```text
Livox MID360 /livox/lidar + /livox/imu
  -> FAST-LIVO2 /cloud_registered
  -> fast_livo_bridge_node /fusion/cloud
  -> cloud_fusion_node /fusion/cloud/fused
  -> cloud_fusion_node /model/cloud
  -> system_manager_node /model/cloud/accumulated
  -> system_manager_node /model/mesh_preview
```

约定：

- `/fusion/cloud` 是内部预处理点云，输入含 `intensity` / `curvature` 时会保留这些辅助字段。
- `/fusion/cloud/fused` 和 `/model/cloud` 是建模兼容输出，只承诺 `XYZ` 或 `XYZRGB`。
- `/model/cloud/accumulated` 是本机体素累计后的实时模型快照。
- `/model/mesh_preview` 是 RViz 用三角网格预览。
- `BuildModel` action 负责把当前累计模型导出为 `cloud + mesh + metadata`。

可选相机输入：

```text
/depth_camera/points -> cloud_fusion_node
```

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

## 3. 启动本地主链路

接实机 MID360 时：

```bash
ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true
```

只启动项目节点，依赖 bag 或其他节点提供 `/cloud_registered` 时：

```bash
ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=false \
  launch_fastlivo:=false
```

回放 bag 时：

```bash
ros2 bag play bags/mapping_debug --clock

ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=false \
  launch_fastlivo:=false \
  use_sim_time:=true
```

可选深度相机输入：

```bash
ros2 launch mapping_runtime_pkg depth_camera_input.launch.py
```

也可以使用脚本：

```bash
./scripts/ops/run-mapping.sh
./scripts/ops/run-sensors.sh
```

## 4. 运行时标定模板

统一运行时标定入口：

```text
src/mapping/mapping_runtime_pkg/config/calibration.yaml
```

关键规则：

- `camera_mount.enabled: false` 时，不发布相机安装静态 TF。
- `depth_to_color.enabled: false` 时，不发布 depth->color 静态 TF。
- 启用相机彩色采样或相机融合但缺少对应 TF 时，节点会明确降级并报警。
- `data/fused/book_camera_to_livox_manual.yaml` 只保留为离线参考，不自动进入运行链路。

如果现场还没有真值外参，保持两个 `enabled` 为 `false`，先走 LiDAR-only 主链路验收。

## 5. 主链路验收

按顺序检查：

```bash
ros2 topic hz /cloud_registered
ros2 topic hz /fusion/cloud
ros2 topic hz /fusion/cloud/fused
ros2 topic hz /model/cloud
ros2 topic hz /model/cloud/accumulated
ros2 topic hz /model/mesh_preview
ros2 topic echo /system/state --once
```

期望结果：

- `/cloud_registered` 有数据，说明 FAST-LIVO2 已输出注册点云。
- `/fusion/cloud` 有数据，说明 FAST-LIVO2 预处理正常。
- `/fusion/cloud/fused` 有数据，说明融合节点正常输出。
- `/model/cloud` 有数据，说明建模输入链路正常。
- `/model/cloud/accumulated` 有数据，说明本机体素累计模型在增长。
- `/model/mesh_preview` 周期更新，说明本机网格预览线程正常。

## 6. 导出模型

导出当前累计模型：

```bash
ros2 action send_goal /model/build robot_interfaces/action/BuildModel \
  "{model_name: site_scan, output_path: data/models}"
```

当前 `BuildModel` 默认导出三份产物：

- `<name>.cloud.ply` 或 `<name>.cloud.pcd`
- `<name>.mesh.ply`
- `<name>.model.txt`

如果 `output_path` 指向目录或无扩展名路径，就在该目录下按上述命名导出。
如果 `output_path` 直接给出 `.pcd` 或 `.ply` 文件名，就按该路径写点云，并在同目录额外生成同 stem 的 `.mesh.ply` 和 `.model.txt`。

## 7. 可选深度相机输入

检查相机点云：

```bash
ros2 topic hz /depth_camera/points
ros2 run tf2_ros tf2_echo aft_mapped camera_depth_frame
```

如果 TF 不通，`cloud_fusion_node` 会跳过或降级相机证据；LiDAR-only 主链路不应因此中断。
如果 RGB 和深度已经同视角但颜色仍有残余错位，可在
`src/sensors/depth_camera_pkg/config/camera_params.yaml` 调整
`color_pixel_shift_u_px` / `color_pixel_shift_v_px`。

## 8. 录包和回放

推荐录主链路关键话题：

```bash
ros2 launch mapping_runtime_pkg record_bag.launch.py \
  output_dir:=bags/mapping_debug
```

或者手动录：

```bash
ros2 bag record -o bags/mapping_debug \
  /cloud_registered \
  /fusion/cloud \
  /fusion/cloud/fused \
  /model/cloud \
  /model/cloud/accumulated \
  /model/mesh_preview \
  /depth_camera/points \
  /system/state
```

## 9. 常见问题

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

### `/model/mesh_preview` 没更新

检查系统管理参数：

```bash
ros2 param get /system_manager_node mesh_preview_enabled
ros2 param get /system_manager_node mesh_rebuild_period_sec
ros2 param get /system_manager_node mesh_min_points
```

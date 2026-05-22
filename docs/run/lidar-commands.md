# 雷达点云命令手册

本文档记录 MID360 / FAST-LIVO2 / 深度相机 / 融合节点常用启动、检查、录包、回放、导出和排障命令。

默认工作区：

```bash
cd /workspace/multi_sensor_mapping_ws
```

每个新终端都先执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
```

## 1. 编译

本地主链路：

```bash
./scripts/compile/mapping.sh
```

深度相机输入：

```bash
./scripts/compile/sensors.sh
```

全工程：

```bash
./scripts/compile/all.sh
```

## 2. MID360 配置

上机前先改：

```text
src/third_party/livox_ros_driver2/config/MID360_config.json
```

重点确认：

```text
host_net_info.*_ip    Ubuntu 上连接 MID360 的网卡 IP
lidar_configs[0].ip   MID360 雷达 IP
```

查看本机网卡：

```bash
ip addr
```

确认雷达能 ping 通：

```bash
ping 192.168.1.118
```

## 3. 启动命令

### 3.1 只启动 Livox Driver

```bash
ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=false
```

检查：

```bash
ros2 topic list | grep livox
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

### 3.2 启动 Livox + FAST-LIVO2 + 主链路

```bash
ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true
```

检查：

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /cloud_registered
ros2 topic hz /fusion/cloud
ros2 topic hz /fusion/cloud/fused
ros2 topic hz /model/cloud
```

### 3.3 只启动项目节点

```bash
ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=false \
  launch_fastlivo:=false
```

### 3.4 启动深度相机端

```bash
ros2 launch mapping_runtime_pkg depth_camera_input.launch.py
```

检查：

```bash
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /camera/depth/camera_info
ros2 topic hz /depth_camera/points
ros2 topic echo /depth_camera/points --once
```

### 3.5 回放 bag

```bash
ros2 bag play bags/mapping_debug --clock

ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=false \
  launch_fastlivo:=false \
  use_sim_time:=true
```

## 4. 录包

### 4.1 录外参标定包

```bash
mkdir -p bags

ros2 bag record -o bags/extrinsic_$(date +%Y%m%d_%H%M%S) \
  /livox/lidar \
  /livox/imu \
  /camera/depth/image_raw \
  /camera/depth/camera_info \
  /depth_camera/points
```

### 4.2 录建图关键话题

```bash
ros2 launch mapping_runtime_pkg record_bag.launch.py \
  output_dir:=bags/mapping_$(date +%Y%m%d_%H%M%S)
```

手动录：

```bash
ros2 bag record -o bags/mapping_$(date +%Y%m%d_%H%M%S) \
  /cloud_registered \
  /fusion/cloud \
  /fusion/cloud/fused \
  /model/cloud \
  /model/cloud/accumulated \
  /model/mesh_preview \
  /depth_camera/points \
  /system/state
```

## 5. 导出模型

导出当前累计模型：

```bash
ros2 action send_goal /model/build robot_interfaces/action/BuildModel \
  "{model_name: site_scan, output_path: data/models}"
```

当前默认生成：

- `<name>.cloud.ply` 或 `<name>.cloud.pcd`
- `<name>.mesh.ply`
- `<name>.model.txt`

## 6. 保存单帧点云

拍一帧 Livox 原始点云：

```bash
python3 scripts/offline/capture_pointcloud_once.py \
  --type livox \
  --topic /livox/lidar \
  --prefix livox_raw_single_frame
```

拍一帧 FAST-LIVO2 注册点云：

```bash
python3 scripts/offline/capture_pointcloud_once.py \
  --type pointcloud2 \
  --topic /cloud_registered \
  --prefix cloud_registered_single_frame
```

拍一帧融合点云：

```bash
python3 scripts/offline/capture_pointcloud_once.py \
  --type pointcloud2 \
  --topic /fusion/cloud/fused \
  --prefix fused_single_frame
```

拍一帧相机点云：

```bash
python3 scripts/offline/capture_pointcloud_once.py \
  --type pointcloud2 \
  --topic /depth_camera/points \
  --prefix depth_camera_single_frame
```

## 7. RViz2 查看点云

启动主链路后：

```bash
rviz2
```

常用话题：

```text
/cloud_registered
/fusion/cloud
/fusion/cloud/fused
/model/cloud/accumulated
/depth_camera/points
```

常见 Fixed Frame：

```text
camera_init         FAST-LIVO2 /cloud_registered、/fusion/cloud、/fusion/cloud/fused
camera_depth_frame  相机 /depth_camera/points
livox_frame         Livox 原始点云
```

查看已保存的 PCD：

```bash
ros2 run pcl_ros pcd_to_pointcloud --ros-args \
  -p file_name:=data/maps/fastlivo_map.pcd \
  -p tf_frame:=camera_init \
  -p publishing_period_ms:=1000 \
  -r cloud_pcd:=/pcd/fastlivo_map
```

## 8. TF 检查

检查相机是否能变换到 FAST-LIVO2 frame：

```bash
ros2 run tf2_ros tf2_echo camera_init camera_depth_frame
```

查看 TF 树：

```bash
ros2 run tf2_tools view_frames
```

## 9. 常用检查命令

话题：

```bash
ros2 topic list
ros2 topic info /livox/lidar
ros2 topic info /cloud_registered
ros2 topic hz /livox/lidar
ros2 topic hz /cloud_registered
ros2 topic hz /fusion/cloud/fused
ros2 topic echo /system/state --once
```

节点：

```bash
ros2 node list
ros2 node info /livox_lidar_publisher
ros2 node info /laserMapping
ros2 node info /cloud_fusion_node
ros2 node info /system_manager_node
```

参数：

```bash
ros2 param get /fast_livo_bridge_node input_cloud_topic
ros2 param get /cloud_fusion_node enable_camera_fusion
ros2 param get /system_manager_node mesh_preview_enabled
```

## 10. 常见问题

### `/livox/lidar` 没数据

检查：

```bash
ip addr
ping <MID360_IP>
ros2 node list | grep livox
ros2 topic list | grep livox
```

### `/cloud_registered` 没数据

检查：

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 node list | grep fast
```

### `/fusion/cloud/fused` 没数据

检查：

```bash
ros2 topic hz /fusion/cloud
ros2 topic hz /depth_camera/points
ros2 run tf2_ros tf2_echo camera_init camera_depth_frame
```

### `/model/mesh_preview` 没数据

检查：

```bash
ros2 topic hz /model/cloud
ros2 param get /system_manager_node mesh_preview_enabled
ros2 param get /system_manager_node mesh_min_points
```

### 回放没有时间推进

```bash
ros2 bag play <bag_dir> --clock
```

# FAST-LIVO + RGB-D 稠密重建一键复现

本文档记录当前推荐复现方式：FAST-LIVO 提供已配准彩色 LiDAR 点云，Astra 深度图通过 `depth_camera_node` 转成 `/depth_camera/points`，再由 `cloud_fusion_node` 合到 `/fusion/cloud/fused`，最后 `dense_rgb_accumulator.py` 累积成 `/model/cloud/accumulated_dense` 给 RViz 看。

## 一键启动

在宿主机工作区运行：

```bash
cd /home/jokerbai/code/multi_sensor_mapping_ws
./docs/run/start_fastlivo_dense_reconstruction.sh
```

可选覆盖项：

```bash
CONTAINER=ubuntu2204-camera \
ROS_DOMAIN_ID=10 \
MAP_NAME=fastlivo_dense_depth \
START_RVIZ=1 \
./docs/run/start_fastlivo_dense_reconstruction.sh
```

脚本会做这些事：

```text
宿主机：
  放开 Orbbec USB/video 设备权限
  解绑 2bc5:060f 深度子设备上的 snd-usb-audio 接口

容器 ubuntu2204-camera：
  livox_frame -> camera_link 静态外参
  aft_mapped -> livox_frame 连接 TF，让深度点云能变换到 camera_init
  v4l2_camera 发布 /camera/color/image_raw
  openni2_camera 发布 /camera/depth/image_raw
  depth_camera_node 发布 /depth_camera/points
  livox_custom_to_fastlivo_pcl.py 发布 /livox/points_fastlivo
  mapping.launch.py 启动 Livox、FAST-LIVO、bridge、cloud_fusion_node、system_manager_node
  dense_rgb_accumulator.py 累积 /fusion/cloud/fused 到 /model/cloud/accumulated_dense
  rviz2 打开 docs/run/project-fusion-visualization.rviz
```

## 关键话题

```text
/camera/color/image_raw          彩色图
/camera/depth/image_raw          OpenNI 深度图
/depth_camera/points             深度图 + RGB 转成的相机点云
/cloud_registered                FAST-LIVO 注册点云
/fusion/cloud                    项目 LiDAR 输入
/fusion/cloud/fused              LiDAR + 深度相机即时融合点云
/model/cloud/accumulated_dense   最终稠密彩色累积模型
```

## 验证

进入容器后检查：

```bash
podman exec -it ubuntu2204-camera bash
cd /workspace/multi_sensor_mapping_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 topic hz /camera/color/image_raw
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /depth_camera/points
ros2 topic hz /fusion/cloud/fused
ros2 topic echo /model/cloud/accumulated_dense --once --field width
ros2 param get /cloud_fusion_node enable_camera_fusion
ros2 run tf2_ros tf2_echo camera_init camera_depth_optical_frame
```

看日志：

```bash
tail -f /tmp/openni2_camera.log
tail -f /tmp/depth_camera_node.log
tail -f /tmp/mapping_fastlivo_dense.log
tail -f /tmp/dense_rgb_accumulator.log
```

`/tmp/dense_rgb_accumulator.log` 中 `voxels=` 持续增长，说明最终模型正在累积。`/camera/depth/image_raw` 和 `/depth_camera/points` 有频率时，深度几何已经进入 `/fusion/cloud/fused`。

## 手动等价命令

容器内手动启动时，先准备环境：

```bash
cd /workspace/multi_sensor_mapping_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
```

再启动深度、彩色、FAST-LIVO 和融合：

```bash
ros2 run v4l2_camera v4l2_camera_node \
  --ros-args \
  -p video_device:=/dev/video3 \
  -p image_size:=[640,480] \
  -p pixel_format:=YUYV \
  -p output_encoding:=rgb8 \
  -p camera_frame_id:=camera_rgb_optical_frame \
  -p camera_info_url:=file:///workspace/multi_sensor_mapping_ws/data/calibration/astra_color_640x480.yaml \
  -r image_raw:=/camera/color/image_raw \
  -r camera_info:=/camera/color/camera_info
```

```bash
mkdir -p /tmp/orbbec-openni2
ln -sf /opt/orbbec-openni-sdk/sdk/libs/libOpenNI2.so /tmp/orbbec-openni2/libOpenNI2.so.0
export LD_LIBRARY_PATH=/tmp/orbbec-openni2:/opt/orbbec-openni-sdk/sdk/libs:${LD_LIBRARY_PATH}
ros2 launch openni2_camera camera_with_cloud_norgb.launch.py namespace:=camera
```

```bash
ros2 run depth_camera_pkg depth_camera_node \
  --ros-args \
  -p use_color:=true \
  -p color_registered_to_depth:=false \
  -p depth_topic:=/camera/depth/image_raw \
  -p depth_info_topic:=/camera/depth/camera_info \
  -p color_topic:=/camera/color/image_raw \
  -p color_info_topic:=/camera/color/camera_info \
  -p output_cloud_topic:=/depth_camera/points \
  -p depth_frame:=camera_depth_optical_frame \
  -p color_frame:=camera_rgb_optical_frame \
  -p min_depth_m:=0.6 \
  -p max_depth_m:=8.0 \
  -p depth_scale:=0.001 \
  -p pixel_step:=1 \
  -p max_points_per_cloud:=250000 \
  -p max_color_image_age_sec:=1.0 \
  -p tf_lookup_timeout_sec:=0.2
```

```bash
python3 /workspace/multi_sensor_mapping_ws/docs/run/livox_custom_to_fastlivo_pcl.py
```

```bash
ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true \
  launch_depth_camera:=false \
  fastlivo_use_rviz:=false \
  fastlivo_params_file:=/workspace/multi_sensor_mapping_ws/docs/run/fastlivo_mid360_livo.yaml \
  fastlivo_camera_params_file:=/workspace/multi_sensor_mapping_ws/docs/run/fastlivo_astra_color.yaml \
  bridge_params_file:=/workspace/multi_sensor_mapping_ws/docs/run/fastlivo_bridge_live.yaml \
  fusion_params_file:=/workspace/multi_sensor_mapping_ws/docs/run/fusion_reconstruction_dense.yaml \
  system_params_file:=/workspace/multi_sensor_mapping_ws/docs/run/system_reconstruction_dense.yaml
```

```bash
python3 /workspace/multi_sensor_mapping_ws/docs/run/dense_rgb_accumulator.py \
  --input-topic /fusion/cloud/fused \
  --output-topic /model/cloud/accumulated_dense \
  --voxel-size 0.02 \
  --max-voxels 1200000 \
  --publish-period 1.0
```

## 深度相机故障处理

宿主机必须同时看到两个 Orbbec 子设备：

```bash
lsusb | grep -i orbbec
```

正常应包含：

```text
2bc5:050f USB 2.0 Camera
2bc5:060f ORBBEC Depth Sensor
```

如果只看到 `2bc5:050f`，深度子设备没有枚举出来，需要物理拔插 Astra 或换 USB 口后重新运行一键脚本。

如果 OpenNI 日志出现 `Found 0 devices` 或 `there are 0 devices connected`，先确认 USB 节点权限：

```bash
sudo chmod a+rw /dev/bus/usb/003/<depth_devnum>
```

如果日志出现 `Resource busy`，解绑深度设备的音频接口：

```bash
echo -n '3-7.1:1.1' | sudo tee /sys/bus/usb/drivers/snd-usb-audio/unbind
echo -n '3-7.1:1.2' | sudo tee /sys/bus/usb/drivers/snd-usb-audio/unbind
```

如果日志出现 `Failed to send a USB control request`，通常需要物理重插深度相机。不要反复对深度子设备执行 `usb_reset`，这台机器上实测可能导致 `2bc5:060f` 从总线上消失。

如果 `podman start ubuntu2204-camera` 报 `/dev/video2: No such file or directory`，说明容器创建时绑定过旧的 video 节点，而 USB 重枚举后 Orbbec UVC 变成了 `/dev/video3`。一键脚本会自动创建临时 `/dev/video2` 兼容节点；手动处理命令如下：

```bash
sudo mknod /dev/video2 c 81 3
sudo chown root:video /dev/video2
sudo chmod a+rw /dev/video2
podman start ubuntu2204-camera
```

## 当前现场备注

当前运行链路已把融合输入改为 `/fusion/cloud/fused`，并且 `docs/run/fusion_reconstruction_dense.yaml` 已打开 `enable_camera_fusion: true`。也就是说，只要 `/camera/depth/image_raw` 恢复发布，深度点云会自动进入 `/model/cloud/accumulated_dense`。

本次排查中，容器起初能看到 `2bc5:060f`，但 rootless Podman 没有写权限；放开 USB 权限和解绑音频接口后，官方 Orbbec OpenNI SDK 能定位到设备。后续 USB reset 让 `2bc5:060f` 掉线，当前需要物理重插 Astra 才能恢复深度图。脚本已验证可启动 RGB、FAST-LIVO、`/fusion/cloud/fused`、`/model/cloud/accumulated_dense` 和 RViz；当前 `/camera/depth/image_raw` 的 publisher 仍为 0。

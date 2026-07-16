# 项目全链路外参调参与可视化

本文记录现场相机和 Livox 外参调参、项目全链路启动、RViz 可视化和验收命令。FAST-LIVO 只是可选的 LiDAR 点云来源；项目自己的融合链路从 `/fusion/cloud`、`/depth_camera/points` 进入 `cloud_fusion_node`，再输出 `/fusion/cloud/fused`、`/model/cloud`、`/model/cloud/accumulated`。

## 0. 容器环境

```bash
podman exec -it ubuntu2204-camera bash
cd /workspace/multi_sensor_mapping_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
```

## 1. 当前外参

当前运行 TF 使用三组纸箱姿态交叉检查后的保守外参，没有采用只让纸箱局部变好的过拟合候选：

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 2.9104769590 \
  --y -0.2792037930 \
  --z -1.4126264348 \
  --roll -1.3620834083 \
  --pitch -1.5526648084 \
  --yaw -1.8527296444 \
  --frame-id livox_frame \
  --child-frame-id camera_link \
  --ros-args -r __node:=live_monitor_camera_mount_static_tf
```

检查：

```bash
ros2 run tf2_ros tf2_echo livox_frame camera_depth_optical_frame
```

标定结果文件：

```text
data/fused/box_tag_multiview_pose03_camera_to_livox_refined.yaml
data/fused/box_tag_runtime_calibration.yaml
```

## 2. 项目链路

项目逻辑按下面分层，不绑定某一个 LiDAR 前端：

```text
Livox MID360 raw /livox/lidar
  -> LiDAR PointCloud2 provider
       选项 A: FAST-LIVO2 /cloud_registered -> fast_livo_bridge_node -> /fusion/cloud
       选项 B: bag 或其他定位/配准模块直接发布 /fusion/cloud
       选项 C: 静态外参检查时，raw Livox 转 /livox/points 只给 RViz 对照

Depth/RGB camera
  -> depth_camera_node /depth_camera/points

/fusion/cloud + /depth_camera/points
  -> cloud_fusion_node /fusion/cloud/fused
  -> cloud_fusion_node /model/cloud
  -> system_manager_node /model/cloud/accumulated
  -> system_manager_node /model/mesh_preview
```

## 3. 启动传感器和项目节点

一键复现 FAST-LIVO + RGB-D 稠密重建：

```bash
cd /home/jokerbai/code/multi_sensor_mapping_ws
./docs/run/start_fastlivo_dense_reconstruction.sh
```

详细说明见 `docs/run/fastlivo-depth-dense-reconstruction.md`。

相机：

```bash
ros2 launch openni2_camera camera_with_cloud_norgb.launch.py
```

彩色相机：

```bash
ros2 run v4l2_camera v4l2_camera_node \
  --ros-args \
  -p video_device:=/dev/video2 \
  -p image_size:=[640,480] \
  -p pixel_format:=YUYV \
  -p output_encoding:=rgb8 \
  -p camera_frame_id:=camera_rgb_optical_frame \
  -p camera_info_url:=file:///workspace/multi_sensor_mapping_ws/data/calibration/astra_color_640x480.yaml \
  -r image_raw:=/camera/color/image_raw \
  -r camera_info:=/camera/color/camera_info
```

深度点云：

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

当前现场推荐模式：FAST-LIVO + 彩色相机 + 项目融合。先启动 Livox `CustomMsg -> PointCloud2` 转接脚本。这个脚本不是普通 RViz 转换；当前 FAST-LIVO ROS2 的 MID360 分支订阅 `sensor_msgs/PointCloud2`，而 livox_ros_driver2 发布 `/livox/lidar` `CustomMsg`，所以需要把点字段转成 FAST-LIVO 预期的 `x/y/z/intensity/tag/line/timestamp` 布局：

```bash
nohup python3 /workspace/multi_sensor_mapping_ws/docs/run/livox_custom_to_fastlivo_pcl.py \
  > /tmp/livox_custom_to_fastlivo_pcl.log 2>&1 &
```

再启动 FAST-LIVO 和项目融合节点：

```bash
nohup ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true \
  launch_depth_camera:=false \
  fastlivo_use_rviz:=false \
  fastlivo_params_file:=/workspace/multi_sensor_mapping_ws/docs/run/fastlivo_mid360_livo.yaml \
  fastlivo_camera_params_file:=/workspace/multi_sensor_mapping_ws/docs/run/fastlivo_astra_color.yaml \
  bridge_params_file:=/workspace/multi_sensor_mapping_ws/docs/run/fastlivo_bridge_live.yaml \
  > /tmp/mapping_fastlivo_livo.log 2>&1 &
```

打开项目累计建图：

```bash
ros2 service call /mapping/start robot_interfaces/srv/StartMapping "{map_name: fastlivo_live}"
```

本模式使用的 FAST-LIVO 配置：

- `docs/run/fastlivo_mid360_livo.yaml`：`img_en: 1`，`lidar_en: 1`，`img_topic: /camera/color/image_raw`，`lid_topic: /livox/points_fastlivo`，`imu_topic: /livox/imu`。
- `docs/run/fastlivo_astra_color.yaml`：Astra 彩色相机 640x480 内参。
- `docs/run/fastlivo_bridge_live.yaml`：FAST-LIVO 到项目 `/fusion/cloud` 的桥接参数；现场关闭桥接层 Voxel/SOR 过滤，避免稀疏注册云被滤成空帧。
- FAST-LIVO 内部相机外参使用 `Rcl/Pcl`，当前来自 `tf2_echo camera_rgb_optical_frame livox_frame` 的近似值：

```yaml
Rcl: [0.073, 0.997, 0.018,
      -0.997, 0.073, -0.004,
      -0.005, -0.017, 1.000]
Pcl: [0.046, 2.918, 1.422]
```

`docs/run/fastlivo_mid360_lio.yaml` 是只开 LiDAR 的旧调试配置，不是当前推荐启动项。

项目融合与建模节点。这里的 `launch_fastlivo` 只是是否同时拉起 FAST-LIVO，项目本身从 `/fusion/cloud` 继续往后跑：

```bash
ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=false \
  launch_depth_camera:=false
```

如果现场要用 FAST-LIVO 提供 `/cloud_registered`：

```bash
ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true \
  launch_depth_camera:=false \
  fastlivo_use_rviz:=false
```

如果 LiDAR PointCloud2 由别的节点或 bag 提供，启动项目节点即可：

```bash
ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=false \
  launch_fastlivo:=false \
  launch_depth_camera:=false
```

## 4. RViz 可视化

外参检查时，可以把 Livox 原始 `CustomMsg` 临时转成 `PointCloud2` 发布到 `/livox/points`。这条路径只用于 RViz 对照，不做运动补偿或建图配准，不能接到 `/fusion/cloud` 做累计建图：

```bash
python3 - <<'PY'
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from livox_ros_driver2.msg import CustomMsg

class Bridge(Node):
    def __init__(self):
        super().__init__("livox_custom_to_pointcloud2_view")
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(PointCloud2, "/livox/points", qos)
        self.sub = self.create_subscription(CustomMsg, "/livox/lidar", self.cb, qos)
        self.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
    def cb(self, msg):
        header = msg.header
        header.frame_id = "livox_frame"
        pts = []
        for p in msg.points:
            x, y, z = float(p.x), float(p.y), float(p.z)
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                pts.append((x, y, z, float(p.reflectivity)))
        self.pub.publish(point_cloud2.create_cloud(header, self.fields, pts))

rclpy.init()
node = Bridge()
rclpy.spin(node)
PY
```

启动 RViz：

```bash
rviz2 -d /workspace/multi_sensor_mapping_ws/docs/run/project-fusion-visualization.rviz
```

现场后台启动命令：

```bash
nohup rviz2 -d /workspace/multi_sensor_mapping_ws/docs/run/project-fusion-visualization.rviz \
  > /tmp/project_fusion_rviz.log 2>&1 &
```

如果要显示累计模型层，启动 mapping 状态：

```bash
ros2 service call /mapping/start robot_interfaces/srv/StartMapping "{map_name: default_map}"
```

RViz 中各层含义：

- `/livox/points`：原始 Livox，仅用于看外参与目标几何是否对齐。
- `/depth_camera/points`：深度相机点云，经当前 TF 显示到 `livox_frame`。
- `/fusion/cloud`：项目 LiDAR PointCloud2 输入；必须来自已在统一坐标系下的前端，例如 FAST-LIVO、bag 或其他配准/定位模块。
- `/fusion/cloud/fused`：项目融合后的即时点云；当前 FAST-LIVO 彩色输入下实测字段为 `x/y/z/rgb`。
- `/model/cloud/accumulated`：项目累计模型；当前 FAST-LIVO + 相机模式下实测带 `rgb` 字段。

## 5. 外参采集

采 RGBD：

```bash
python3 scripts/offline/capture_rgbd_frame.py \
  --depth-topic /camera/depth/image_raw \
  --depth-info-topic /camera/depth/camera_info \
  --color-topic /camera/color/image_raw \
  --color-info-topic /camera/color/camera_info \
  --prefix box_tag_pose04 \
  --output-dir data/pcd
```

采 Livox 累计点云：

```bash
python3 scripts/offline/capture_pointcloud_accumulate.py \
  --type livox \
  --topic /livox/lidar \
  --duration-sec 8 \
  --prefix box_tag_pose04_livox \
  --output-dir data/pcd
```

采集建议：

- 用大纸箱或大标定板，不要贴桌面边缘。
- 目标占彩色图 1/4 以上。
- 采 8 到 12 个姿态，覆盖左、右、近、远、偏航、俯仰。
- 每个姿态静止采 5 到 10 秒 Livox。

## 6. 调参和回归

全场回归用 `scripts/offline/fuse_depth_livox.py`：

```bash
python3 scripts/offline/fuse_depth_livox.py \
  --depth-npy data/pcd/box_tag_pose03_depth_20260522.npy \
  --depth-ply data/ply/box_tag_pose03_depth_20260522.ply \
  --lidar-pcd data/pcd/box_tag_pose03_livox_500k_20260522.pcd \
  --output data/fused/box_tag_pose03_check.ply \
  --stats-output data/fused/box_tag_pose03_check_stats.json \
  --coordinate-profile identity \
  --tx 2.9119391641 \
  --ty -0.2592604704 \
  --tz -1.4122716935 \
  --roll -0.0037572614 \
  --pitch -0.0177379939 \
  --yaw 1.4976092517 \
  --voxel-size 0.08 \
  --icp-roi-margin-m 1.0
```

本次调参的目标 ROI 和候选回归结果：

```text
data/fused/box_tag_target_only_strict_metrics.json
data/fused/box_tag_projected_target_metrics.json
data/fused/box_tag_target_only_limited_optimization.json
data/fused/box_tag_candidate_global_regression_metrics.json
```

接受外参的标准：

- 目标 ROI 最近邻、边缘或平面误差变好。
- 留出的其他姿态不能变差。
- 全场回归不能明显变差。
- 优化量不能长期顶到人为边界。

## 7. 验收命令

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/points_fastlivo
ros2 topic hz /depth_camera/points
ros2 topic hz /camera/color/image_raw
ros2 topic hz /cloud_registered
ros2 topic hz /fusion/cloud
ros2 topic hz /fusion/cloud/fused
ros2 topic hz /model/cloud/accumulated
ros2 topic echo /system/state --once
```

确认 FAST-LIVO 确实用上相机：

```bash
tail -f /tmp/mapping_fastlivo_livo.log | grep -E "\\[VIO\\]|\\[LIO\\]|Raw feature|Append|Retrieve"
```

看到类似下面的日志才说明视觉分支正在参与：

```text
[ VIO ] Raw feature num: ...
[ VIO ] Retrieve ... points from visual sparse map
[ VIO ] Append ... new visual map points
[ LIO ] Raw feature num: ...
```

当前现场实测结果：

```text
/livox/points_fastlivo: 约 4-5 Hz
/cloud_registered: 约 20 Hz，字段 x/y/z/rgb
/fusion/cloud: 约 20 Hz，字段 x/y/z/rgb
/fusion/cloud/fused: 约 20 Hz，字段 x/y/z/rgb
/model/cloud/accumulated: 约 0.4-0.9 Hz，字段 x/y/z/rgb，已启动 /mapping/start 后持续增长
/camera/color/image_raw: 640x480 rgb8
/rgb_img: 640x480 bgr8
```

## 8. 稠密重建模式

如果 RViz 中点云过稀、颜色不明显，使用稠密重建模式。现场问题的根因是 FAST-LIVO 在 `img_en=true` 时原本只发布能投影到当前图像内的点，画面外 LiDAR 点被丢弃，导致 `/cloud_registered` 从原始每帧约 2 万点变成几百到一千多点。当前源码已改为：图像内点使用真实 RGB，图像外点保留为灰度 RGB，不再丢几何。

稠密模式参数：

- `docs/run/fastlivo_mid360_livo.yaml`：`publish.pub_scan_num: 3`，多帧打包降低发布压力。
- `docs/run/fusion_reconstruction_dense.yaml`：融合层不再做体素降采样和 SOR。
- `docs/run/system_reconstruction_dense.yaml`：系统累计用 2cm 体素，关闭在线 mesh preview。
- `docs/run/dense_rgb_accumulator.py`：独立稠密 RGB 累计器，发布 `/model/cloud/accumulated_dense`。

启动命令：

```bash
python3 /workspace/multi_sensor_mapping_ws/docs/run/dense_rgb_accumulator.py \
  --input-topic /fusion/cloud/fused \
  --output-topic /model/cloud/accumulated_dense \
  --voxel-size 0.02 \
  --max-voxels 1200000 \
  --publish-period 1.0
```

项目链路启动时加上稠密参数：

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

RViz 当前默认显示 `/model/cloud/accumulated_dense`。验证：

```bash
ros2 topic info /model/cloud/accumulated_dense
ros2 topic echo /model/cloud/accumulated_dense --once --field width
tail -f /tmp/dense_rgb_accumulator.log
```

深度融合现在走 `/depth_camera/points -> /fusion/cloud/fused -> /model/cloud/accumulated_dense`。如果 `/camera/depth/image_raw` 没有发布，最终模型会退化为 FAST-LIVO 彩色 LiDAR 累积；恢复 `2bc5:060f` 深度子设备并重新运行一键脚本后，RGB-D 深度几何会自动进入最终模型。

如果 `/fusion/cloud/fused` 没有数据，先确认 `/fusion/cloud` 是否有 LiDAR PointCloud2 输入；这一步和 FAST-LIVO 无强绑定。当前推荐模式下 `/fusion/cloud` 应来自 FAST-LIVO 的 `/cloud_registered`，不要用原始 Livox 点直接替代。

不要把 `/livox/lidar` 原始包直接桥到 `/fusion/cloud` 后再打开 `/mapping/start`。原始 Livox 是传感器瞬时坐标系点，不是已配准建图点云，直接累计会在 RViz 里形成大团灰色错乱点云。

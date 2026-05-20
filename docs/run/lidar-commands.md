# 雷达点云命令手册

本文档记录 MID360 / FAST-LIVO2 / 深度相机 / 融合节点常用启动、检查、录包、回放和保存命令。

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

需要确认：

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

当前仓库示例值：

```text
host IP: 192.168.1.50
lidar IP: 192.168.1.118
```

现场必须按实际网卡改，不要照抄示例 IP。

## 3. 启动命令

### 3.1 只启动 Livox Driver

用于先确认雷达原始数据是否正常。

```bash
ros2 launch cloud_processing_pkg cloud_processing.launch.py \
  launch_livox:=true \
  launch_fastlivo:=false
```

检查：

```bash
ros2 topic list | grep livox
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /livox/lidar --once
```

默认 `/livox/lidar` 是 `livox_ros_driver2/msg/CustomMsg`，FAST-LIVO2 使用这个话题。

### 3.2 启动 Livox + FAST-LIVO2 + 桥接

这是雷达建图主链路：

```bash
ros2 launch mapping_bringup mid360_mapping.launch.py
```

等价写法：

```bash
ros2 launch cloud_processing_pkg cloud_processing.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true
```

检查：

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /cloud_registered
ros2 topic hz /fusion/cloud
```

链路：

```text
/livox/lidar + /livox/imu -> FAST-LIVO2 -> /cloud_registered -> /fusion/cloud
```

### 3.3 启动 Ubuntu 完整建图端

包括 Livox、FAST-LIVO2、桥接、融合和系统管理：

```bash
ros2 launch mapping_bringup mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true
```

检查：

```bash
ros2 topic hz /cloud_registered
ros2 topic hz /fusion/cloud
ros2 topic hz /fusion/cloud/fused
ros2 topic hz /model/cloud
ros2 topic echo /system/state --once
```

### 3.4 启动深度相机端

相机所在机器：

```bash
ros2 launch mapping_bringup depth_camera_input.launch.py
```

检查：

```bash
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /camera/depth/camera_info
ros2 topic hz /depth_camera/points
ros2 topic echo /depth_camera/points --once
```

### 3.5 只启动融合和系统节点

用于回放 bag 或没有实机雷达时调试：

```bash
ros2 launch mapping_bringup mapping.launch.py \
  launch_livox:=false \
  launch_fastlivo:=false
```

如果配合 bag 回放：

```bash
ros2 launch mapping_bringup mapping.launch.py \
  launch_livox:=false \
  launch_fastlivo:=false \
  use_sim_time:=true
```

## 4. 录包

### 4.1 录外参标定包

标定相机和雷达外参时，必须录同一时刻、同一场景的数据。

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

使用项目 launch：

```bash
ros2 launch mapping_bringup record_bag.launch.py \
  output_dir:=bags/mapping_$(date +%Y%m%d_%H%M%S)
```

手动录：

```bash
ros2 bag record -o bags/mapping_$(date +%Y%m%d_%H%M%S) \
  /cloud_registered \
  /fusion/cloud \
  /fusion/cloud/fused \
  /model/cloud \
  /depth_camera/points \
  /system/state
```

### 4.3 录全部话题

数据量会很大，只建议短时间排查问题：

```bash
ros2 bag record -a -o bags/all_$(date +%Y%m%d_%H%M%S)
```

按时间切分：

```bash
ros2 bag record -a \
  -o bags/all_split_$(date +%Y%m%d_%H%M%S) \
  --max-bag-duration 60
```

## 5. 回放

查看 bag 信息：

```bash
ros2 bag info bags/mapping_debug
```

正常回放：

```bash
ros2 bag play bags/mapping_debug
```

配合 `use_sim_time:=true` 的节点：

```bash
ros2 bag play bags/mapping_debug --clock
```

慢速回放：

```bash
ros2 bag play bags/mapping_debug --clock --rate 0.5
```

循环回放：

```bash
ros2 bag play bags/mapping_debug --clock --loop
```

## 6. 保存点云

### 6.1 推荐：先录包保存原始现场数据

现场最重要的是先录 bag。bag 能保留原始 Livox、IMU、相机点云和融合点云，后续可以反复回放、调参、离线转换。

```bash
ros2 bag record -o bags/raw_livox_$(date +%Y%m%d_%H%M%S) \
  /livox/lidar \
  /livox/imu
```

或者录 FAST-LIVO2 输出：

```bash
ros2 bag record -o bags/registered_cloud_$(date +%Y%m%d_%H%M%S) \
  /cloud_registered
```

### 6.2 拍一帧点云

拍一帧 Livox 原始点云，输出 `.pcd` 到 `data/pcd/`，同时输出一份元信息到
`data/fusion_frames/`：

```bash
python3 scripts/offline/capture_pointcloud_once.py \
  --type livox \
  --topic /livox/lidar \
  --prefix livox_raw_single_frame
```

指定输出文件名：

```bash
python3 scripts/offline/capture_pointcloud_once.py \
  --type livox \
  --topic /livox/lidar \
  --output data/pcd/livox_raw_single_frame_test.pcd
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

如果只是想快速看一条消息，不保存成 PCD：

```bash
ros2 topic echo /livox/lidar --once
ros2 topic echo /cloud_registered --once
```

### 6.2.1 实机拍一帧 Livox 原始点云顺序

按下面顺序做。`capture_pointcloud_once.py` 只是订阅并等待一条消息；
如果没有先启动 Livox driver，或者当前终端 ROS 2 环境不一致，它会超时。

第 1 步，进入工作区，每个新终端都先设置 ROS 2 环境：

```bash
cd /workspace/multi_sensor_mapping_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
```

第 2 步，确认本机网卡和 MID360 网络。`MID360_config.json` 里的
`host_net_info.*_ip` 必须是连接 MID360 的 Ubuntu 网卡 IP：

```bash
ip -brief addr
ping 192.168.1.118
```

第 3 步，终端 A 只启动 Livox driver。这个终端不要关闭：

```bash
ros2 launch cloud_processing_pkg cloud_processing.launch.py \
  launch_livox:=true \
  launch_fastlivo:=false
```

正常日志里应能看到类似：

```text
livox/lidar publish use livox custom format
```

第 4 步，另开终端 B，同样先执行第 1 步的 `source` 和 `export`，然后检查
`/livox/lidar`：

```bash
ros2 topic list | grep livox
ros2 topic info /livox/lidar
timeout 5s ros2 topic hz /livox/lidar
```

正常情况下 `/livox/lidar` 应该是：

```text
Type: livox_ros_driver2/msg/CustomMsg
Publisher count: 1
```

第 5 步，确认有消息后再拍一帧：

```bash
python3 scripts/offline/capture_pointcloud_once.py \
  --type livox \
  --topic /livox/lidar \
  --prefix livox_raw_single_frame
```

也可以指定输出文件：

```bash
python3 scripts/offline/capture_pointcloud_once.py \
  --type livox \
  --topic /livox/lidar \
  --output data/pcd/livox_raw_single_frame_test.pcd
```

第 6 步，确认 PCD 和元信息文件已经生成：

```bash
ls -lh data/pcd/livox_raw_single_frame_*.pcd
ls -lh data/fusion_frames/livox_raw_single_frame_*.txt
sed -n '1,20p' data/fusion_frames/livox_raw_single_frame_*.txt
```

第 7 步，采集完成后回到终端 A，按 `Ctrl-C` 停止 Livox driver。

如果出现：

```text
timeout waiting for one message on /livox/lidar
```

按这个顺序查：

```bash
env | grep -E '^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|ROS_LOCALHOST_ONLY)='
ros2 topic list
ros2 node list
ros2 topic info /livox/lidar
ros2 node info /livox_lidar_publisher
ping 192.168.1.118
```

如果 `ros2 topic list` 只有 `/parameter_events` 和 `/rosout`，说明当前 ROS 2
域里没有看到 Livox 发布者。优先确认终端是否执行了第 1 步，以及终端 A 的
Livox driver 是否还在运行。

### 6.3 保存 FAST-LIVO2 地图 PCD

FAST-LIVO2 配置文件由 `src/third_party/FAST-LIVO2-ROS2` 提供，也可以通过
`fastlivo_params_file` 显式指定，例如：

```text
src/third_party/FAST-LIVO2-ROS2/config/avia.yaml
```

确认这些参数：

```yaml
map_file_path: "data/maps/fastlivo_map.pcd"

pcd_save:
  pcd_save_en: true
  interval: -1
```

启动 FAST-LIVO2 后，调用保存服务：

```bash
ros2 service list | grep map_save
ros2 service call /map_save std_srvs/srv/Trigger "{}"
```

如果 `map_file_path` 是相对路径，它相对于你启动 launch 时所在目录。建议在工作区根目录启动，并把输出写到 `data/maps/`。

FAST-LIVO2 在退出时也会尝试写，具体路径取决于所用 fork 的配置：

```text
<fast_livo_workspace>/PCD/scans.pcd
```

但现场不要只依赖退出自动保存，建议显式调用 `/map_save`，同时录 bag。

### 6.4 `/mapping/save` 的用途

项目里的系统服务：

```bash
ros2 service call /mapping/save robot_interfaces/srv/SaveMap \
  "{file_path: data/maps/test_map, file_format: pcd}"
```

当前 `system_manager_node` 只写管理元数据，不会把 `/cloud_registered` 或 `/fusion/cloud/fused` 真正导出为 PCD。真正点云保存优先使用 bag 或 FAST-LIVO2 的 `/map_save`。

## 7. 外参调参工具

编译：

```bash
cmake -S tools/manual_extrinsic_tuner -B /tmp/manual_extrinsic_tuner_build
cmake --build /tmp/manual_extrinsic_tuner_build
```

启动：

```bash
/tmp/manual_extrinsic_tuner_build/manual_extrinsic_tuner \
  --lidar-pcd data/pcd/livox_raw_single_frame_20260512_124617.pcd \
  --depth-npy data/pcd/depth_20260510_125751.npy \
  --fx 579.614 --fy 579.614 --cx 316.897 --cy 230.995 \
  --max-display-points 0 \
  --output-yaml data/fused/camera_to_livox_manual.yaml
```

快捷键：

```text
m      粗调 / 细调
e      评估当前外参
s      保存
r      重置
q/Esc  退出
```

注意：外参必须使用同步采集的 depth 和 LiDAR 数据。不同日期或不同场景的数据只能测试工具，不能可靠标定。

## 8. RViz2 查看点云

每个新终端都先执行：

```bash
cd /workspace/multi_sensor_mapping_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
```

RViz2 只能直接显示 `sensor_msgs/msg/PointCloud2`。本项目默认
`/livox/lidar` 是 `livox_ros_driver2/msg/CustomMsg`，给 FAST-LIVO2 用；
不要在 RViz2 里直接用普通 `PointCloud2` 显示去看这个默认话题。

### 8.1 推荐：看 FAST-LIVO2 / 融合实时点云

终端 A 启动建图链路：

```bash
ros2 launch mapping_bringup mid360_mapping.launch.py
```

或者启动完整 Ubuntu 端：

```bash
ros2 launch mapping_bringup mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true
```

终端 B 先确认点云话题有数据：

```bash
ros2 topic hz /cloud_registered
ros2 topic hz /fusion/cloud
ros2 topic hz /fusion/cloud/fused
```

启动 RViz2：

```bash
rviz2
```

RViz2 里按这个顺序设置：

```text
Global Options -> Fixed Frame: camera_init
Displays -> Add -> By topic -> /cloud_registered -> PointCloud2
```

也可以手动添加：

```text
Displays -> Add -> PointCloud2
PointCloud2 -> Topic: /cloud_registered
PointCloud2 -> Style: Flat Squares
PointCloud2 -> Size (Pixels): 2 或 3
PointCloud2 -> Color Transformer: AxisColor 或 Intensity
PointCloud2 -> Decay Time: 0.2 到 2.0
```

常用实时点云话题：

```text
/cloud_registered     FAST-LIVO2 注册点云，Fixed Frame 通常用 camera_init
/Laser_map            FAST-LIVO2 地图点云，Fixed Frame 通常用 camera_init
/fusion/cloud         桥接后的 FAST-LIVO2 点云，Fixed Frame 通常用 camera_init
/fusion/cloud/fused   雷达 + 相机融合点云，Fixed Frame 通常用 camera_init
/depth_camera/points  相机点云，Fixed Frame 可先用 camera_depth_frame
```

如果要直接使用 FAST-LIVO2 自带 RViz 配置：

```bash
ros2 launch mapping_bringup mid360_mapping.launch.py \
  fastlivo_use_rviz:=true
```

也可以只打开这个 RViz 配置，不重新启动建图：

```bash
rviz2 -d "$(ros2 pkg prefix fast_livo)/share/fast_livo/rviz_cfg/fast_livo2.rviz"
```

### 8.2 只看 Livox 原始实时点云

项目默认 Livox driver 发布 `CustomMsg`，适合 FAST-LIVO2，不适合 RViz2 直接看。
如果只是为了看 MID360 原始点云，可以用 Livox 官方 RViz launch。它会用
`PointCloud2` 格式启动 driver 并自动打开 RViz2：

```bash
ros2 launch livox_ros_driver2 rviz_MID360_launch.py
```

正常情况下 RViz2 里：

```text
Global Options -> Fixed Frame: livox_frame
PointCloud2 -> Topic: /livox/lidar
```

注意：这个命令会自己启动一个 Livox driver，且 `/livox/lidar` 类型会变成
`sensor_msgs/msg/PointCloud2`。不要和本项目的 `mid360_mapping.launch.py`
或 `cloud_processing.launch.py launch_livox:=true` 同时抢同一个雷达。
要跑 FAST-LIVO2 时，仍然用本项目默认的 `CustomMsg` 启动方式。

确认当前 `/livox/lidar` 到底是什么类型：

```bash
ros2 topic info /livox/lidar
```

如果输出是下面这样，才能用 RViz2 普通 `PointCloud2` 显示：

```text
Type: sensor_msgs/msg/PointCloud2
```

如果输出是下面这样，就说明这是 FAST-LIVO2 使用的 Livox 自定义消息：

```text
Type: livox_ros_driver2/msg/CustomMsg
```

### 8.3 查看已保存的 PCD 文件

用 `pcl_ros` 把 PCD 临时发布成 `PointCloud2`，再用 RViz2 看。

终端 A 发布 PCD：

```bash
ros2 run pcl_ros pcd_to_pointcloud --ros-args \
  -p file_name:=data/pcd/livox_raw_single_frame_1779008025_730314756.pcd \
  -p tf_frame:=livox_frame \
  -p publishing_period_ms:=1000 \
  -r cloud_pcd:=/pcd/livox_raw
```

换成最新 PCD 可以用：

```bash
ls -lt data/pcd/livox_raw_single_frame_*.pcd | head
```

终端 B 打开 RViz2：

```bash
rviz2
```

RViz2 里设置：

```text
Global Options -> Fixed Frame: livox_frame
Displays -> Add -> By topic -> /pcd/livox_raw -> PointCloud2
```

如果打开的是 FAST-LIVO2 保存的地图 PCD，通常把 `tf_frame` 和 Fixed Frame 都设成
`camera_init`：

```bash
ros2 run pcl_ros pcd_to_pointcloud --ros-args \
  -p file_name:=data/maps/fastlivo_map.pcd \
  -p tf_frame:=camera_init \
  -p publishing_period_ms:=1000 \
  -r cloud_pcd:=/pcd/fastlivo_map
```

对应 RViz2：

```text
Global Options -> Fixed Frame: camera_init
Displays -> Add -> By topic -> /pcd/fastlivo_map -> PointCloud2
```

### 8.4 回放 bag 时用 RViz2

终端 A 启动处理节点，使用仿真时间：

```bash
ros2 launch mapping_bringup mapping.launch.py \
  launch_livox:=false \
  launch_fastlivo:=false \
  use_sim_time:=true
```

终端 B 回放 bag：

```bash
ros2 bag play bags/mapping_debug --clock
```

终端 C 打开 RViz2，也使用仿真时间：

```bash
rviz2 --ros-args -p use_sim_time:=true
```

RViz2 里常用设置：

```text
Global Options -> Fixed Frame: camera_init
Displays -> Add -> By topic -> /fusion/cloud/fused -> PointCloud2
```

如果只想看 bag 里原始话题，不启动处理节点，也可以直接回放后在 RViz2 里添加
bag 中已有的 `PointCloud2` 话题。

### 8.5 校正 PCD 并标特征物体

原始采集保持 Livox driver 外参为 0。确定需要 `pitch=30°` 后，先生成一个新的
校正 PCD，不覆盖原始文件：

```bash
python3 scripts/offline/transform_pcd.py \
  --input data/pcd/livox_raw_single_frame_1779018093_052544277.pcd \
  --output data/pcd/livox_pitch30_single_frame_1779018093_052544277.pcd \
  --pitch 30
```

如果单帧点云太稀疏，先让 Livox driver 保持运行，再累积多帧到 50 万点：

```bash
python3 scripts/offline/capture_pointcloud_accumulate.py \
  --type livox \
  --topic /livox/lidar \
  --target-points 500000 \
  --prefix book_raw_500k
```

再把 50 万点 PCD 做 `pitch=30°` 校正：

```bash
python3 scripts/offline/transform_pcd.py \
  --input data/pcd/book_raw_500k_1779020224_970493008.pcd \
  --output data/pcd/book_pitch30_500k_1779020224_970493008.pcd \
  --pitch 30
```

把校正后的 PCD 发布成 RViz2 可显示的 `PointCloud2`：

```bash
ros2 run pcl_ros pcd_to_pointcloud --ros-args \
  -p file_name:=data/pcd/livox_pitch30_single_frame_1779018093_052544277.pcd \
  -p tf_frame:=livox_pitch30_frame \
  -p publishing_period_ms:=1000 \
  -r cloud_pcd:=/pcd/livox_pitch30
```

另开终端，记录 RViz2 点击的特征点，并在 RViz2 里显示球和编号：

```bash
python3 scripts/offline/annotate_clicked_points.py \
  --output data/annotations/livox_pitch30_features.csv \
  --labels board_left,board_right,board_center
```

再开 RViz2：

```bash
rviz2
```

RViz2 设置：

```text
Global Options -> Fixed Frame: livox_pitch30_frame
Displays -> Add -> By topic -> /pcd/livox_pitch30 -> PointCloud2
Displays -> Add -> By topic -> /feature_markers -> MarkerArray
工具栏选择 Publish Point，然后点击特征物体边缘或角点
```

点击后特征点会保存到：

```text
data/annotations/livox_pitch30_features.csv
```

如果 65 mm 板子用于校验尺寸，建议先点板子的左右边缘，标签用
`board_left,board_right`。两个点的三维距离应接近 `0.065 m`。

### 8.6 RViz2 不显示时按顺序查

先查话题有没有数据：

```bash
ros2 topic list
ros2 topic info /cloud_registered
ros2 topic hz /cloud_registered
```

查点云消息类型。RViz2 普通点云显示要求类型是
`sensor_msgs/msg/PointCloud2`：

```bash
ros2 topic info /cloud_registered
ros2 topic info /fusion/cloud/fused
ros2 topic info /depth_camera/points
ros2 topic info /livox/lidar
```

查点云自身的 frame，再把 RViz2 的 Fixed Frame 设成同一个 frame，或者确保 TF
能从 Fixed Frame 变换到该 frame：

```bash
ros2 topic echo /cloud_registered --once --field header.frame_id
ros2 topic echo /fusion/cloud/fused --once --field header.frame_id
ros2 topic echo /depth_camera/points --once --field header.frame_id
```

常见 Fixed Frame 对照：

```text
livox_frame         Livox 原始点云或原始 PCD
camera_init         FAST-LIVO2 /cloud_registered、/Laser_map、/fusion/cloud
camera_depth_frame  相机 /depth_camera/points
```

如果 RViz2 状态栏提示 TF 或 Fixed Frame 错误：

```bash
ros2 run tf2_ros tf2_echo camera_init camera_depth_frame
ros2 run tf2_ros tf2_echo camera_init livox_frame
ros2 run tf2_tools view_frames
```

如果 RViz2 里有 Display 但一直显示 `No messages received`：

```bash
ros2 topic hz <点云话题>
ros2 topic info -v <点云话题>
```

然后在 RViz2 的该 `PointCloud2` 显示项里检查：

```text
Topic 是否选对
Reliability Policy 可尝试 Best Effort
Fixed Frame 是否和点云 frame/TF 匹配
Size (Pixels) 是否太小
Color Transformer 是否选了不存在的字段
```

如果 RViz2 窗口打不开，先确认当前环境有图形显示：

```bash
echo $DISPLAY
```

容器里运行 RViz2 时，先看本手册“容器启动”一节和 `docs/run/container.md` 里的
GUI / `xhost` 说明。

## 9. TF 检查

检查相机是否能变换到 FAST-LIVO2 frame：

```bash
ros2 run tf2_ros tf2_echo camera_init camera_depth_frame
```

检查雷达 frame：

```bash
ros2 run tf2_ros tf2_echo camera_init lidar_link
```

查看 TF 树：

```bash
ros2 run tf2_tools view_frames
```

生成文件通常是：

```text
frames.pdf
```

## 10. 常用检查命令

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
```

接口：

```bash
ros2 interface show livox_ros_driver2/msg/CustomMsg
ros2 interface show sensor_msgs/msg/PointCloud2
ros2 interface show robot_interfaces/srv/SaveMap
```

服务：

```bash
ros2 service list
ros2 service type /map_save
ros2 service type /mapping/save
```

参数：

```bash
ros2 param list /cloud_fusion_node
ros2 param get /cloud_fusion_node enable_camera_fusion
ros2 param get /fast_livo_bridge_node input_cloud_topic
```

## 11. 容器启动

相机输入端：

```bash
./scripts/container/podman-run.sh sensors
```

本地主链路：

```bash
LAUNCH_LIVOX=true LAUNCH_FASTLIVO=true ./scripts/container/podman-run.sh mapping
```

进入调试 shell：

```bash
./scripts/container/podman-run.sh shell
```

如果 GUI 工具无法打开，宿主机执行：

```bash
xhost +local:
```

调完后恢复：

```bash
xhost -local:
```

## 12. 常见问题

### `/livox/lidar` 没数据

检查：

```bash
ip addr
ping <MID360_IP>
ros2 node list | grep livox
ros2 topic list | grep livox
```

重点看 `MID360_config.json` 里的 `host_net_info.*_ip` 是否是连接雷达那块网卡的 IP。

### `/cloud_registered` 没数据

检查：

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 node list | grep fast
```

如果 `/livox/lidar` 有数据但 `/cloud_registered` 没数据，优先检查 FAST-LIVO2 配置 `common.lid_topic` 和 `common.imu_topic`。

### `/fusion/cloud/fused` 没数据

检查：

```bash
ros2 topic hz /fusion/cloud
ros2 topic hz /depth_camera/points
ros2 run tf2_ros tf2_echo camera_init camera_depth_frame
```

如果只想先验证雷达链路，可以临时把：

```text
src/mapping/cloud_fusion_pkg/config/fusion_params.yaml
```

里的：

```yaml
enable_camera_fusion: false
```

### 录包后回放没时间

如果节点使用 `use_sim_time:=true`，回放必须加：

```bash
ros2 bag play <bag_dir> --clock
```

### PCD 没保存出来

检查：

```bash
ros2 service list | grep map_save
ros2 service call /map_save std_srvs/srv/Trigger "{}"
```

并确认 `mid360.yaml`：

```yaml
pcd_save:
  pcd_save_en: true
```

`/mapping/save` 不是实际点云导出接口，只写管理元数据。

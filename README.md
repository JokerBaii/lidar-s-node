# multi_sensor_mapping_ws

默认目标：在本地主控机完成 FAST-LIVO2 注册点云预处理、结构感知融合、本机累计重建和模型导出。
代码只保留 ROS 2 本地链路，不再维护额外协议层、发送桥或容器部署入口。

## 主链路

```text
FAST-LIVO2 /cloud_registered
  -> mapping_runtime_pkg /fusion/cloud
  -> mapping_runtime_pkg /fusion/cloud/fused
  -> mapping_runtime_pkg /model/cloud
  -> mapping_runtime_pkg /model/cloud/accumulated
  -> mapping_runtime_pkg /model/mesh_preview
```

可选相机输入：

```text
/depth_camera/points -> mapping_runtime_pkg
```

## 目录

```text
src/interfaces/   robot_interfaces
src/sensors/      depth_camera_pkg
src/mapping/      mapping_runtime_pkg
src/third_party/  FAST-LIVO2, livox_ros_driver2, vikit
scripts/          compile, ops, quality, offline
docs/             run, dev, hardware
tools/            manual_extrinsic_tuner
```

`bags/`、`data/`、`build/`、`install/`、`log/` 是本地数据或构建产物，不作为源码结构的一部分。

## 快速开始

本机编译：

```bash
./scripts/compile/all.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
```

常用编译入口：

```bash
./scripts/compile/mapping.sh
./scripts/compile/sensors.sh
```

质量检查：

```bash
./scripts/quality/check-self.sh
```

## 运行入口

```bash
ros2 launch mapping_runtime_pkg mapping.launch.py
ros2 launch mapping_runtime_pkg depth_camera_input.launch.py
ros2 launch mapping_runtime_pkg record_bag.launch.py
```

常用脚本：

```bash
./scripts/ops/run-mapping.sh
./scripts/ops/run-sensors.sh
```

MID360 上机前按现场网卡和雷达地址修改：

```text
src/third_party/livox_ros_driver2/config/MID360_config.json
```

主要参数位置：

```text
src/mapping/mapping_runtime_pkg/config/fastlivo_bridge_params.yaml
src/mapping/mapping_runtime_pkg/config/fusion_params.yaml
src/mapping/mapping_runtime_pkg/config/system_params.yaml
src/mapping/mapping_runtime_pkg/config/calibration.yaml
src/sensors/depth_camera_pkg/config/camera_params.yaml
```

## 文档

- [项目结构详图](docs/dev/project-tree.md)
- [文档索引](docs/README.md)
- [本地主链路部署](docs/run/local-pipeline.md)
- [雷达点云命令手册](docs/run/lidar-commands.md)
- [开发维护指南](docs/dev/maintenance.md)
- [深度摄像头信息](docs/hardware/depth-camera.md)

# multi_sensor_mapping_ws

默认目标：在本地主控机完成 FAST-LIVO2 注册点云预处理、结构感知融合，再把兼容建模点云发送给建模程序。深度相机输入和独立建模桥都是可选扩展。

![主链路部署架构图](docs/assets/machine-connectivity-architecture.svg)

## 主链路

```text
FAST-LIVO2 /cloud_registered
  -> cloud_processing_pkg /fusion/cloud
  -> cloud_fusion_pkg /fusion/cloud/fused
  -> cloud_fusion_pkg /model/cloud
  -> model_bridge_pkg
```

可选相机输入：

```text
/depth_camera/points -> cloud_fusion_pkg
```

## 目录

```text
src/interfaces/   robot_interfaces
src/sensors/      depth_camera_pkg, sensor_bringup
src/mapping/      cloud_processing_pkg, cloud_fusion_pkg, mapping_bringup, system_manager_pkg
src/bridge/       model_bridge_pkg
src/third_party/  FAST-LIVO2, livox_ros_driver2, vikit
scripts/          compile, container, ops, quality, offline
docs/             run, dev, hardware, assets
```

`bags/`、`data/`、`build/`、`install/`、`log/` 是本地运行或构建产物，不作为代码结构入口。

## 快速启动

```bash
./scripts/container/podman-build.sh
./scripts/container/podman-run.sh mapping
```

常用角色：

```bash
./scripts/container/podman-run.sh mapping   # 本地主链路
./scripts/container/podman-run.sh sensors   # 可选深度相机输入
./scripts/container/podman-run.sh bridge    # 可选独立建模发送桥
./scripts/container/podman-run.sh shell
```

本机编译：

```bash
./scripts/compile/all.sh
source install/setup.bash
```

按能力域编译：

```bash
./scripts/compile/mapping.sh
./scripts/compile/sensors.sh
./scripts/compile/bridge.sh
```

质量检查：

```bash
./scripts/quality/check-self.sh
```

## 关键入口

```bash
ros2 launch mapping_bringup mapping.launch.py
ros2 launch mapping_bringup mid360_mapping.launch.py
ros2 launch mapping_bringup depth_camera_input.launch.py
ros2 launch model_bridge_pkg model_bridge.launch.py
```

MID360 上机前按现场网卡和雷达地址修改：

```text
src/third_party/livox_ros_driver2/config/MID360_config.json
```

主要参数位置：

```text
src/mapping/cloud_processing_pkg/config/fastlivo_bridge_params.yaml
src/mapping/cloud_fusion_pkg/config/fusion_params.yaml
src/bridge/model_bridge_pkg/config/bridge_params.yaml
src/sensors/depth_camera_pkg/config/camera_tf.yaml
```

## 文档

- [文档索引](docs/README.md)
- [本地主链路部署](docs/run/local-pipeline.md)
- [容器部署](docs/run/container.md)
- [开发维护指南](docs/dev/maintenance.md)
- [深度摄像头信息](docs/hardware/depth-camera.md)

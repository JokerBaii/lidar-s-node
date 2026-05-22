# 项目结构详图

```text
multi_sensor_mapping_ws/
├── src/
│   ├── interfaces/robot_interfaces/    # msg/srv/action 接口定义
│   │   ├── action/  msg/  srv/
│   ├── mapping/mapping_runtime_pkg/    # 主链路（核心）
│   │   ├── config/    include/    launch/    src/    test/
│   ├── sensors/depth_camera_pkg/       # 深度相机采集与转换
│   │   ├── config/    include/    launch/    src/    test/
│   └── third_party/                    # 第三方（不在版本控制中）
│       ├── FAST-LIVO2-ROS2/
│       ├── livox_ros_driver2/
│       └── rpg_vikit_ros2_fisheye/
├── scripts/
│   ├── compile/       # all.sh  mapping.sh  sensors.sh
│   ├── ops/           # run-mapping.sh  run-sensors.sh  setup-network.sh  sync-time.sh
│   ├── quality/       # check-self.sh
│   └── offline/       # 点云捕获、融合、标注等 Python 脚本
├── docs/
│   ├── run/           # local-pipeline.md  lidar-commands.md
│   ├── dev/           # maintenance.md  project-tree.md
│   └── hardware/      # depth-camera.md
├── tools/manual_extrinsic_tuner/       # 独立外参标定工具
├── data/              # pcd/  ply/  mesh/  calibration/  fusion_frames/  fused/
├── bags/                                 # ROS 2 bag 录包
├── build/  install/  log/               # colcon 产物
└── README.md
```

## 目录说明

| 目录 | 用途 | 版本控制 |
|------|------|:---:|
| `src/` | ROS 2 源码包 | 是 |
| `scripts/` | 编译/运维/质检/离线脚本 | 是 |
| `docs/` | 项目文档 | 是 |
| `tools/` | 独立工具（不参与 colcon 构建） | 是 |
| `bags/` `data/` `build/` `install/` `log/` | 运行时数据或构建产物 | 否 |

## `mapping_runtime_pkg` 模块

| 模块 | 职责 |
|------|------|
| `src/lidar/` | FAST-LIVO2 点云接入与预处理 |
| `src/fusion/` | TF 变换、同步、融合、边界见证运行时 |
| `src/reconstruction/` | 体素累计、网格生成、模型导出、系统管理 |
| `src/boundary_witness/` | 边界见证几何与协调逻辑 |

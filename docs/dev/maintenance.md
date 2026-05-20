# 开发维护指南

本文面向继续维护本仓库的开发者，记录包边界、质量门禁和常见修改流程。

## 包边界

| 包 | 维护重点 |
| --- | --- |
| `robot_interfaces` | 只放共享 msg/srv/action；接口变更需要同步 README 和调用方。 |
| `depth_camera_pkg` | 深度图、CameraInfo、可选 RGB 到 `PointCloud2` 的转换和相机端参数。 |
| `cloud_processing_pkg` | FAST-LIVO2 `/cloud_registered` 接入、TF 对齐和字段保留式点云预处理。 |
| `boundary_witness_mesh` | 边界见证 sketch、exactification frontier 和 separator 合成库。 |
| `cloud_fusion_pkg` | LiDAR/Camera 时间匹配、TF 对齐、体素融合和建模点云发布。 |
| `system_manager_pkg` | 系统状态、建图服务、保存/重置流程，以及基于 `/model/cloud` 缓存导出 `ply/pcd` 的建模 action。 |
| `model_bridge_pkg` | `ModelCloud` 序列化、TCP/WebSocket/log 发送和发送队列。 |
| `sensor_bringup` / `mapping_bringup` | 各端 launch 编排和共享配置入口。 |

FAST-LIVO2 的 ROS 2 包 `fast_livo` 按第三方源码处理，放在
`src/third_party/FAST-LIVO2-ROS2`；vikit 依赖放在
`src/third_party/rpg_vikit_ros2_fisheye`。第三方包默认只要求能随工作区编译，
不把上游 lint/test 纳入本项目门禁。

## 质量门禁

提交前推荐运行：

```bash
./scripts/quality/check-self.sh
```

脚本流程：

1. 全量 `colcon build --base-paths src/interfaces src/sensors src/mapping src/bridge src/third_party`，覆盖自研包和第三方包。
2. 清理旧 test-result，避免历史第三方 lint 结果污染本次检查。
3. 仅对自研包执行 `colcon test --packages-select ...`。
4. 运行 `colcon test-result --verbose` 输出失败详情。

如果只想确认编译：

```bash
./scripts/compile/all.sh
```

能力域编译脚本只是同一入口的薄包装；需要时也可以直接指定 profile：

```bash
./scripts/compile/all.sh sensors
./scripts/compile/all.sh mapping
./scripts/compile/all.sh bridge
```

## 代码规范

- C++ 使用 C++17，保持 `-Wall -Wextra -Wpedantic` 干净。
- 自研源码不添加逐文件 MIT 头；许可信息保留在各包 `LICENSE` 和 `package.xml` 中。
- 代码和 launch 文件保留 `ament_lint_auto` 的通用检查；`copyright`/`cpplint`
  不作为硬门禁，避免维护时被逐文件版权头要求牵制。
- 新增可复用纯逻辑时优先放进小类或 helper，并配套 gtest；节点回调只保留 ROS I/O 和流程编排。
- 不修改 msg/srv/action、默认话题、参数或 launch 语义，除非同步更新 README、配置和调用方。

## 测试落点

- 点云/序列化纯逻辑优先单测，不依赖真实硬件。
- TF、DDS、传感器驱动属于硬件验证范围，写进 `docs/run/local-pipeline.md` 或具体设备文档。
- 修改 `model_bridge_pkg` 协议时，扩展 `test_cloud_serializer` 覆盖 header 字段和 payload 兼容性。
- 修改融合时间策略时，扩展 `test_sync_policy` 覆盖边界时间差和异常参数。
- 修改 `boundary_witness_mesh` 时，补充冲突、不可行 separator 和 invalid input 测试。

## 常见流程

新增参数：

1. 在节点中 `declare_parameter` 并做范围钳制或错误日志。
2. 更新对应 `config/*.yaml` 默认值和注释。
3. 更新 README 或专题文档中的参数说明。
4. 为纯逻辑分支补测试，最后跑 `./scripts/quality/check-self.sh`。

新增 launch 入口：

1. 放在对应 bringup 包 `launch/` 下。
2. 参数名保持显式、可从命令行覆盖。
3. 确认 flake8 行宽不超过 99。
4. 如果是常用入口，同步 README 的启动入口列表。

第三方包更新：

1. 保持上游源码改动最小，优先记录版本和必要配置。
2. 先跑 `./scripts/compile/all.sh`，确认第三方仍能编译。
3. 不为上游代码批量修 lint；质量脚本只约束自研包。

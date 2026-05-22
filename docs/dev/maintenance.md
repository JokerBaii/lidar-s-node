# 开发维护指南

本文面向继续维护本仓库的开发者，记录当前包边界、质量门禁和常见修改流程。

## 包边界

| 包 | 维护重点 |
| --- | --- |
| `robot_interfaces` | 只放共享 msg/srv/action；接口变更需要同步调用方和文档。 |
| `depth_camera_pkg` | 深度图、CameraInfo、可选 RGB 到 `PointCloud2` 的转换，以及相机端参数。 |
| `mapping_runtime_pkg` | 主链路唯一运行时包，包含 FAST-LIVO2 点云预处理接入、LiDAR/Camera 融合、边界见证运行时、体素累计重建、网格预览、模型导出和公开 launch 入口。 |

第三方包按源码依赖处理，放在 `src/third_party/`。第三方默认只要求能随工作区编译，不把上游 lint/test 纳入本项目门禁。

`mapping_runtime_pkg` 包内按职责分层：

- `include/mapping_runtime_pkg/lidar` 和 `src/lidar`：FAST-LIVO2 点云接入与预处理。
- `include/mapping_runtime_pkg/fusion` 和 `src/fusion`：点云 TF、同步、融合和边界见证运行时。
- `include/mapping_runtime_pkg/reconstruction` 和 `src/reconstruction`：体素累计、网格生成、导出和系统管理。
- `include/mapping_runtime_pkg/boundary_witness` 和 `src/boundary_witness`：边界见证几何与协调逻辑。
- `include/mapping_runtime_pkg/common`：公共基础类型。

## 质量门禁

提交前推荐运行：

```bash
./scripts/quality/check-self.sh
```

脚本流程：

1. 全量 `colcon build --base-paths src/interfaces src/sensors src/mapping src/third_party`。
2. 清理旧 `test-result`，避免历史结果污染本次检查。
3. 只对自研包执行 `colcon test --packages-select ...`。
4. 用 `colcon test-result --verbose` 输出失败详情。

如果只想确认编译：

```bash
./scripts/compile/all.sh
```

按能力域编译：

```bash
./scripts/compile/sensors.sh
./scripts/compile/mapping.sh
```

## 代码规范

- C++ 使用 C++17，保持 `-Wall -Wextra -Wpedantic` 干净。
- 自研源码不添加逐文件 MIT 头；许可信息保留在包级 `LICENSE` 和 `package.xml` 中。
- 新增可复用纯逻辑时优先放进 helper 或独立类，并补 gtest；节点回调只保留 ROS I/O 和流程编排。
- 不再新增第二套外参/TF 配置语义。标定统一收口到 `src/mapping/mapping_runtime_pkg/config/calibration.yaml`。
- 公开 launch 入口只保留：
  - `mapping_runtime_pkg/launch/mapping.launch.py`
  - `mapping_runtime_pkg/launch/depth_camera_input.launch.py`
  - `mapping_runtime_pkg/launch/record_bag.launch.py`

## 测试落点

- 点云和重建纯逻辑优先单测，不依赖真实硬件。
- 修改本机重建逻辑时，优先补 `reconstruction_utils` 测试，而不是只做 RViz 目检。
- 修改融合时间策略时，扩展 `test_sync_policy` 覆盖边界时间差和异常参数。
- 修改边界见证几何逻辑时，补充 `test/boundary_witness/` 下的冲突、不可行 separator 和 invalid input 测试。
- `mapping_runtime_pkg/test/integration/runtime_nodes_smoke.py` 是包级 smoke test，负责验证 3 个运行时节点都能带默认参数启动。

## 常见流程

新增参数：

1. 在节点中 `declare_parameter` 并做范围钳制或错误日志。
2. 更新对应 `config/*.yaml` 默认值和注释。
3. 更新 README 或专题文档中的参数说明。
4. 补纯逻辑测试，最后跑 `./scripts/quality/check-self.sh`。

新增 launch 入口：

1. 只放在 `src/mapping/mapping_runtime_pkg/launch/`。
2. 参数名保持显式，可从命令行覆盖。
3. 确认 flake8 行宽不超过 99。
4. 如果是常用入口，同步更新 README 和运行手册。

第三方包更新：

1. 保持上游源码改动最小，优先记录版本和必要配置。
2. 先跑 `./scripts/compile/all.sh` 确认全量编译通过。
3. 不为上游代码批量修 lint；质量脚本只约束自研包。

# Astra Pro Plus 深度摄像头

本文记录本项目深度摄像头的型号、关键参数和 ROS 2 接入建议。当前项目深度摄像头确定为 Orbbec Astra Pro Plus。

资料核对日期：2026-04-29。

## 设备定位

Astra Pro Plus 是奥比中光 Orbbec Astra 系列 RGB-D 深度摄像头，基于单目结构光 3D 成像技术。设备由红外投影仪、红外相机、深度计算处理器和彩色相机组成，可输出深度图和彩色图，适合机器人避障、环境感知、3D 扫描、体感交互等场景。

在本项目中，Astra Pro Plus 负责 Fedora 传感器端的近距离 RGB-D 感知，输出深度图或相机点云，再进入 ROS 2 网络，供后续点云融合、建图辅助和建模端使用。

## 关键规格

| 项目 | 参数 |
| --- | --- |
| 厂商 | Orbbec / 奥比中光 |
| 型号 | Astra Pro Plus |
| 深度技术 | 单目结构光 |
| 基线 | 75 mm |
| 深度范围 | 0.6 m - 8 m |
| 深度精度 | 3 mm @ 1 m |
| 深度分辨率 | 640x480@30 FPS、320x240@30 FPS、160x120@30 FPS |
| 彩色分辨率 | 1920x1080@30 FPS、1280x720@30 FPS、640x480@30 FPS |
| 深度 FOV | H58.4°, V45.5° |
| 彩色 FOV | H66.1°, V40.2° |
| 延迟 | 30 ms - 45 ms |
| 数据传输 | USB 2.0 |
| 供电方式 | USB |
| 功耗 | 2.5 W max，峰值电流 500 mA max |
| 彩色视频接口 | UVC |
| 支持系统 | Android / Linux / Windows 7 / Windows 10 |
| 工作温度 | 10 °C - 40 °C |
| 安全性 | Class 1 激光 |
| 外形尺寸 | 164.85 mm x 40.00 mm x 48.25 mm |

## ROS 2 接入建议

### 驱动选择

Astra Pro Plus 属于 Astra 系列传统 OpenNI 设备，深度流优先按 OpenNI SDK / Astra Camera ROS 2 驱动接入。

推荐核查顺序：

1. OpenNI SDK 是否能识别设备并读取深度流。
2. `ros2_astra_camera` 是否能发布 `/camera/depth/*` 和 `/camera/color/*` 话题。
3. 彩色图为 UVC 输出，驱动配置中需要确认彩色流或 UVC 彩色流已启用。

注意：OrbbecSDK ROS2 v2 wrapper 面向新设备更完整；官方支持表中 Astra Pro Plus 在 `main` 分支为 limited maintenance，在 `v2-main` 分支不支持。因此本项目接入 Astra Pro Plus 时，不应默认使用 OrbbecSDK ROS2 v2-main。

### 建议话题约定

外部相机驱动可保持默认命名，项目内部再通过 launch remap 或桥接节点统一命名。

| 数据 | 外部驱动常见话题 | 项目内部建议话题 |
| --- | --- | --- |
| 深度图 | `/camera/depth/image_raw` | `/depth_camera/depth/image_raw` |
| 深度相机信息 | `/camera/depth/camera_info` | `/depth_camera/depth/camera_info` |
| 彩色图 | `/camera/color/image_raw` 或 UVC 彩色话题 | `/depth_camera/color/image_raw` |
| 彩色相机信息 | `/camera/color/camera_info` | `/depth_camera/color/camera_info` |
| 点云 | `/camera/depth/points` 或自定义转换输出 | `/depth_camera/points` |

### 坐标系建议

建议在 `depth_camera_pkg` 中统一以下 frame：

| frame | 说明 |
| --- | --- |
| `camera_link` | 摄像头外壳或安装基准坐标系 |
| `camera_depth_frame` | 深度光学坐标系 |
| `camera_color_frame` | 彩色光学坐标系 |
| `base_link` | 机器人或传感器平台基准坐标系 |
| `map` / `odom` | 建图或里程计坐标系，由 FAST-LIO2 / 融合链路提供 |

相机到雷达或机体的外参不要写死在源码中，建议放入 `src/depth_camera_pkg/config/camera_tf.yaml` 或总启动参数文件，后续通过标定结果替换。

## 本项目落地方式

当前仓库中 `depth_camera_pkg` 仍是工程骨架，建议按下面职责划分实现：

| 模块 | 职责 |
| --- | --- |
| 外部 Orbbec 驱动 | 读取 Astra Pro Plus，发布深度图、彩色图、相机内参和可选点云 |
| `depth_camera_pkg` | 统一话题名、校验时间戳、深度图转点云、发布 `/depth_camera/points` |
| `sensor_bringup` | Fedora 传感器端一键启动深度摄像头链路 |
| `cloud_fusion_pkg` | 将相机点云与 FAST-LIO2 / 雷达点云按 TF 对齐并融合 |

建议优先完成最小验证链路：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 topic list
ros2 topic echo /camera/depth/camera_info
ros2 topic hz /camera/depth/image_raw
ros2 topic hz /camera/color/image_raw
```

如果相机驱动已经发布点云，再检查：

```bash
ros2 topic hz /camera/depth/points
ros2 run tf2_ros tf2_echo base_link camera_link
```

## 使用注意事项

- Astra Pro Plus 的有效深度范围从 0.6 m 开始，近于 0.6 m 的物体可能无法得到可靠深度。
- 结构光深度相机更适合室内环境；强阳光、透明物体、镜面反射和高反光表面会明显影响深度质量。
- USB 供电和数据稳定性会直接影响掉帧情况，建议使用短线、质量较好的 USB 线，并避免和高带宽设备共用不稳定 HUB。
- 彩色图和深度图存在不同 FOV 和内外参，做 RGB-D 点云或彩色点云时必须使用驱动输出的 `camera_info`，不要只按图像分辨率手算。
- Class 1 激光属于低风险等级，但调试时仍不建议长时间直视红外投影窗口。
- 摄像头发热属于正常现象，安装时应预留散热空间，并避免被其他热源直接加热。

## 参考资料

- Orbbec Astra Pro Plus Datasheet v1.2: https://developer-orbbec-oss.oss-cn-shenzhen.aliyuncs.com/library/product_doc/Astra_Pro_Plus_Datasheet_v1.2.pdf
- Orbbec Astra 系列商店页: https://store.orbbec.com/products/astra-1
- Orbbec OpenNI SDK: https://www.orbbec.com/developers/openni-sdk/
- Orbbec OpenNI SDK GitHub: https://github.com/orbbec/OpenNI_SDK
- Orbbec ROS 2 Astra Camera: https://github.com/orbbec/ros2_astra_camera
- OrbbecSDK ROS2 Wrapper 支持表: https://github.com/orbbec/OrbbecSDK_ROS2

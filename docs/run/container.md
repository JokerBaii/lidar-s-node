# 容器部署

本项目优先使用 Podman 部署，Docker 作为兼容备用。默认只需要启动本地主链路：
本地处理点云，再通过 `model_bridge_pkg` 发送给建模程序。深度相机端和独立建模桥
只作为可选扩展启动。

## 目录

容器相关文件已经整理为：

```text
Containerfile
container/
  entrypoint.sh
compose/
  roles.yml
scripts/
  container/
    podman-build.sh
    podman-run.sh
    docker-build.sh
    docker-run.sh
```

## 1. 构建镜像

在任意一台联网机器上执行：

```bash
cd /workspace/multi_sensor_mapping_ws
./scripts/container/podman-build.sh
```

镜像名：

```text
multi-sensor-mapping:humble
```

`Containerfile` 会自动安装 ROS 2 依赖、Livox-SDK2，并编译当前工作区。容器内使用非 symlink 方式安装，镜像运行时不依赖 `build/` 目录。

## 2. 导出镜像

构建完成后导出：

```bash
podman save multi-sensor-mapping:humble | gzip > multi-sensor-mapping-humble.tar.gz
```

拷贝到目标设备后导入：

```bash
gunzip -c multi-sensor-mapping-humble.tar.gz | podman load
```

## 3. 可选深度摄像头端

深度摄像头设备需要把 USB 设备透传给容器：

```bash
./scripts/container/podman-run.sh sensors
```

等价手动命令：

```bash
podman run --rm -it \
  --network=host \
  --ipc=host \
  --userns=keep-id \
  --security-opt label=disable \
  --privileged \
  -v /dev:/dev \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -e ROLE=sensors \
  -e DISPLAY=$DISPLAY \
  -e XAUTHORITY= \
  -e QT_QPA_PLATFORM=xcb \
  -e QT_X11_NO_MITSHM=1 \
  -e GDK_BACKEND=x11 \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e ROS_DOMAIN_ID=10 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e ROS_LOCALHOST_ONLY=0 \
  multi-sensor-mapping:humble
```

容器内默认启动：

```bash
ros2 launch sensor_bringup sensor_bringup.launch.py
```

## 4. 本地主链路

主控端运行建图、融合和建模发送主链路：

```bash
./scripts/container/podman-run.sh mapping
```

等价手动命令：

```bash
podman run --rm -it \
  --network=host \
  --ipc=host \
  --userns=keep-id \
  --security-opt label=disable \
  --privileged \
  -v /dev:/dev \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -e ROLE=mapping \
  -e DISPLAY=$DISPLAY \
  -e XAUTHORITY= \
  -e QT_QPA_PLATFORM=xcb \
  -e QT_X11_NO_MITSHM=1 \
  -e GDK_BACKEND=x11 \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e ROS_DOMAIN_ID=10 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e ROS_LOCALHOST_ONLY=0 \
  -e LAUNCH_LIVOX=true \
  -e LAUNCH_FASTLIVO=true \
  multi-sensor-mapping:humble
```

容器内默认启动：

```bash
ros2 launch mapping_bringup mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true
```

如果只想先测项目节点，不启动 Livox 和 FAST-LIVO2：

```bash
LAUNCH_LIVOX=false LAUNCH_FASTLIVO=false ./scripts/container/podman-run.sh mapping
```

## 5. 可选建模发送桥

默认 `mapping` 角色已经包含 `model_bridge_node`。只有需要单独调试建模发送桥时，
再启动这个角色；在 Windows 机器上推荐使用 WSL2 Ubuntu 环境。

```bash
./scripts/container/podman-run.sh bridge
```

容器内默认启动：

```bash
ros2 launch model_bridge_pkg model_bridge.launch.py
```

## 6. 进入调试 Shell

```bash
./scripts/container/podman-run.sh shell
```

进入后可手动执行：

```bash
ros2 topic list
ros2 topic hz /depth_camera/points
ros2 topic hz /fusion/cloud
ros2 topic echo /system/state
```

## 7. Compose

同一台机器上调试时可以使用 compose 文件。默认优先运行 `mapping`，其他角色只在
需要相机输入或独立建模桥时启动：

```bash
xhost +SI:localuser:$(id -un)
podman compose -f compose/roles.yml build
podman compose -f compose/roles.yml run --rm sensors
podman compose -f compose/roles.yml run --rm mapping
podman compose -f compose/roles.yml run --rm bridge
```

如果本机没有 `podman compose`，也可以直接使用 `scripts/container/podman-run.sh`。
跨主机运行时，建议每台机器只启动自己需要的角色。

## 8. Docker 兼容

如果设备只有 Docker：

```bash
./scripts/container/docker-build.sh
./scripts/container/docker-run.sh sensors
./scripts/container/docker-run.sh mapping
./scripts/container/docker-run.sh bridge
```

Docker 导出和导入：

```bash
docker save multi-sensor-mapping:humble | gzip > multi-sensor-mapping-humble.tar.gz
gunzip -c multi-sensor-mapping-humble.tar.gz | docker load
```

## 9. 注意事项

1. 只跑 Ubuntu 本地主链路时，不需要额外 DDS 发现验证。
2. 跨主机使用 ROS 2 话题时，各机器必须互相 `ping` 通，且 `ROS_DOMAIN_ID` 一致。
3. Linux 上 DDS 跨主机发现需要 host 网络，即 Podman 的 `--network=host`。
4. 摄像头端需要 `--privileged -v /dev:/dev` 才能访问 USB 摄像头。
5. Ubuntu MID360 端建议使用 `--network=host --privileged`，避免雷达网口和 UDP 通信被容器隔离。
6. 不要把宿主机旧的 `build/ install/ log/` 挂进容器覆盖镜像内的构建结果。

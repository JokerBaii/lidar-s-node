#!/usr/bin/env bash
set -eo pipefail

CONTAINER="${CONTAINER:-ubuntu2204-camera}"
WS_CONTAINER="${WS_CONTAINER:-/workspace/multi_sensor_mapping_ws}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}"
RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
MAP_NAME="${MAP_NAME:-fastlivo_dense_depth}"
START_RVIZ="${START_RVIZ:-1}"
POINTCLOUD_WS_URL="${POINTCLOUD_WS_URL:-ws://192.168.1.116:8765/pointcloud}"

log() {
  printf '[fastlivo-depth] %s\n' "$*"
}

have_passwordless_sudo() {
  sudo -n true >/dev/null 2>&1
}

device_node_from_sysfs() {
  local sys_path="$1"
  local bus dev
  bus="$(cat "${sys_path}/busnum" 2>/dev/null || true)"
  dev="$(cat "${sys_path}/devnum" 2>/dev/null || true)"
  if [[ -n "${bus}" && -n "${dev}" ]]; then
    printf '/dev/bus/usb/%03d/%03d\n' "${bus}" "${dev}"
  fi
}

find_orbbec_video_on_host() {
  local video video_name sys_path cursor vid pid
  for video in /dev/video*; do
    [[ -e "${video}" ]] || continue
    video_name="$(basename "${video}")"
    sys_path="$(readlink -f "/sys/class/video4linux/${video_name}/device" 2>/dev/null || true)"
    cursor="${sys_path}"
    while [[ -n "${cursor}" && "${cursor}" != "/" ]]; do
      if [[ -f "${cursor}/idVendor" && -f "${cursor}/idProduct" ]]; then
        vid="$(cat "${cursor}/idVendor")"
        pid="$(cat "${cursor}/idProduct")"
        if [[ "${vid}" == "2bc5" && "${pid}" == "050f" ]]; then
          printf '%s\n' "${video}"
          return 0
        fi
        break
      fi
      cursor="$(dirname "${cursor}")"
    done
  done
  return 1
}

ensure_container_legacy_video_node() {
  [[ -e /dev/video2 ]] && return 0
  have_passwordless_sudo || return 0

  local source_video major_hex minor_hex
  source_video="$(find_orbbec_video_on_host || true)"
  [[ -n "${source_video}" ]] || return 0

  read -r major_hex minor_hex < <(stat -c '%t %T' "${source_video}")
  sudo mknod /dev/video2 c "$((16#${major_hex}))" "$((16#${minor_hex}))" || true
  sudo chown root:video /dev/video2 >/dev/null 2>&1 || true
  sudo chmod a+rw /dev/video2 || true
  log "创建 /dev/video2 兼容节点 -> ${source_video}，用于启动旧 Podman 容器"
}

prepare_orbbec_devices_on_host() {
  local found_depth=0
  local found_color=0

  if ! have_passwordless_sudo; then
    log "没有免密 sudo；如果深度相机无法打开，请手动 chmod Orbbec USB/video 设备。"
    return 0
  fi

  for sys_path in /sys/bus/usb/devices/*; do
    [[ -f "${sys_path}/idVendor" && -f "${sys_path}/idProduct" ]] || continue
    local vid pid node base iface driver
    vid="$(cat "${sys_path}/idVendor")"
    pid="$(cat "${sys_path}/idProduct")"
    [[ "${vid}" == "2bc5" ]] || continue

    node="$(device_node_from_sysfs "${sys_path}")"
    if [[ -n "${node}" && -e "${node}" ]]; then
      sudo chmod a+rw "${node}" || true
      log "USB ${vid}:${pid} -> ${node} 已放开读写权限"
    fi

    if [[ "${pid}" == "060f" ]]; then
      found_depth=1
      base="$(basename "${sys_path}")"
      for iface in /sys/bus/usb/devices/"${base}":*; do
        [[ -L "${iface}/driver" ]] || continue
        driver="$(basename "$(readlink -f "${iface}/driver")")"
        if [[ "${driver}" == "snd-usb-audio" ]]; then
          echo -n "$(basename "${iface}")" | sudo tee /sys/bus/usb/drivers/snd-usb-audio/unbind >/dev/null || true
          log "已解绑深度设备音频接口 $(basename "${iface}")，避免 OpenNI claim 失败"
        fi
      done
    elif [[ "${pid}" == "050f" ]]; then
      found_color=1
    fi
  done

  for video in /dev/video*; do
    [[ -e "${video}" ]] || continue
    local video_name sys_path cursor vid pid
    video_name="$(basename "${video}")"
    sys_path="$(readlink -f "/sys/class/video4linux/${video_name}/device" 2>/dev/null || true)"
    cursor="${sys_path}"
    while [[ -n "${cursor}" && "${cursor}" != "/" ]]; do
      if [[ -f "${cursor}/idVendor" && -f "${cursor}/idProduct" ]]; then
        vid="$(cat "${cursor}/idVendor")"
        pid="$(cat "${cursor}/idProduct")"
        if [[ "${vid}" == "2bc5" && "${pid}" == "050f" ]]; then
          sudo chmod a+rw "${video}" || true
          log "彩色相机 ${video} 已放开读写权限"
        fi
        break
      fi
      cursor="$(dirname "${cursor}")"
    done
  done

  if [[ "${found_depth}" -eq 0 ]]; then
    log "未发现 Orbbec 深度子设备 2bc5:060f；本次启动会跳过深度驱动，物理重插后重新运行脚本。"
  fi
  if [[ "${found_color}" -eq 0 ]]; then
    log "未发现 Orbbec 彩色 UVC 子设备 2bc5:050f；将回退到容器内可用 video 设备。"
  fi
}

if ! podman container exists "${CONTAINER}"; then
  log "容器 ${CONTAINER} 不存在。"
  exit 1
fi

ensure_container_legacy_video_node

if [[ "$(podman inspect -f '{{.State.Running}}' "${CONTAINER}")" != "true" ]]; then
  log "启动容器 ${CONTAINER}"
  podman start "${CONTAINER}" >/dev/null
fi

prepare_orbbec_devices_on_host

podman exec -i \
  -e WS_CONTAINER="${WS_CONTAINER}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID}" \
  -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION}" \
  -e MAP_NAME="${MAP_NAME}" \
  -e START_RVIZ="${START_RVIZ}" \
  "${CONTAINER}" bash -s <<'REMOTE'
set -eo pipefail

WS="${WS_CONTAINER}"
cd "${WS}"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION}"
export ROS_LOCALHOST_ONLY=0

log() {
  printf '[fastlivo-depth/container] %s\n' "$*"
}

stop_pattern() {
  local pattern="$1"
  local pids=()
  mapfile -t pids < <(pgrep -f "${pattern}" || true)
  for pid in "${pids[@]}"; do
    [[ "${pid}" == "$$" || "${pid}" == "${BASHPID}" ]] && continue
    kill "${pid}" >/dev/null 2>&1 || true
  done
}

find_orbbec_color_video() {
  local video video_name sys_path cursor vid pid fallback
  fallback=""
  for video in /dev/video*; do
    [[ -e "${video}" ]] || continue
    video_name="$(basename "${video}")"
    sys_path="$(readlink -f "/sys/class/video4linux/${video_name}/device" 2>/dev/null || true)"
    cursor="${sys_path}"
    while [[ -n "${cursor}" && "${cursor}" != "/" ]]; do
      if [[ -f "${cursor}/idVendor" && -f "${cursor}/idProduct" ]]; then
        vid="$(cat "${cursor}/idVendor")"
        pid="$(cat "${cursor}/idProduct")"
        if [[ "${vid}" == "2bc5" && "${pid}" == "050f" ]]; then
          if [[ -z "${fallback}" ]]; then
            fallback="${video}"
          fi
          if command -v v4l2-ctl >/dev/null 2>&1; then
            if v4l2-ctl -d "${video}" --all 2>/dev/null | grep -q "Video Capture"; then
              printf '%s\n' "${video}"
              return 0
            fi
          else
            printf '%s\n' "${video}"
            return 0
          fi
        fi
        break
      fi
      cursor="$(dirname "${cursor}")"
    done
  done
  if [[ -n "${fallback}" ]]; then
    printf '%s\n' "${fallback}"
    return 0
  fi
  return 1
}

orbbec_depth_present() {
  for sys_path in /sys/bus/usb/devices/*; do
    [[ -f "${sys_path}/idVendor" && -f "${sys_path}/idProduct" ]] || continue
    [[ "$(cat "${sys_path}/idVendor")" == "2bc5" && "$(cat "${sys_path}/idProduct")" == "060f" ]] && return 0
  done
  return 1
}

log "停止上一轮相关节点"
stop_pattern 'rviz2.*project-fusion-visualization.rviz'
stop_pattern 'dense_rgb_accumulator.py'
stop_pattern 'mapping_runtime_pkg.*mapping.launch.py'
stop_pattern 'livox_custom_to_fastlivo_pcl.py'
stop_pattern 'depth_camera_pkg.*depth_camera_node'
stop_pattern 'v4l2_camera.*v4l2_camera_node'
stop_pattern 'openni2_camera.*camera_with_cloud_norgb.launch.py'
stop_pattern 'component_container.*camera'
stop_pattern 'livox_ros_driver2_node'
stop_pattern 'fastlivo_mapping'
stop_pattern 'fast_livo_bridge_node'
stop_pattern 'cloud_fusion_node'
stop_pattern 'system_manager_node'
stop_pattern 'static_transform_publisher'
sleep 1

chmod a+rw /dev/video* >/dev/null 2>&1 || true
chmod a+rw /dev/bus/usb/*/* >/dev/null 2>&1 || true

log "启动 FAST-LIVO body 到 Livox frame 的连接 TF"
nohup ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
  --frame-id aft_mapped \
  --child-frame-id livox_frame \
  --ros-args -r __node:=fastlivo_livox_body_tf \
  >/tmp/fastlivo_livox_body_tf.log 2>&1 &

log "启动当前 Livox 到相机安装外参 TF"
nohup ros2 run tf2_ros static_transform_publisher \
  --x 2.9104769590 \
  --y -0.2792037930 \
  --z -1.4126264348 \
  --roll -1.3620834083 \
  --pitch -1.5526648084 \
  --yaw -1.8527296444 \
  --frame-id livox_frame \
  --child-frame-id camera_link \
  --ros-args -r __node:=live_monitor_camera_mount_static_tf \
  >/tmp/live_monitor_camera_mount_static_tf.log 2>&1 &

COLOR_VIDEO="${COLOR_VIDEO:-}"
if [[ -z "${COLOR_VIDEO}" ]]; then
  COLOR_VIDEO="$(find_orbbec_color_video || true)"
fi
if [[ -z "${COLOR_VIDEO}" ]]; then
  COLOR_VIDEO="/dev/video2"
fi
log "启动彩色相机 ${COLOR_VIDEO}"
nohup ros2 run v4l2_camera v4l2_camera_node \
  --ros-args \
  -p video_device:="${COLOR_VIDEO}" \
  -p image_size:=[640,480] \
  -p pixel_format:=YUYV \
  -p output_encoding:=rgb8 \
  -p camera_frame_id:=camera_rgb_optical_frame \
  -p camera_info_url:=file://"${WS}"/data/calibration/astra_color_640x480.yaml \
  -r image_raw:=/camera/color/image_raw \
  -r camera_info:=/camera/color/camera_info \
  >/tmp/v4l2_camera_color.log 2>&1 &

mkdir -p /tmp/orbbec-openni2
if [[ -f /opt/orbbec-openni-sdk/sdk/libs/libOpenNI2.so ]]; then
  ln -sf /opt/orbbec-openni-sdk/sdk/libs/libOpenNI2.so /tmp/orbbec-openni2/libOpenNI2.so.0
  export LD_LIBRARY_PATH="/tmp/orbbec-openni2:/opt/orbbec-openni-sdk/sdk/libs:${LD_LIBRARY_PATH:-}"
fi

if orbbec_depth_present; then
  log "启动 OpenNI 深度图驱动"
  nohup ros2 launch openni2_camera camera_with_cloud_norgb.launch.py \
    namespace:=camera \
    >/tmp/openni2_camera.log 2>&1 &
else
  log "未检测到 2bc5:060f，跳过 OpenNI 深度图驱动"
fi

log "启动 depth_camera_node，把深度图和彩色图转换为 /depth_camera/points"
nohup ros2 run depth_camera_pkg depth_camera_node \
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
  -p tf_lookup_timeout_sec:=0.2 \
  >/tmp/depth_camera_node.log 2>&1 &

log "启动 Livox CustomMsg 到 FAST-LIVO PointCloud2 转接"
nohup python3 "${WS}/docs/run/livox_custom_to_fastlivo_pcl.py" \
  >/tmp/livox_custom_to_fastlivo_pcl.log 2>&1 &

log "启动 FAST-LIVO + 项目融合 + 稠密参数，并推送融合点云到 ${POINTCLOUD_WS_URL}"
nohup ros2 launch mapping_runtime_pkg mapping.launch.py \
  launch_livox:=true \
  launch_fastlivo:=true \
  launch_depth_camera:=false \
  launch_pointcloud_ws_sender:=true \
  pointcloud_ws_url:="${POINTCLOUD_WS_URL}" \
  pointcloud_ws_input_topic:=/fusion/cloud/fused \
  pointcloud_ws_max_rate_hz:=10.0 \
  fastlivo_use_rviz:=false \
  fastlivo_params_file:="${WS}/docs/run/fastlivo_mid360_livo.yaml" \
  fastlivo_camera_params_file:="${WS}/docs/run/fastlivo_astra_color.yaml" \
  bridge_params_file:="${WS}/docs/run/fastlivo_bridge_live.yaml" \
  fusion_params_file:="${WS}/docs/run/fusion_reconstruction_dense.yaml" \
  system_params_file:="${WS}/docs/run/system_reconstruction_dense.yaml" \
  >/tmp/mapping_fastlivo_dense.log 2>&1 &

log "等待 /mapping/start 服务"
for _ in $(seq 1 40); do
  if ros2 service list | grep -q '^/mapping/start$'; then
    break
  fi
  sleep 0.5
done

timeout 8 ros2 service call /system/reset std_srvs/srv/Trigger "{}" >/tmp/system_reset_call.log 2>&1 || true
timeout 8 ros2 service call /mapping/start robot_interfaces/srv/StartMapping "{map_name: ${MAP_NAME}}" \
  >/tmp/mapping_start_call.log 2>&1 || true

log "启动稠密 RGB-D 累积器，输入 /fusion/cloud/fused"
nohup python3 "${WS}/docs/run/dense_rgb_accumulator.py" \
  --input-topic /fusion/cloud/fused \
  --output-topic /model/cloud/accumulated_dense \
  --voxel-size 0.02 \
  --max-voxels 1200000 \
  --publish-period 1.0 \
  >/tmp/dense_rgb_accumulator.log 2>&1 &

if [[ "${START_RVIZ}" == "1" || "${START_RVIZ,,}" == "true" ]]; then
  log "启动 RViz"
  nohup rviz2 -d "${WS}/docs/run/project-fusion-visualization.rviz" \
    >/tmp/project_fusion_rviz.log 2>&1 &
fi

log "启动完成。主要日志：/tmp/openni2_camera.log /tmp/depth_camera_node.log /tmp/mapping_fastlivo_dense.log /tmp/dense_rgb_accumulator.log /tmp/project_fusion_rviz.log"
REMOTE

log "已触发容器内全链路启动。检查命令：podman exec -it ${CONTAINER} bash -lc 'source /opt/ros/humble/setup.bash; source ${WS_CONTAINER}/install/setup.bash; ros2 topic hz /model/cloud/accumulated_dense'"

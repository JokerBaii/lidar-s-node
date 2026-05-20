FROM osrf/ros:humble-desktop

ARG DEBIAN_FRONTEND=noninteractive
ARG LIVOX_SDK2_REPO=https://github.com/Livox-SDK/Livox-SDK2.git
ARG LIVOX_SDK2_REF=master
ARG WS_DIR=/workspace/multi_sensor_mapping_ws

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    bash-completion \
    build-essential \
    ca-certificates \
    cmake \
    git \
    iproute2 \
    iputils-ping \
    libapr1-dev \
    libaprutil1-dev \
    libboost-all-dev \
    libeigen3-dev \
    libfmt-dev \
    libomp-dev \
    libpcap-dev \
    libpcl-dev \
    pkg-config \
    python3-colcon-common-extensions \
    python3-dev \
    python3-pip \
    python3-rosdep \
    python3-vcstool \
    ros-humble-ament-cmake-auto \
    ros-humble-cv-bridge \
    ros-humble-geometry-msgs \
    ros-humble-image-transport \
    ros-humble-message-filters \
    ros-humble-nav-msgs \
    ros-humble-pcl-conversions \
    ros-humble-pcl-ros \
    ros-humble-rclcpp \
    ros-humble-rclcpp-action \
    ros-humble-rclcpp-components \
    ros-humble-rosidl-default-generators \
    ros-humble-rosidl-default-runtime \
    ros-humble-sensor-msgs \
    ros-humble-std-msgs \
    ros-humble-std-srvs \
    ros-humble-sophus \
    ros-humble-tf2 \
    ros-humble-tf2-geometry-msgs \
    ros-humble-tf2-ros \
    ros-humble-tf2-sensor-msgs \
    ros-humble-visualization-msgs \
  && rm -rf /var/lib/apt/lists/*

RUN git clone --depth 1 --branch "${LIVOX_SDK2_REF}" "${LIVOX_SDK2_REPO}" /tmp/Livox-SDK2 \
  && cmake -S /tmp/Livox-SDK2 -B /tmp/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release \
  && cmake --build /tmp/Livox-SDK2/build -j"$(nproc)" \
  && cmake --install /tmp/Livox-SDK2/build \
  && ldconfig \
  && rm -rf /tmp/Livox-SDK2

WORKDIR ${WS_DIR}
COPY . ${WS_DIR}

RUN find scripts container -type f -name "*.sh" -exec chmod +x {} \; \
  && ./scripts/compile/all.sh \
  && rm -rf build log .cache

ENV ROS_DOMAIN_ID=10
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV ROS_LOCALHOST_ONLY=0
ENV ROLE=shell
ENV LAUNCH_LIVOX=true
ENV LAUNCH_FASTLIVO=true
ENV LAUNCH_MODEL_BRIDGE=true
ENV FASTLIVO_PARAMS_FILE=
ENV FASTLIVO_CAMERA_PARAMS_FILE=
ENV FASTLIVO_USE_RVIZ=false

ENTRYPOINT ["/workspace/multi_sensor_mapping_ws/container/entrypoint.sh"]
CMD []

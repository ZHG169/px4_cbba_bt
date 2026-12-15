# syntax=docker/dockerfile:1
# ============================================================
#  cbba-robot / cbba-gcs：機載電腦與地面站
#  - Micro-XRCE-DDS-Agent（在 /tmp 編譯，裝完即刪原始碼）
#  - WITH_GUI=1 時額外安裝 RViz2（給 gcs 用）
#  px4_msgs 不在映像裡，放在 ros2_ws/src/px4_msgs，由 cbuild 編譯
# ============================================================
ARG BASE_IMAGE=cbba-base:jazzy
FROM ${BASE_IMAGE}

ARG XRCE_AGENT_VERSION=v2.4.3
ARG WITH_GUI=0

RUN set -eux; \
    git clone --branch "${XRCE_AGENT_VERSION}" --depth 1 \
        https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/xrce_agent; \
    cmake -S /tmp/xrce_agent -B /tmp/xrce_agent/build -DCMAKE_BUILD_TYPE=Release; \
    cmake --build /tmp/xrce_agent/build --parallel "$(nproc)"; \
    cmake --install /tmp/xrce_agent/build; \
    ldconfig; \
    rm -rf /tmp/xrce_agent; \
    command -v MicroXRCEAgent

# 無人機的備用 BT（uav_px4_bt：BehaviorTree.CPP v4）與 AprilTag 火情偵測（apriltag_fire_detector：apriltag C 函式庫）
RUN apt-get update \
 && apt-get install -y --no-install-recommends ros-jazzy-behaviortree-cpp ros-jazzy-apriltag \
 && rm -rf /var/lib/apt/lists/*

RUN if [ "${WITH_GUI}" = "1" ]; then \
        apt-get update \
     && apt-get install -y --no-install-recommends ros-jazzy-rviz2 \
     && rm -rf /var/lib/apt/lists/*; \
    fi

# 模擬裡跑伯宇的狗 BT（task_manager，2026-10-27）：GoTo 葉節點用 Nav2 的 NavigateToPose action，要 nav2_msgs（只有訊息，
# 不是 Nav2 本體；Nav2 由 docker/scripts/fake_nav_body.py 假裝）；任務檔用 yaml-cpp。放在最後一層，前面的層不用重建
# gdb：cbba_node 在 70% 掉包下 Segmentation fault（2026-10-27），itest --gdb 讓節點在 gdb 底下跑、當掉時印 backtrace
RUN apt-get update \
 && apt-get install -y --no-install-recommends ros-jazzy-nav2-msgs libyaml-cpp-dev gdb \
 && rm -rf /var/lib/apt/lists/*

# 狗的 Nav2 在狗自己的容器跑（2026-12-11，docs/sim_architecture_plan.md）：原本三套 Nav2 都在 sim 容器，和 Gazebo 等約 40 個
# DDS 程式擠在一起，程式開關時的 discovery 爆量把 Nav2 的接收緩衝區塞滿（docs/nav2_udp_drop_analysis.md）。
# 照實機：Nav2 在狗的電腦上；身體模擬（fake_nav_body.py，物理與感測器）照舊在 sim。套件和 sim.Dockerfile 一樣只裝要用的節點
# 2026-12-14：加 MPPI 控制器、Smac 規劃器（8F 室內照伯宇的 Nav2 設定，docker/dog/nav2_dog_params_8f.yaml；yard 照舊 RPP＋NavFn）
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-nav2-map-server ros-jazzy-nav2-planner ros-jazzy-nav2-navfn-planner \
      ros-jazzy-nav2-controller ros-jazzy-nav2-regulated-pure-pursuit-controller \
      ros-jazzy-nav2-behaviors ros-jazzy-nav2-bt-navigator ros-jazzy-nav2-lifecycle-manager \
      ros-jazzy-nav2-costmap-2d \
      ros-jazzy-nav2-mppi-controller ros-jazzy-nav2-smac-planner \
 && rm -rf /var/lib/apt/lists/*

# 無人機的相機橋接在機上（2026-12-11，docs/sim_architecture_plan.md 3.2）：Gazebo（sim）→ gz-transport（sim_gz_net）→
# uavK 容器的 ros_gz_bridge → /uavK/camera/*；影像只在機內走 DDS，跨容器的只有 Gazebo 的通道（docker/scripts/gz_camera_bridge.sh）。
# PIL、numpy：itest 的錄影（record_cameras.py）在各台 uav 容器錄自己的相機
RUN apt-get update \
 && apt-get install -y --no-install-recommends ros-jazzy-ros-gz-bridge python3-pil python3-numpy \
 && rm -rf /var/lib/apt/lists/*

#!/usr/bin/env bash
# ============================================================
#  [uav 容器] 這台無人機的下視相機：Gazebo → ROS 2（2026-12-11，docs/sim_architecture_plan.md 3.2）
#
#  照實機：相機在機上，影像只在機內走 DDS。Gazebo（sim 容器）的相機畫面經 gz-transport（sim_gz_net，TCP，不會因為
#  接收緩衝區滿而丟）送到這裡，這裡轉成 /uavN/camera/image_raw、camera_info 給 fire_detector_node。
#  原本是 sim 的 gz_bridge.sh 一次橋三台，影像用 DDS 從 sim 送到各台（每條約 29 MB/s，docs/nav2_udp_drop_analysis.md）。
#
#  影像的 QoS：BEST_EFFORT＋KEEP_LAST(1)（只要最新的一張；舊的、掉的不補）；camera_info 也是 KEEP_LAST(1)。
#  lazy：沒人訂就不向 Gazebo 要。
#
#  用法：gz_camera_bridge.sh [機號]          機號預設 UAV_ID；世界名稱 CBBA_WORLD（預設 yard）、機型 PX4_SIM_MODEL
#  要 GZ_IP、GZ_PARTITION（docker-compose 已經設好）；Gazebo 在 sim 開好、這台的機體生成之後才有畫面（之前會等）
# ============================================================
set -euo pipefail

N="${1:-${UAV_ID:?沒有機號（參數或 UAV_ID）}}"
WORLD="${CBBA_WORLD:-yard}"
MODEL="${PX4_SIM_MODEL:-gz_x500_mono_cam_down}"
MODEL="${MODEL#gz_}"
CONFIG="/tmp/cbba_gz_camera_${N}.yaml"
BASE="/world/${WORLD}/model/${MODEL}_${N}/link/camera_link/sensor/imager"
IMG="/uav${N}/camera/image_raw"

cat > "${CONFIG}" <<EOF
- ros_topic_name: "${IMG}"
  gz_topic_name: "${BASE}/image"
  ros_type_name: "sensor_msgs/msg/Image"
  gz_type_name: "gz.msgs.Image"
  direction: GZ_TO_ROS
  lazy: true
  publisher_queue: 1
- ros_topic_name: "/uav${N}/camera/camera_info"
  gz_topic_name: "${BASE}/camera_info"
  ros_type_name: "sensor_msgs/msg/CameraInfo"
  gz_type_name: "gz.msgs.CameraInfo"
  direction: GZ_TO_ROS
  lazy: true
  publisher_queue: 1
EOF
echo "[gz_camera_bridge] uav${N}：${BASE} → ${IMG}（BEST_EFFORT、KEEP_LAST 1；GZ_IP ${GZ_IP:-未設}、partition ${GZ_PARTITION:-未設}）"

# 節點名稱帶機號（cbba_uav.sh 結束時用它比對）；qos_overrides：ros_gz_bridge 的 publisher 支援用參數覆寫 QoS
exec ros2 run ros_gz_bridge parameter_bridge --ros-args -r __node:="uav${N}_camera_bridge" \
    -p config_file:="${CONFIG}" \
    -p "qos_overrides.${IMG}.publisher.reliability:=best_effort" \
    -p "qos_overrides.${IMG}.publisher.history:=keep_last" \
    -p "qos_overrides.${IMG}.publisher.depth:=1"

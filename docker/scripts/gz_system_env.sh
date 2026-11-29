# 用系統的 Gazebo（gz sim、gz service、gz model）時 source 這個檔（px4_sitl.sh、patrol_scenario.sh）。
#
# ROS 內附的 gz 函式庫（/opt/ros/jazzy/opt/gz_*_vendor）和系統的 Gazebo 版本可以不同：2026-11-29 重建 sim 映像後
# 系統 gz-transport 13.7.0、ROS 的 13.6.0。source ROS 之後 LD_LIBRARY_PATH 讓系統的 gz service 載到舊版
# （undefined symbol …ResolveServiceTypes）→ PX4 等不到世界、生成不了機體，任務標記也放不上去。
# 這裡把那些路徑從 LD_LIBRARY_PATH、PATH 拿掉，並把系統的 gz 設定放在最前面。ros_gz（gz_bridge.sh）不要 source：它要 ROS 的版本。
strip_gz_vendor() {
    local out="" p
    local IFS=:
    for p in $1; do
        case "${p}" in /opt/ros/*/opt/gz_*_vendor/*) continue ;; esac
        out="${out:+${out}:}${p}"
    done
    printf '%s' "${out}"
}
export LD_LIBRARY_PATH="$(strip_gz_vendor "${LD_LIBRARY_PATH:-}")"
export PATH="$(strip_gz_vendor "${PATH}")"
export GZ_CONFIG_PATH="/usr/share/gz${GZ_CONFIG_PATH:+:${GZ_CONFIG_PATH}}"

#!/usr/bin/env bash
# ============================================================
#  [sim 容器] Gazebo 的 real-time factor（2026-12-10，itest demo 的 L1 用）：每 5 s 讀一次 /world/<世界>/stats，
#  一行「牆上時間 real_time_factor」寫到標準輸出（itest 導到 out/<run>/gz_rtf.log）。itest 結束時用 pkill -f gz_rtf.sh 停掉。
#  用系統的 Gazebo（gz_system_env.sh：ROS 內附的 gz 函式庫版本不同時 gz topic 會壞）
#    gz_rtf.sh yard
# ============================================================
WORLD="${1:?用法：gz_rtf.sh <世界>}"
. "$(dirname "${BASH_SOURCE[0]}")/../scripts/gz_system_env.sh"
while true; do
    rtf=$(timeout 3 gz topic -e -n 1 -t "/world/${WORLD}/stats" 2>/dev/null | grep -m1 'real_time_factor' | awk '{print $2}')
    [ -n "${rtf}" ] && echo "$(date +%s.%N | cut -c1-14) ${rtf}"
    sleep 5
done

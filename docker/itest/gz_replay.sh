#!/usr/bin/env bash
# ============================================================
#  [主機] 錄影改成「先跑、事後重播錄」的可行性試驗（2026-12-13）
#
#  前提：那一輪 itest demo 加了 --gz-state-log（Gazebo 伺服器另外存狀態紀錄 out/<run>/gz_log），而且有錄即時的 gazebo.mp4
#        （不要 --no-record），才有東西比。itest 結束時已經關掉 Gazebo。
#  做的事：sim 容器裡用 gz sim --playback 重播那份紀錄（另一個 GZ_PARTITION，不和別的世界混），對俯瞰攝影機下
#          record_video → out/<run>/gazebo_replay.mp4；再和即時的 gazebo.mp4 比：長度、畫格數、同一時刻畫面的 PSNR
#          （找 0～20 s 內最對得上的時間差）。不看圖（ffmpeg 算數字）。
#  要回答的三件事：① 重播時俯瞰攝影機與 CameraVideoRecorder 能不能用；② 中途生成的東西（任務標記、火、禁區）有沒有在畫面裡
#                  （PSNR 高＝畫面一樣）；③ 時間軸對不對得上 label_gazebo.py 的標籤（長度、時間差）
#  用法：bash docker/itest/gz_replay.sh docker/itest/out/<run>   （WORLD 預設 yard）
# ============================================================
set -uo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
RUN="$(cd "${1:?用法：gz_replay.sh <run 目錄>}" && pwd)"
WORLD="${WORLD:-yard}"
REL="${RUN#"${REPO}/"}"
CRUN="/home/ncrl/CBBA_BT/${REL}"
OUT="${RUN}/gz_replay"; mkdir -p "${OUT}"
REPORT="${OUT}/report.txt"; : > "${REPORT}"
say() { echo "$*" | tee -a "${REPORT}"; }

[ -d "${RUN}/gz_log" ] || { say "FAIL 沒有 ${RUN}/gz_log（itest 要加 --gz-state-log）"; exit 1; }
say "狀態紀錄：$(du -sh "${RUN}/gz_log" | cut -f1)（$(ls "${RUN}/gz_log" | tr '\n' ' ')）"
LIVE="${RUN}/gazebo.mp4"
LIVE_DUR=0
if [ -f "${LIVE}" ]; then
    LIVE_DUR=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "${LIVE}" | cut -d. -f1)
    say "即時錄影 gazebo.mp4：${LIVE_DUR} s、$(ffprobe -v error -count_packets -select_streams v:0 -show_entries stream=nb_read_packets -of csv=p=0 "${LIVE}") 格"
else
    say "⚠ 沒有即時的 gazebo.mp4（那一輪 --no-record？），只試重播能不能錄"
fi
PLAY_SEC=$(( ${LIVE_DUR:-0} > 0 ? LIVE_DUR + 30 : ${PLAY_SEC:-600} ))

if docker exec cbba_sim pgrep -f "gz[ ]sim" > /dev/null; then
    say "FAIL sim 容器還有 Gazebo 在跑（itest 還沒結束？）"; exit 1
fi

T0=$(date +%s)
[ -n "${COMPARE_ONLY:-}" ] || docker exec cbba_sim bash -c "
    . /home/ncrl/CBBA_BT/docker/scripts/gz_system_env.sh
    export GZ_SIM_RESOURCE_PATH=/home/ncrl/CBBA_BT/docker/gz/models:/home/ncrl/CBBA_BT/docker/gz/worlds\${GZ_SIM_RESOURCE_PATH:+:\${GZ_SIM_RESOURCE_PATH}}
    set +u; . \${PX4_DIR}/build/px4_sitl_default/rootfs/gz_env.sh; set -u
    # 只要畫面的伺服器設定（PX4 的 server.config 有 Imu 等系統，重播重建無人機時 Imu 當掉）
    export GZ_SIM_SERVER_CONFIG_PATH=/home/ncrl/CBBA_BT/docker/itest/gz_replay_server.config
    export GZ_PARTITION=cbba_replay
    # 先暫停（不加 -r）：補掛錄影外掛、開始錄之後才放
    gz sim --verbose=2 -s --playback ${CRUN}/gz_log > ${CRUN}/gz_replay/server.log 2>&1 &
    GZ_PID=\$!
    stop_gz() { kill \$GZ_PID 2>/dev/null; sleep 2; kill -9 \$GZ_PID 2>/dev/null; }
    # 重播的世界名稱是 default、而且不載入紀錄裡的外掛（2026-12-13 第一次試：沒有 record_video 服務）
    # → 從 scene/info 找俯瞰攝影機的感測器（名稱 overview），用 entity/system/add 補掛 CameraVideoRecorder
    W=/world/default
    for i in \$(seq 1 60); do gz service -l 2>/dev/null | grep -qx \$W/scene/info && break; sleep 1; done
    sleep 3
    gz service -s \$W/scene/info --reqtype gz.msgs.Empty --reptype gz.msgs.Scene --timeout 5000 --req '' > ${CRUN}/gz_replay/scene.txt 2>&1
    SID=\$(awk '/name: \"overview\"/ {f=1; next} f && /id:/ {print \$2; exit}' ${CRUN}/gz_replay/scene.txt)
    echo \"俯瞰攝影機感測器 \${SID:-找不到}\"
    if [ -z \"\$SID\" ]; then echo 'NO_SENSOR'; stop_gz; exit 2; fi
    svc=/${WORLD}/overview/record_video
    gz service -s \$W/entity/system/add --reqtype gz.msgs.EntityPlugin_V --reptype gz.msgs.Boolean --timeout 5000 \
        --req \"entity {id: \$SID} plugins {name: 'gz::sim::systems::CameraVideoRecorder' filename: 'gz-sim-camera-video-recorder-system' innerxml: '<service>\$svc</service><use_sim_time>true</use_sim_time><fps>15</fps><bitrate>4000000</bitrate>'}\"
    for i in \$(seq 1 20); do gz service -l 2>/dev/null | grep -qx \"\$svc\" && break; sleep 1; done
    if ! gz service -l 2>/dev/null | grep -qx \"\$svc\"; then
        echo 'NO_SERVICE'; gz service -l > ${CRUN}/gz_replay/services.txt 2>&1; stop_gz; exit 2
    fi
    gz service -s \$svc --reqtype gz.msgs.VideoRecord --reptype gz.msgs.Boolean --timeout 5000 \
        --req 'start: true, format: \"mp4\", save_filename: \"${CRUN}/gazebo_replay.mp4\"'
    gz service -s \$W/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 5000 --req 'pause: false'
    sleep ${PLAY_SEC}
    gz service -s \$svc --reqtype gz.msgs.VideoRecord --reptype gz.msgs.Boolean --timeout 5000 --req 'stop: true'
    sleep 5
    stop_gz
" > "${OUT}/exec.log" 2>&1
RC=$?
[ -n "${COMPARE_ONLY:-}" ] || say "重播：$(( $(date +%s) - T0 )) s（重播 ${PLAY_SEC} s）"
if [ ${RC} -eq 2 ] || grep -q NO_SERVICE "${OUT}/exec.log"; then
    say "FAIL ① 重播時沒有俯瞰攝影機的 record_video 服務（服務清單在 ${OUT}/services.txt；伺服器 log ${OUT}/server.log）"
    exit 1
fi
REPLAY="${RUN}/gazebo_replay.mp4"
if [ ! -s "${REPLAY}" ]; then
    say "FAIL ① 有服務，但沒錄出 gazebo_replay.mp4（看 ${OUT}/exec.log、${OUT}/server.log）"; exit 1
fi
R_DUR=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "${REPLAY}" | cut -d. -f1)
say "PASS ① 重播錄影 gazebo_replay.mp4：${R_DUR} s、$(ffprobe -v error -count_packets -select_streams v:0 -show_entries stream=nb_read_packets -of csv=p=0 "${REPLAY}") 格"
[ -f "${LIVE}" ] || exit 0

# ② ③ 同一時刻的畫面：在即時錄影的 25 %、50 %、75 % 取一格，重播影片在 t+off（off 0～20 s）取一格，PSNR 最高的 off 當時間差
psnr() { ffmpeg -v info -i "$1" -i "$2" -lavfi "[0:v]scale=640:360[a];[1:v]scale=640:360[b];[a][b]psnr" -f null - 2>&1 |
         grep -oE 'average:[0-9.inf]+' | cut -d: -f2; }
frame() { ffmpeg -v error -y -ss "$2" -i "$1" -frames:v 1 "$3" 2>/dev/null; }
best_off=""; best=0
for off in $(seq 0 2 20); do
    t=$(( LIVE_DUR / 2 )); frame "${LIVE}" ${t} "${OUT}/l.png"; frame "${REPLAY}" $(( t + off )) "${OUT}/r.png" || continue
    p=$(psnr "${OUT}/l.png" "${OUT}/r.png"); [ -z "$p" ] && continue
    awk -v a="$p" -v b="$best" 'BEGIN{exit !(a > b || a == "inf")}' && { best="$p"; best_off=$off; }
done
say "③ 最對得上的時間差：重播比即時晚 ${best_off:-?} s（中間那格 PSNR ${best} dB）"
for pct in 25 50 75; do
    t=$(( LIVE_DUR * pct / 100 )); frame "${LIVE}" ${t} "${OUT}/live_${pct}.png"; frame "${REPLAY}" $(( t + ${best_off:-0} )) "${OUT}/replay_${pct}.png"
    say "② ${pct} %（即時 ${t} s）：PSNR $(psnr "${OUT}/live_${pct}.png" "${OUT}/replay_${pct}.png") dB（> 30 幾乎一樣、20～30 有差異、< 20 不一樣）"
done
# 基準：同一支即時影片相隔 20 s 的兩格（俯瞰畫面大部分是不動的背景，PSNR 本來就偏高；重播要明顯高於這個才算「一樣」）
for pct in 25 50 75; do
    t=$(( LIVE_DUR * pct / 100 )); frame "${LIVE}" $(( t + 20 )) "${OUT}/live_${pct}_b.png"
    say "   基準 ${pct} %：即時 ${t} s 對即時 $(( t + 20 )) s 的 PSNR $(psnr "${OUT}/live_${pct}.png" "${OUT}/live_${pct}_b.png") dB"
done
say "畫格在 ${OUT}/live_*.png、replay_*.png（要看時自己開）"

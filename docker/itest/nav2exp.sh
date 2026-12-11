#!/usr/bin/env bash
# ============================================================
#  [主機] Nav2「等不到 controller_server 接單」的實驗（2026-12-10～11）
#
#  sim 容器只開狗的 Nav2（nav2_up.sh）＋方塊身體（fake_nav_body.py --nav2，不放 Gazebo 替身），不開 PX4、Gazebo、CBBA；
#  nav2_stress.py 一直送導航目標、一半走到一半換掉（每隻狗一支，同時跑）。DDS 設定（MODES）各跑 DURATION 秒：
#    udp  現在的設定（/tmp/cbba_fastdds.xml：只用 UDP、關共享記憶體、只走容器的網卡）
#    shm  Fast DDS 的預設（共享記憶體＋UDP；只拿掉 FASTRTPS_DEFAULT_PROFILES_FILE）
#  DOGS：幾隻狗（namespace nx0、nx1…，起點照 yard 的三個充電樁；多隻時身體照 itest 發模擬光達 others_scan 給別隻）
#  ROS_DOMAIN_ID 87：不和 itest、使用者的節點混在一起。跑之前 sim 容器不要有 itest 在跑
#
#  2026-12-11 的結果：E1／E2（DOGS=1，udp、shm 各 600 s）都 0 次 → 單獨一套 Nav2 不會發生；E5 是 DOGS=3、udp
#    bash docker/itest/nav2exp.sh                         E5：三隻狗、udp、600 s（預設）
#    DOGS=1 MODES="udp shm" bash docker/itest/nav2exp.sh  E1／E2
#  輸出 docker/itest/out/nav2exp_<時間>/：<模式>_<ns>_nav2.log、_goals.csv、_stress.log、_body.log、summary.txt
# ============================================================
set -uo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
CREPO=/home/ncrl/CBBA_BT
DURATION="${DURATION:-600}"
MODES="${MODES:-udp}"
DOGS="${DOGS:-3}"
STARTS=("-35 7.5" "-35 -7.5" "-15 25")      # yard 的 DOCK_1～3
NSS=()
for i in $(seq 0 $((DOGS - 1))); do NSS+=("nx${i}"); done
STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="${REPO}/docker/itest/out/nav2exp_${STAMP}"
COUT="${CREPO}/docker/itest/out/nav2exp_${STAMP}"
mkdir -p "${OUT}/nav2"
SUMMARY="${OUT}/summary.txt"
say() { echo "$*" | tee -a "${SUMMARY}"; }

# 地圖、禁區遮罩、每隻狗的參數（和 itest demo --dog nav2 一樣的做法）
python3 "${REPO}/docker/scripts/gen_nav2_map.py" --world "${REPO}/docker/gz/worlds/yard_env.sdf.inc" \
    --zones "${REPO}/site-config/yard/zones.geojson" --out "${OUT}/nav2/map" > /dev/null || exit 1
python3 "${REPO}/ros2_ws/src/swarm_events/scripts/zones_to_keepout.py" "${REPO}/site-config/yard/zones.geojson" \
    --out "${OUT}/nav2/keepout" --like "${OUT}/nav2/map.yaml" --margin 0.1 > /dev/null || exit 1
for ns in "${NSS[@]}"; do
    sed -e "s|{ns}|${ns}|g" -e "s|{map}|${COUT}/nav2/map.yaml|g" -e "s|{keepout}|${COUT}/nav2/keepout.yaml|g" \
        -e "s|{speed}|3.0|g" "${REPO}/docker/dog/nav2_dog_params.yaml" > "${OUT}/nav2/nav2_${ns}.yaml"
done

ROS="source /opt/ros/jazzy/setup.bash && source ${CREPO}/ros2_ws/install/setup.bash && source ${CREPO}/dog_ws/install/setup.bash && export ROS_DOMAIN_ID=87"

stop_all() {
    # 樣式用 [.]、[_] 這種寫法：pkill -f 比對整行指令，不這樣寫時會先比對到執行它的 bash -c（那一行裡有同樣的字）、把自己殺掉，
    # 後面的清理都沒做（2026-12-11 第一次：留下 4 個身體）
    docker exec cbba_sim bash -c "pkill -f 'nav2_up[.]sh nx[0-9]* '; pkill -f 'nav2_dog[.]launch[.]py ns:=nx[0-9]*( |$)'; \
        pkill -f 'fake_nav_body[.]py --nav2 --ns nx[0-9]* '; pkill -f 'nav2_stress[.]py --ns nx[0-9]* '; sleep 3; \
        pkill -9 -f '[_]_ns:=/nx[0-9]*( |$)'; true" > /dev/null 2>&1
    left=$(docker exec cbba_sim bash -c "pgrep -af 'fake_nav_body[.]py --nav2 --ns nx|nav2_dog[.]launch[.]py ns:=nx|[_]_ns:=/nx'" | wc -l)
    [ "${left}" -gt 0 ] && say "    ⚠ 清理後還有 ${left} 個實驗的程式沒關掉"
}

say "=== Nav2 實驗：${DOGS} 隻狗（${NSS[*]}）、每種 ${DURATION} s、模式 ${MODES}"
for mode in ${MODES}; do
    stop_all
    DDS=""
    [ "${mode}" = shm ] && DDS="unset FASTRTPS_DEFAULT_PROFILES_FILE &&"
    for i in "${!NSS[@]}"; do
        ns="${NSS[$i]}"
        others=$(printf '%s\n' "${NSS[@]}" | grep -vx "${ns}" | paste -sd,)
        oth=""; [ -n "${others}" ] && oth="--others ${others}"
        docker exec -d cbba_sim bash -c "${ROS} && ${DDS} exec python3 ${CREPO}/docker/scripts/fake_nav_body.py --nav2 --ns ${ns} \
            --start ${STARTS[$i]} --speed 3 ${oth} > ${COUT}/${mode}_${ns}_body.log 2>&1"
        docker exec -d cbba_sim bash -c "${ROS} && ${DDS} exec bash ${CREPO}/docker/dog/nav2_up.sh ${ns} ${COUT}/nav2/nav2_${ns}.yaml \
            > ${COUT}/${mode}_${ns}_nav2.log 2>&1"
    done
    up=1
    for ns in "${NSS[@]}"; do
        ok=""
        for i in $(seq 1 120); do
            grep -q "Managed nodes are active" "${OUT}/${mode}_${ns}_nav2.log" 2>/dev/null && { ok=1; break; }
            sleep 2
        done
        [ -z "${ok}" ] && { say "--- ${mode}：${ns} 的 Nav2 沒起來（看 ${mode}_${ns}_nav2.log）"; up=""; }
    done
    [ -z "${up}" ] && { stop_all; continue; }
    # 每隻狗一支壓力測試，同時跑（種子不同）
    pids=()
    for i in "${!NSS[@]}"; do
        ns="${NSS[$i]}"
        docker exec cbba_sim bash -c "${ROS} && ${DDS} python3 ${CREPO}/docker/itest/nav2_stress.py --ns ${ns} --duration ${DURATION} \
            --seed $((7 + i)) --out ${COUT}/${mode}_${ns}_goals.csv" > "${OUT}/${mode}_${ns}_stress.log" 2>&1 &
        pids+=($!)
    done
    wait "${pids[@]}"
    stop_all
    total=0
    for ns in "${NSS[@]}"; do
        to=$(grep -c "Timed out while waiting for action server to acknowledge goal request" "${OUT}/${mode}_${ns}_nav2.log")
        total=$((total + to))
        say "--- ${mode} ${ns}：$(grep SUMMARY "${OUT}/${mode}_${ns}_stress.log" | sed 's/SUMMARY //')；bt_navigator 等不到接單 ${to} 次"
        grep -E "fail_code0" "${OUT}/${mode}_${ns}_stress.log" | head -3 | sed 's/^/      /' | tee -a "${SUMMARY}"
    done
    say "--- ${mode} 合計：等不到接單 ${total} 次"
done
say "=== 寫在 ${SUMMARY}"

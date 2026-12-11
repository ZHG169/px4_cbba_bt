#!/usr/bin/env bash
# ============================================================
#  [主機] 分層 A/B：UDP 丟包從哪一層開始、主要流量是誰（2026-12-11；docs/nav2_udp_drop_analysis.md 的下一步）
#
#  不改任何設定（DDS 緩衝區、QoS 都照現在），依序加上一層、每層量 LAYER_SEC 秒（累加，前一層不關）：
#    L1   三隻狗的 Nav2（各自的 dogK 容器，2026-12-11 起）＋方塊身體（sim），nav2_stress.py 在 dogK 直接對 Nav2 下目標
#         （代替狗 BT 的 GoTo；狗 BT 這裡不開）
#    L2   相機 publisher：Gazebo（yard、不開視窗）＋PX4 SITL ×3＋各 uav 容器的 XRCE agent＋相機橋接
#         （2026-12-11 起在各 uav 容器：gz_camera_bridge.sh；sim 的 gz_bridge.sh 只送 /clock；影像 lazy：沒人訂就不送）
#    L3   影像辨識 subscriber：各 uav 容器的 fire_detector_node＋image_probe.py（量 Hz、頻寬、延遲）
#    L4   event_manager＋閘道（cbba_gcs）＋固定監視器模擬 fixed_camera.py＋各台的 cbba_node（participate always）＋注入 6 個任務
#    L4R  加上 itest 錄影時的影像訂閱（record_cameras.py；2026-12-11 起在各台 uav 容器錄自己的相機）
#  之後（ABL=1）在全開的狀態逐一停掉一個來源、各量 ABL_SEC 秒（量完再開回來）：
#    A0 全開（對照）、A1 固定監視器、A2～A4 uavK 的影像訂閱（fire_detector＋探針）、A5 錄影訂閱、A6～A8 dogK（Nav2＋身體＋壓測）
#  「完整系統」是 itest demo（test.sh 的 full），它的 L1 也會記各容器的 RcvbufErrors 增量與丟包的程式。
#
#  每個時段記：各容器 RcvbufErrors 增量（udp_sampler.py：/proc/net/snmp、網卡流量、每個 socket 的丟包）、影像 topic 的 Hz／頻寬／
#  延遲（image_probe.py）、Nav2 接單延遲（nav2_stress.py 的 ack_s）、bt_navigator 等不到 controller_server 接單的次數、
#  CBBA 降級的 log（鄰居不參與、持有者失聯、同機號衝突、時鐘偏差）。最後 layer_report.py 寫 report.md。
#
#  注意：模擬裡固定監視器（fixed_camera.py）和狗（fake_nav_body.py --persons）都**沒有影像**，只直接發 Detection；
#  真的影像只有三台無人機的下視相機（Gazebo → sim 的 gz_bridge → uavK 容器）與錄影。A1、A6～A8 照樣停，用來確認。
#
#  用法（sim、uav、dog、gcs 容器要開著、沒有 itest 在跑）：
#    bash docker/itest/layer_ab.sh                         全部（約 5×600＋9×300 s ≈ 95 分鐘）
#    LAYER_SEC=300 ABL_SEC=120 bash docker/itest/layer_ab.sh   縮短
#    ABL=0 bash docker/itest/layer_ab.sh                   只跑分層
#    KILL_EXISTING=1 …                                     容器裡有殘留的節點時先關掉
#  輸出 docker/itest/out/layers_<時間>/：report.md（看這個）、windows.csv、udp/、各程式的 log
# ============================================================
set -uo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
CREPO=/home/ncrl/CBBA_BT
LAYER_SEC="${LAYER_SEC:-600}"
ABL_SEC="${ABL_SEC:-300}"
ABL="${ABL:-1}"
PROBE="${PROBE:-1}"
STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="${REPO}/docker/itest/out/layers_${STAMP}"
COUT="${CREPO}/docker/itest/out/layers_${STAMP}"
mkdir -p "${OUT}/nav2" "${OUT}/udp" "${OUT}/cameras"
WIN="${OUT}/windows.csv"
echo "name,t0,t1" > "${WIN}"
say() { echo "[layer_ab $(date +%H:%M:%S)] $*" | tee -a "${OUT}/progress.log"; }

DOGS=(v60 v60_1 v60_2)
DOG_C=(cbba_dog1 cbba_dog2 cbba_dog3)
DOG_ID=(50 51 52)
DOG_XY=("-35 7.5" "-35 -7.5" "-15 25")      # yard 的 DOCK_1～3（config.json worlds.yard.dog_start）
UAVS=(1 2 3)
UAV_XY=("-41.5 -31.3" "-38.5 -31.3" "-40 -28.7") # 出生原點 (-40, -30)＋spawn_offsets（停機位）
SPAWN_ENV=(-e UAV_SPAWN_ORIGIN=-40,-30 -e UAV_SPAWN_SPACING=5 -e "UAV_SPAWN_OFFSETS=-1.5,-1.3;1.5,-1.3;0,1.3" -e SIM_BAT_DRAIN=1800)
PRE="source /opt/ros/jazzy/setup.bash; source ${CREPO}/ros2_ws/install/setup.bash; export PATH=${CREPO}/docker/scripts:\$PATH; "
DOGPRE="source ${CREPO}/dog_ws/install/setup.bash; "

# cx <容器> <log 檔名> <指令> [docker exec 的 -e…]：用 ncrl 在背景跑（和 itest 一樣 source ROS）
cx() {
    local c=$1 log=$2 cmd=$3; shift 3
    docker exec -d -u ncrl "$@" "$c" bash -c "${PRE}{ ${cmd} ; } >> ${COUT}/${log} 2>&1"
}
# cr <容器> <指令>：前景跑、回傳輸出
cr() { docker exec -u ncrl "$1" bash -c "${PRE}$2"; }
# kill_hard <容器> <樣式>：TERM，5 s 後還在就 KILL（樣式用 [.] 之類，避免比對到 bash -c 自己）
kill_hard() {
    docker exec -u root "$1" pkill -f "$2" >/dev/null 2>&1
    for _ in $(seq 1 10); do
        docker exec -u root "$1" pgrep -f "$2" >/dev/null 2>&1 || return 0
        sleep 0.5
    done
    docker exec -u root "$1" pkill -9 -f "$2" >/dev/null 2>&1
}

# ---------- 事前檢查：容器裡不能有 itest、使用者的節點 ----------
BUSY=(
    "cbba_sim|bin/px4 -i|gz[ ]sim|parameter_bridge|nav2_dog[.]launch|fake_nav_body[.]py|record_cameras[.]py|nav2_up[.]sh"
)
for k in 0 1 2; do BUSY+=("cbba_uav$((k + 1))|cbba_node|fire_detector|MicroXRCEAgent|uav_adapter|image_probe[.]py|camera_bridge"); done
for c in "${DOG_C[@]}"; do BUSY+=("${c}|cbba_node|task_manager_node|dog_adapter[.]py|nav2_up[.]sh|nav2_dog[.]launch|nav2_stress[.]py"); done
BUSY+=("cbba_gcs|gcs_cbba_node|event_manager|fixed_camera[.]py")
busy=0
for b in "${BUSY[@]}"; do
    c="${b%%|*}"; pat="${b#*|}"
    if ! docker ps --format '{{.Names}}' | grep -qx "${c}"; then say "容器 ${c} 沒開"; exit 2; fi
    left=$(docker exec -u root "${c}" pgrep -af "${pat}" 2>/dev/null | grep -v pgrep)
    if [ -n "${left}" ]; then
        if [ "${KILL_EXISTING:-0}" = 1 ]; then
            kill_hard "${c}" "${pat}"
        else
            say "${c} 有在跑的程式（KILL_EXISTING=1 會先關掉）："; echo "${left}" | sed 's/^/    /'; busy=1
        fi
    fi
done
[ "${busy}" = 1 ] && exit 2

stop_all() {
    say "全部關掉"
    for c in cbba_uav1 cbba_uav2 cbba_uav3; do
        kill_hard "${c}" "image_probe[.]py|__node:=uav[0-9]_fire_detector|__node:=uav[0-9]_cbba_node|MicroXRCEAgent|xrce_agent[.]sh|gz_camera_bridge[.]sh|__node:=uav[0-9]_camera_bridge|record_cameras[.]py"
    done
    for c in "${DOG_C[@]}"; do
        kill_hard "${c}" "__node:=v60[a-z0-9_]*_cbba_node|nav2_up[.]sh|nav2_stress[.]py"
        kill_hard "${c}" "nav2_dog[.]launch[.]py|lib/nav2_"
    done
    kill_hard cbba_gcs "__node:=gcs_cbba_node|__node:=gcs_event_manager|fixed_camera[.]py"
    kill_hard cbba_sim "nav2_up[.]sh|nav2_stress[.]py|record_cameras[.]py"
    kill_hard cbba_sim "nav2_dog[.]launch[.]py|fake_nav_body[.]py|lib/nav2_"
    kill_hard cbba_sim "bin/px4 -i|gz[ ]sim|parameter_bridge|tail -f /dev/null|gz_bridge[.]sh"
    [ -n "${SAMPLER:-}" ] && kill "${SAMPLER}" 2>/dev/null && wait "${SAMPLER}" 2>/dev/null
}
trap 'stop_all; exit 130' INT TERM

# ---------- 取樣（整個實驗一直跑） ----------
python3 "${REPO}/docker/itest/udp_sampler.py" record "${OUT}/udp" --interval 5 --sock-every 2 > "${OUT}/udp_sampler.log" 2>&1 &
SAMPLER=$!

# ---------- 現場：固定監視器看得到的一個人、空的火／需求（fixed_camera.py、身體的 --persons 讀這份） ----------
python3 - "${REPO}" "${OUT}" <<'EOF'
import json, sys
repo, out = sys.argv[1], sys.argv[2]
cfg = json.load(open(f"{repo}/docker/itest/config.json"))
cams = cfg["worlds"]["yard"]["demo"]["fixed_cameras"]
json.dump(cams, open(f"{out}/cameras.json", "w"))
# 人站在 cam_n（-10, 22，朝南）前方 7 m：固定監視器每 0.5 s 發一筆 person 偵測（L4 起 event_manager 有輸入）
json.dump({"fires": [], "persons": [{"name": "P1", "x": -10.0, "y": 15.0, "track": 1}], "requests": [], "alarms": []},
          open(f"{out}/world_now.json", "w"))
EOF

# ---------- 時段 ----------
ACTIVE=(0 1 2)     # 要壓測的狗（索引）
window() {         # window <名稱> <秒數>
    local name=$1 sec=$2 pids=() i ns   # i 要 local：呼叫端的迴圈也用 i（2026-12-11 第一輪：逐一停掉時重開錯了對象）
    say "時段 ${name}：${sec} s"
    local t0; t0=$(date +%s.%N)
    for i in "${ACTIVE[@]}"; do
        ns="${DOGS[$i]}"
        docker exec -u ncrl "${DOG_C[$i]}" bash -c "${PRE}${DOGPRE}python3 ${CREPO}/docker/itest/nav2_stress.py --ns ${ns} \
            --duration ${sec} --seed $((7 + i)) --out ${COUT}/goals_${name}_${ns}.csv" > "${OUT}/stress_${name}_${ns}.log" 2>&1 &
        pids+=($!)
    done
    sleep "${sec}"
    wait "${pids[@]}" 2>/dev/null
    echo "${name},${t0},$(date +%s.%N)" >> "${WIN}"
}

# ---------- 啟動／停止各部分 ----------
start_dog() {      # start_dog <索引>
    local i=$1 ns=${DOGS[$1]} others
    others=$(printf '%s\n' "${DOGS[@]}" | grep -vx "${ns}" | paste -sd,)
    cx cbba_sim "body_${ns}.log" "${DOGPRE}exec python3 ${CREPO}/docker/scripts/fake_nav_body.py --nav2 --ns ${ns} \
        --start ${DOG_XY[$i]} --speed 1.5 --others ${others} --persons ${COUT}/world_now.json"
    cx "${DOG_C[$i]}" "nav2_${ns}.log" "${DOGPRE}exec bash ${CREPO}/docker/dog/nav2_up.sh ${ns} ${COUT}/nav2/nav2_${ns}.yaml"
}
wait_dog() {
    local ns=${DOGS[$1]}
    for _ in $(seq 1 120); do
        grep -q "Managed nodes are active" "${OUT}/nav2_${ns}.log" 2>/dev/null && return 0
        sleep 2
    done
    say "⚠ ${ns} 的 Nav2 240 s 沒起來（看 nav2_${ns}.log）"; return 1
}
stop_dog() {
    local ns=${DOGS[$1]}
    local c=${DOG_C[$1]}
    kill_hard "${c}" "nav2_up[.]sh ${ns} "
    kill_hard "${c}" "nav2_dog[.]launch[.]py ns:=${ns}( |$)"
    docker exec -u root "${c}" pkill -9 -f "[_]_ns:=/${ns}( |$)" >/dev/null 2>&1
    kill_hard cbba_sim "fake_nav_body[.]py --nav2 --ns ${ns} "
    # 之後重開時 wait_dog 要看新的「active」：舊的 log 改名
    mv "${OUT}/nav2_${ns}.log" "${OUT}/nav2_${ns}_$(date +%H%M%S).log" 2>/dev/null
}
start_uav_sub() {  # start_uav_sub <索引>：fire_detector＋探針
    local k=$(( $1 + 1 ))
    cx "cbba_uav${k}" "detector_uav${k}.log" "exec ros2 run apriltag_fire_detector fire_detector_node --ros-args \
        -r __node:=uav${k}_fire_detector -p agent_id:=${k} -p spawn_enu:=[$(echo "${UAV_XY[$1]}" | tr ' ' ','),0.0]"
    if [ "${PROBE}" = 1 ]; then
        cx "cbba_uav${k}" "probe_uav${k}.log" "exec python3 ${CREPO}/docker/itest/image_probe.py --ns uav${k} \
            --out ${COUT}/probe_uav${k}_$(date +%H%M%S).csv"
    fi
}
stop_uav_sub() {
    local k=$(( $1 + 1 ))
    kill_hard "cbba_uav${k}" "__node:=uav${k}_fire_detector|image_probe[.]py"
}
start_record() {
    for k in "${UAVS[@]}"; do      # 2026-12-11 起各台在自己的 uav 容器錄
        cx "cbba_uav${k}" "record_cameras_uav${k}.log" "exec python3 ${CREPO}/docker/itest/record_cameras.py ${COUT} --ids ${k}"
    done
}
start_fixed_cam() {
    cx cbba_gcs fixed_camera.log "exec python3 ${CREPO}/docker/itest/fixed_camera.py --hz 2.0 --world ${COUT}/world_now.json \
        --cameras '$(cat "${OUT}/cameras.json")'"
}

# ================= L1：三隻狗的 Nav2 =================
python3 "${REPO}/docker/scripts/gen_nav2_map.py" --world "${REPO}/docker/gz/worlds/yard_env.sdf.inc" \
    --zones "${REPO}/site-config/yard/zones.geojson" --out "${OUT}/nav2/map" > /dev/null || exit 1
python3 "${REPO}/ros2_ws/src/swarm_events/scripts/zones_to_keepout.py" "${REPO}/site-config/yard/zones.geojson" \
    --out "${OUT}/nav2/keepout" --like "${OUT}/nav2/map.yaml" --margin 0.1 > /dev/null || exit 1
for ns in "${DOGS[@]}"; do
    sed -e "s|{ns}|${ns}|g" -e "s|{map}|${COUT}/nav2/map.yaml|g" -e "s|{keepout}|${COUT}/nav2/keepout.yaml|g" \
        -e "s|{speed}|1.5|g" "${REPO}/docker/dog/nav2_dog_params.yaml" > "${OUT}/nav2/nav2_${ns}.yaml"
done
say "L1：三隻狗的 Nav2＋身體"
for i in 0 1 2; do start_dog "$i"; done
for i in 0 1 2; do wait_dog "$i" || { stop_all; exit 1; }; done
sleep 10
window L1 "${LAYER_SEC}"

# ================= L2：相機 publisher（Gazebo＋PX4＋gz_bridge） =================
say "L2：Gazebo（yard）＋PX4 ×3＋XRCE agent＋gz_bridge"
for k in "${UAVS[@]}"; do cx "cbba_uav${k}" "xrce_uav${k}.log" "exec xrce_agent.sh"; done
cx cbba_sim px4_1.log "tail -f /dev/null | px4_sitl.sh 1" "${SPAWN_ENV[@]}" -e HEADLESS=1 -e CBBA_WORLD=yard
ok=""
for _ in $(seq 1 90); do
    cr cbba_sim "gz topic -l 2>/dev/null | grep -q '^/world/yard/clock'" && { ok=1; break; }
    sleep 2
done
[ -z "${ok}" ] && { say "⚠ Gazebo 180 s 沒起來（看 px4_1.log）"; stop_all; exit 1; }
sleep 3
for k in 2 3; do cx cbba_sim "px4_${k}.log" "tail -f /dev/null | px4_sitl.sh ${k}" "${SPAWN_ENV[@]}" -e HEADLESS=1; sleep 2; done
sleep 20
cx cbba_sim gz_bridge.log "exec gz_bridge.sh"         # 只送 /clock（2026-12-11 起）
for k in "${UAVS[@]}"; do cx "cbba_uav${k}" "camera_bridge_uav${k}.log" "exec gz_camera_bridge.sh ${k}" -e CBBA_WORLD=yard; done
sleep 20
window L2 "${LAYER_SEC}"

# ================= L3：影像辨識 subscriber =================
say "L3：fire_detector＋探針（各 uav 容器）"
for i in 0 1 2; do start_uav_sub "$i"; done
sleep 15
window L3 "${LAYER_SEC}"

# ================= L4：event_manager＋閘道＋CBBA =================
say "L4：閘道、event_manager、固定監視器、各台 cbba_node"
GW_STATE="/tmp/layer_ab_${STAMP}"
cx cbba_gcs gateway.log "mkdir -p ${GW_STATE}/gw; exec ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/gcs -r __node:=gcs_cbba_node \
    --params-file \$(ros2 pkg prefix swarm_cbba)/share/swarm_cbba/config/cbba_gateway.yaml -p state_dir:=${GW_STATE}/gw \
    -p registry_dir:=${CREPO}/registry -p site_dir:=${CREPO}/site-config/yard"
cx cbba_gcs events.log "mkdir -p ${GW_STATE}/ev; exec ros2 run swarm_events event_manager --ros-args -r __ns:=/gcs \
    -r __node:=gcs_event_manager -p registry_dir:=${CREPO}/registry -p site_dir:=${CREPO}/site-config/yard \
    -p state_dir:=${GW_STATE}/ev -p on_hours_start:=0 -p on_hours_end:=0"
start_fixed_cam
for i in 0 1 2; do
    k=$((i + 1)); read -r x y <<< "${UAV_XY[$i]}"
    cx "cbba_uav${k}" "cbba_uav${k}.log" "exec ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/uav${k} -r __node:=uav${k}_cbba_node \
        -p agent_id:=${k} -p agent_type:=UAV -p cruise_speed:=5.0 -p participate:=always -p initial_position:=[${x},${y},8.0]"
    read -r x y <<< "${DOG_XY[$i]}"
    cx "${DOG_C[$i]}" "cbba_${DOGS[$i]}.log" "exec ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/${DOGS[$i]} \
        -r __node:=${DOGS[$i]}_cbba_node --params-file \$(ros2 pkg prefix swarm_cbba)/share/swarm_cbba/config/cbba_v60.yaml \
        -p agent_id:=${DOG_ID[$i]} -p participate:=always -p initial_position:=[${x},${y},0.0]"
done
ok=""
for _ in $(seq 1 60); do
    cr cbba_gcs "ros2 service list 2>/dev/null | grep -q '^/gcs/inject_task$'" && { ok=1; break; }
    sleep 2
done
[ -z "${ok}" ] && say "⚠ 閘道 120 s 沒有 /gcs/inject_task（看 gateway.log）"
# 3 個空中、3 個地面任務（沒有 BT：得標後一直持有，CBBA 照常同步）
n=0
for spec in "1 [mobility_air,rgb_camera] 10 -10" "1 [mobility_air,rgb_camera] -20 10" "1 [mobility_air,rgb_camera] 20 20" \
            "2 [mobility_ground,rgb_camera] -10 0" "2 [mobility_ground,rgb_camera] 10 -5" "2 [mobility_ground,rgb_camera] 0 20"; do
    read -r plat caps x y <<< "${spec}"; n=$((n + 1))
    req="{incident_id: 'layer_ab_${n}', revision: 1, platform: ${plat}, required_capabilities: ${caps}, priority: 2, \
position: {x: ${x}.0, y: ${y}.0, z: 0.0}, value: 100.0, service_time_s: 15.0, \
spec: '{\"steps\":[{\"action\":\"go_to\",\"location\":{\"x\":${x}.0,\"y\":${y}.0}}]}'}"
    # YAML 用環境變數傳進容器（不用再包一層引號）
    docker exec -u ncrl -e "REQ=${req}" cbba_gcs bash -c "${PRE}ros2 service call /gcs/inject_task swarm_interfaces/srv/InjectTask \"\$REQ\"" \
        >> "${OUT}/inject.log" 2>&1
done
say "注入：$(grep -c 'accepted=True' "${OUT}/inject.log") / 6 個任務被接受（inject.log）"
sleep 15
window L4 "${LAYER_SEC}"

# ================= L4R：加上錄影的影像訂閱 =================
say "L4R：record_cameras.py（各台 uav 容器錄自己的相機）"
start_record
sleep 10
window L4R "${LAYER_SEC}"

# ================= 逐一停掉 =================
if [ "${ABL}" = 1 ]; then
    window A0_all "${ABL_SEC}"
    say "A1：停固定監視器"
    kill_hard cbba_gcs "fixed_camera[.]py"; sleep 5
    window A1_no_fixed_camera "${ABL_SEC}"
    start_fixed_cam
    for i in 0 1 2; do
        k=$((i + 1))
        say "A$((k + 1))：停 uav${k} 的影像訂閱"
        stop_uav_sub "$i"; sleep 5
        window "A$((k + 1))_no_uav${k}_image" "${ABL_SEC}"
        start_uav_sub "$i"; sleep 10
    done
    say "A5：停錄影訂閱"
    kill_hard cbba_sim "record_cameras[.]py"
    for k in "${UAVS[@]}"; do kill_hard "cbba_uav${k}" "record_cameras[.]py"; done; sleep 5
    window A5_no_record "${ABL_SEC}"
    start_record; sleep 5
    for i in 0 1 2; do
        say "A$((i + 6))：停 ${DOGS[$i]}（Nav2＋身體＋壓測）"
        stop_dog "$i"; sleep 5
        ACTIVE=(); for j in 0 1 2; do [ "$j" != "$i" ] && ACTIVE+=("$j"); done
        window "A$((i + 6))_no_${DOGS[$i]}" "${ABL_SEC}"
        ACTIVE=(0 1 2)
        start_dog "$i"; wait_dog "$i"; sleep 10
    done
fi

stop_all
trap - INT TERM
python3 "${REPO}/docker/itest/layer_report.py" "${OUT}" | tee "${OUT}/report_stdout.txt" | tail -40
say "報告：${OUT}/report.md"

#!/usr/bin/env bash
# ============================================================
#  無人機 BT 改走 uav_adapter 的 SITL 測試（2026-11-26，docs/uav_adapter_plan.md 第 3 節；S1～S8 一次跑完）
#
#  前置（照順序）：
#    uav1 容器：CBBA_WORLD=fire_site CBBA_SPEED=2.0 cbba_uav.sh            （預設 EXECUTOR=task_manager：adapter＋BT＋火警偵測＋bridge＋cbba_node）
#    sim 容器 ：CBBA_WORLD=fire_site px4_sitl.sh 1、gz_bridge.sh（火的 tag 101 在 (14, −6)；2026-12-11 起相機由 cbba_uav.sh
#               的 gz_camera_bridge.sh 在 uav 容器橋，要給 CBBA_WORLD；gz_bridge.sh 只送 /clock）
#  然後在 uav1 容器另一個 terminal 執行這支（gcs 看不到 uav1 的 ROS 話題，所以閘道也起在 uav1 容器：CBBA 的 UDP 照樣走 mesh）：
#    bash ~/CBBA_BT/ros2_ws/src/uav_px4_bt/test/uav_bt_sitl.sh
#  gcs 容器裡已經有閘道（機號 200）在跑時先停掉（程序鎖會擋）。
#
#  S1 go_to → inspect 火點：依序執行、task_progress（EN_ROUTE、ARRIVED、EXECUTING、has_observation）、Detection、成功
#  S2 舊型任務（spec 空）→ E_PRECONDITION
#  S3 執行中取消 → 不回報
#  S4 執行中改版（revision 2 換位置）→ 從手上那一步照新的做，只回報一次成功
#  S5 return_to_dock → 落地，平台 LANDED、bt_mode 仍是 AUTO
#  S6 地上收到 go_to → 自動起飛、成功
#  S7 人工指派 → 手上的任務 PREEMPTED_BY_MANUAL、bt_mode MANUAL → 做完回 AUTO、任務重新派回
#  S8 急停 → 任務 EMERGENCY 交還、bt_mode ESTOP、留在空中 → 解除回 AUTO
#  紀錄：/tmp/uav_bt_sitl/<時間>/（話題的 echo、閘道的 log）
# ============================================================
set -u
NS=uav1
TS=$(date +%Y%m%d_%H%M%S)
L=/tmp/uav_bt_sitl/$TS
mkdir -p "$L"
STATE=${HOME}/.cbba_uav_bt_sitl_state   # 閘道的世代檔：不清掉，每次 + 1，task_id 才不會和上一次撞
mkdir -p "$STATE"
CFG=$(ros2 pkg prefix swarm_cbba)/share/swarm_cbba/config
export PYTHONUNBUFFERED=1
PASS=0; FAIL=0
ok()  { echo "PASS  $1"; PASS=$((PASS+1)); }
bad() { echo "FAIL  $1"; FAIL=$((FAIL+1)); }
PIDS=()
cleanup() {
  pkill -f "__node:=uavbt_gcs( |$)" 2>/dev/null
  kill "${PIDS[@]}" 2>/dev/null
  wait 2>/dev/null
  echo "PASS $PASS／FAIL $FAIL；紀錄在 $L"
}
trap cleanup EXIT

# ---------- 話題紀錄 ----------
echo_topic() {  # echo_topic 話題 檔名
  ros2 topic echo --full-length "$1" > "$L/$2" 2>&1 &
  PIDS+=($!)
}
echo_topic /$NS/task_result result.txt
echo_topic /$NS/task_progress progress.txt
echo_topic /$NS/current_task current.txt
echo_topic /$NS/bt_mode mode.txt
echo_topic /$NS/platform_state platform.txt
echo_topic /$NS/detection detection.txt

# 讀 echo 的紀錄（--- 分隔的 YAML）：rec 檔名 → 每筆一行 JSON
rec() {
  python3 - "$L/$1" <<'EOF'
import json, sys, yaml
try:
    text = open(sys.argv[1]).read()
except OSError:
    sys.exit(0)
for part in text.split("\n---"):
    try:
        d = yaml.safe_load(part)
    except yaml.YAMLError:
        continue
    if isinstance(d, dict):
        print(json.dumps(d, default=str))
EOF
}
# results ID → 這個任務的 task_result（每筆一行：success failure_code detail）
results() { rec result.txt | python3 -c "
import json, sys
for l in sys.stdin:
    d = json.loads(l)
    if int(d.get('task_id', 0)) == $1:
        print(d.get('success'), d.get('failure_code', ''), d.get('detail', ''))"; }
# progress ID → 這個任務的進度（每筆一行：phase revision milestones）
progress() { rec progress.txt | python3 -c "
import json, sys
for l in sys.stdin:
    d = json.loads(l)
    if int(d.get('task_id', 0)) == $1:
        print(d.get('phase'), d.get('revision'), ','.join(d.get('milestones') or []))"; }
mode_now() { rec mode.txt | tail -1 | python3 -c "import json,sys; l=sys.stdin.read(); print(json.loads(l)['data'] if l else '')"; }
modes_seen() { rec mode.txt | python3 -c "import json,sys; print(' '.join(str(json.loads(l)['data']) for l in sys.stdin))"; }
plat_now() { rec platform.txt | tail -1 | python3 -c "
import json, sys
l = sys.stdin.read()
print(json.loads(json.loads(l)['data'])['state'] if l else '')"; }
dispatched() { rec current.txt | python3 -c "
import json, sys
print(sum(1 for l in sys.stdin if int(json.loads(l).get('task_id', 0)) == $1))"; }

# wait_for 秒 指令…：等到指令成功
wait_for() { local n=$(( $1 * 2 )); shift; for ((i = 0; i < n; i++)); do "$@" && return 0; sleep 0.5; done; "$@"; }
has_result() { [ -n "$(results "$1")" ]; }
has_phase() { progress "$1" | awk -v p="$2" '$1 == p {f = 1} END {exit !f}'; }
mode_is() { [ "$(mode_now)" = "$1" ]; }
plat_is() { [ "$(plat_now)" = "$1" ]; }
dispatched_twice() { [ "$(dispatched "$1")" -ge 2 ]; }

# ---------- 閘道 ----------
ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/gcs -r __node:=uavbt_gcs \
  --params-file "$CFG/cbba_gateway.yaml" -p state_dir:="$STATE" > "$L/gateway.log" 2>&1 &
PIDS+=($!)
if ! wait_for 20 bash -c "ros2 service list 2>/dev/null | grep -q '^/gcs/inject_task$'"; then
  echo "閘道起不來，看 $L/gateway.log（gcs 容器是不是已經有閘道？）"; exit 1
fi
echo "閘道起來了；等 uav1 起飛（platform_state AIRBORNE）"
if ! wait_for 90 plat_is AIRBORNE; then
  echo "uav1 沒有起飛（platform_state：$(plat_now)）：cbba_uav.sh、px4_sitl.sh 有在跑嗎？"; exit 1
fi
sleep 3

# inject 名稱 revision x y spec → 印 task_id（incident 加時間，重跑不會撞到上一次的冪等鍵）
inject() {
  ros2 service call /gcs/inject_task swarm_interfaces/srv/InjectTask \
    "{incident_id: '${TS}_$1', revision: $2, platform: 1, required_capabilities: ['mobility_air', 'rgb_camera'],
      priority: 1, position: {x: $3, y: $4, z: 0.0}, value: 100.0, service_time_s: 15.0, spec: '$5'}" \
    > "$L/inject_$1_r$2.log" 2>&1
  grep -o 'task_id=[0-9]*' "$L/inject_$1_r$2.log" | head -1 | cut -d= -f2
}
cancel() { timeout 10 ros2 topic pub --once -w 1 /gcs/cancel_task swarm_interfaces/msg/Task "{task_id: $1}" > /dev/null 2>&1; }

# ---------- S1 ----------
echo "== S1 go_to → inspect 火點 (14, −6)"
S1=$(inject S1 1 14.0 -6.0 '{"steps":[{"action":"go_to","location":{"x":14,"y":-6}},{"action":"inspect","object":"fire","params":{"duration_s":10}}]}')
if [ -z "$S1" ]; then bad "S1 注入失敗（$L/inject_S1_r1.log）"; else
  if wait_for 150 has_result "$S1"; then
    r=$(results "$S1")
    [[ "$r" == True* ]] && ok "S1 成功：$r" || bad "S1 結果：$r"
  else bad "S1 150 s 沒有結果"; fi
  p=$(progress "$S1" | tr '\n' ' ')
  has_phase "$S1" 2 && has_phase "$S1" 3 && has_phase "$S1" 4 && [[ "$p" == *has_observation* ]] \
    && ok "S1 進度 EN_ROUTE → ARRIVED → EXECUTING（has_observation）" || bad "S1 進度：$p"
  grep -q "label: fire" "$L/detection.txt" && ok "S1 看到火發 Detection" || bad "S1 沒有 /$NS/detection（uav1 的相機橋接 [cam] 有開嗎？CBBA_WORLD 對嗎？）"
fi

# ---------- S2 ----------
echo "== S2 舊型任務（spec 空）"
S2=$(inject S2 1 5.0 5.0 '')
if wait_for 20 has_result "$S2"; then
  r=$(results "$S2")
  [[ "$r" == False\ E_PRECONDITION* ]] && ok "S2 E_PRECONDITION：$r" || bad "S2 結果：$r"
else bad "S2 20 s 沒有結果"; fi

# ---------- S3 ----------
echo "== S3 執行中取消"
S3=$(inject S3 1 5.0 5.0 '{"steps":[{"action":"go_to","location":{"x":5,"y":5}},{"action":"wait","params":{"duration_s":60}}]}')
if wait_for 60 has_phase "$S3" 4; then
  cancel "$S3"
  sleep 6
  [ -z "$(results "$S3")" ] && ok "S3 取消後不回報" || bad "S3 取消後還回報：$(results "$S3")"
else bad "S3 60 s 沒開始 wait（進度：$(progress "$S3" | tr '\n' ' ')）"; cancel "$S3"; fi

# ---------- S4 ----------
echo "== S4 執行中改版"
S4=$(inject S4 1 5.0 5.0 '{"steps":[{"action":"go_to","location":{"x":5,"y":5}},{"action":"inspect","params":{"duration_s":30}}]}')
if wait_for 60 has_phase "$S4" 4; then
  inject S4 2 10.0 10.0 '{"steps":[{"action":"go_to","location":{"x":10,"y":10}},{"action":"inspect","location":{"x":10,"y":10},"params":{"duration_s":10}}]}' > /dev/null
  if wait_for 90 has_result "$S4"; then
    r=$(results "$S4")
    n=$(echo "$r" | wc -l)
    [[ "$r" == True* ]] && [ "$n" -eq 1 ] && ok "S4 改版後成功、只回報一次" || bad "S4 結果（$n 筆）：$r"
    progress "$S4" | awk '$2 == 2' | grep -q . && ok "S4 進度帶 revision 2" || bad "S4 進度沒有 revision 2"
  else bad "S4 90 s 沒有結果"; fi
else bad "S4 60 s 沒開始 inspect"; cancel "$S4"; fi

# ---------- S5 ----------
echo "== S5 return_to_dock"
S5=$(inject S5 1 0.0 0.0 '{"steps":[{"action":"return_to_dock"}]}')
if wait_for 120 has_result "$S5"; then
  r=$(results "$S5")
  [[ "$r" == True* ]] && ok "S5 落地成功" || bad "S5 結果：$r"
  sleep 2
  plat_is LANDED && ok "S5 platform_state LANDED" || bad "S5 platform_state：$(plat_now)"
  mode_is 0 && ok "S5 停在地上仍是 AUTO（出價）" || bad "S5 bt_mode：$(mode_now)（0 = AUTO）"
else bad "S5 120 s 沒有結果"; fi

# ---------- S6 ----------
echo "== S6 地上收到 go_to → 自動起飛"
S6=$(inject S6 1 8.0 0.0 '{"steps":[{"action":"go_to","location":{"x":8,"y":0}}]}')
if wait_for 120 has_result "$S6"; then
  r=$(results "$S6")
  [[ "$r" == True* ]] && plat_is AIRBORNE && ok "S6 自動起飛、到達" || bad "S6 結果：$r、平台 $(plat_now)"
else bad "S6 120 s 沒有結果"; fi

# ---------- S7 ----------
echo "== S7 人工指派"
S7=$(inject S7 1 5.0 -5.0 '{"steps":[{"action":"go_to","location":{"x":5,"y":-5}},{"action":"wait","params":{"duration_s":60}}]}')
if wait_for 60 has_phase "$S7" 4; then
  ros2 service call /$NS/manual_override swarm_interfaces/srv/ManualOverride \
    "{task: {task_id: 9, position: {x: -3.0, y: 3.0}, duration_sec: 5.0}}" > "$L/manual.log" 2>&1
  if wait_for 10 has_result "$S7"; then
    r=$(results "$S7")
    [[ "$r" == *PREEMPTED_BY_MANUAL* ]] && ok "S7 手上的任務 PREEMPTED_BY_MANUAL" || bad "S7 結果：$r"
  else bad "S7 人工指派後沒有交還"; fi
  sleep 1
  [[ " $(modes_seen) " == *" 1 "* ]] && ok "S7 bt_mode MANUAL" || bad "S7 沒看到 MANUAL（$(modes_seen | tail -c 60)）"
  wait_for 60 mode_is 0 && ok "S7 做完回 AUTO" || bad "S7 沒回 AUTO（$(mode_now)）"
  wait_for 30 dispatched_twice "$S7" && ok "S7 任務重新派回" || bad "S7 沒有重新派回（current_task 收到 $(dispatched "$S7") 次）"
else bad "S7 60 s 沒開始 wait"; fi
cancel "$S7"
sleep 3

# ---------- S8 ----------
echo "== S8 急停"
S8=$(inject S8 1 0.0 6.0 '{"steps":[{"action":"go_to","location":{"x":0,"y":6}},{"action":"wait","params":{"duration_s":60}}]}')
if wait_for 60 has_phase "$S8" 4; then
  timeout 10 ros2 topic pub --once -w 1 /$NS/emergency_stop std_msgs/msg/Bool "{data: true}" > /dev/null 2>&1
  if wait_for 10 has_result "$S8"; then
    r=$(results "$S8")
    [[ "$r" == *EMERGENCY* ]] && ok "S8 任務 EMERGENCY 交還" || bad "S8 結果：$r"
  else bad "S8 急停後沒有交還"; fi
  wait_for 5 mode_is 2 && ok "S8 bt_mode ESTOP" || bad "S8 bt_mode：$(mode_now)（2 = ESTOP）"
  sleep 5
  plat_is AIRBORNE && ok "S8 急停中留在空中" || bad "S8 平台：$(plat_now)"
  timeout 10 ros2 topic pub --once -w 1 /$NS/emergency_stop std_msgs/msg/Bool "{data: false}" > /dev/null 2>&1
  wait_for 10 mode_is 0 && ok "S8 解除後回 AUTO" || bad "S8 解除後 bt_mode：$(mode_now)"
else bad "S8 60 s 沒開始 wait"; fi
cancel "$S8"

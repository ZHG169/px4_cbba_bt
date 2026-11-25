#!/bin/bash
# 新流程接伯宇真的狗 BT（2026-11-26，docs/event_pipeline_unification.md 的對接清單第 1～3 項）：
# 偵測 → event_manager（照伯宇規則的範本 event_rules_boyu.yaml）→ 閘道注入新型任務（帶 TaskSpec）→ 狗的 cbba_node →
# 伯宇 11/20 的 task_manager（套 docker/dog/task_manager_1120.patch）→ 假身體（fake_nav_body.py，不開 Gazebo）。約 1 分半
#   B1 火的偵測串流（13 筆）→ 事件派 fire_response（1 隻狗）、閘道注入 1 個角色
#   B2 狗的 BT 收下 spec（沒有 BAD_SPEC）、站在火前約 2.5 m（第一步 go_to 有 location＋standoff_m）
#   B3 BT 發的 task_progress（前往 → 到場 arrived → 開始 started）→ 事件 EXECUTING。狗到了立刻開始拍照，到場和開始常在同一瞬間，
#      閘道的 assignments 那時兩個里程碑都有了 → 事件可能直接 DISPATCHED → EXECUTING（不經過 ON_SITE，聚合規則本來就這樣）
#   B4 做完（inspect → alert_operator → 回報成功）→ 事件 AWAITING_REVIEW（等值班看照片）
#   B5 值班確認完成 → RESOLVED
# 用法（uav 容器裡，編譯完、dog_bt.sh prepare＋build 過）：bash ros2_ws/src/swarm_events/test/dog_bt_iface.sh；log 在 $OUT（預設 /tmp/cbba_dogbt）
# 和正在跑的節點隔離：ROS_DOMAIN_ID 93、UDP port 14693、程序鎖與世代檔另開；狗的 namespace 用 tdog（節點 dbt_*、tdog_task_manager、
# tdog_fake_body），結束時只關自己開的
WS=$(cd "$(dirname "$0")/../../.." && pwd)
REPO=$(cd "$WS/.." && pwd)
source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash"
if [ ! -f "$REPO/dog_ws/install/setup.bash" ]; then
  echo "還沒編伯宇的 BT：先 bash docker/scripts/dog_bt.sh prepare && bash docker/scripts/dog_bt.sh build"; exit 1
fi
source "$REPO/dog_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-93} CBBA_LOCK_DIR=/tmp/cbba_dogbt_lock
L=${OUT:-/tmp/cbba_dogbt}; rm -rf "$L" "$CBBA_LOCK_DIR"; mkdir -p "$L/state" "$L/ev" "$CBBA_LOCK_DIR"
CFG=$(ros2 pkg prefix swarm_cbba)/share/swarm_cbba/config
REG=$REPO/registry
SITE=$REPO/site-config/yard
COMMON=(-p udp_port:=14693 -p state_dir:=$L/state -p registry_dir:=$REG -p site_dir:=$SITE)
FX=20.0; FY=-6.0          # 火：B、C 兩排變壓器東邊的空地（不在狗的禁入區）
SX=20.0; SY=-16.0         # 狗的出生點：在火的南邊 10 m，站點應該在 (20, -8.5)
PASS=0; FAIL=0
ok()  { echo "PASS  $1"; PASS=$((PASS+1)); }
bad() { echo "FAIL  $1"; FAIL=$((FAIL+1)); }
clean() { sed 's/\x1b\[[0-9;]*m//g' "$1"; }
has() { clean "$1" | grep -q -- "$2"; }
wait_has() { local t=0; until has "$1" "$2" || [ $t -ge $(( $3 * 5 )) ]; do sleep 0.2; t=$((t+1)); done; has "$1" "$2"; }
stop_all() {
  pkill -f "__node:=dbt_[a-z0-9]+( |$)" 2>/dev/null
  pkill -f "__node:=tdog_task_manager( |$)" 2>/dev/null
  pkill -f "fake_nav_body.py --ns tdog " 2>/dev/null
  pkill -f "timeout 200 ros2 topic echo /tdog/task_progress" 2>/dev/null
  sleep 1
}
trap stop_all EXIT

# 閘道＋event_manager（照伯宇規則的範本；上班時段設成空的 = 一律下班）
ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/gcs -r __node:=dbt_gcs --params-file $CFG/cbba_gateway.yaml \
  "${COMMON[@]}" > $L/gcs.log 2>&1 &
ros2 run swarm_events event_manager --ros-args -r __ns:=/gcs -r __node:=dbt_events \
  -p registry_dir:=$REG -p site_dir:=$SITE -p rules_file:=$SITE/event_rules_boyu.yaml -p state_dir:=$L/ev \
  -p on_hours_start:=0 -p on_hours_end:=0 > $L/events.log 2>&1 &
# 狗：cbba_node（參與出價看伯宇 BT 發的 robot_state）＋伯宇的 BT＋假身體（假 Nav2、假雲台、TF）
ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/tdog -r __node:=dbt_dog --params-file $CFG/cbba_v60.yaml \
  "${COMMON[@]}" -p agent_id:=50 > $L/dog_cbba.log 2>&1 &
python3 $REPO/docker/scripts/fake_nav_body.py --ns tdog --start $SX $SY --speed 1.5 --ptz-sec 2 > $L/body.log 2>&1 &
bash $REPO/docker/scripts/dog_bt.sh start tdog 50 > $L/dog_bt.log 2>&1 &
timeout 200 ros2 topic echo /tdog/task_progress swarm_interfaces/msg/TaskProgress > $L/progress.txt 2>&1 &
if ! wait_has $L/dog_cbba.log "開始參與出價" 30; then
  echo "狗的 cbba_node 沒有開始參與出價（BT 的 robot_state 沒到？看 $L/dog_bt.log、$L/body.log、$L/dog_cbba.log）"
fi
sleep 3

# ---------- B1 ----------
timeout 20 ros2 topic pub -r 2 -t 13 -w 1 /gcs/detections swarm_interfaces/msg/Detection \
  "{detector: apriltag_fire, label: fire, score: 0.9, source: 'robot_camera:test', track_id: 101, position_valid: true,
    position: {x: $FX, y: $FY, z: 0.0}, agent_id: 3}" > /dev/null 2>&1
if wait_has $L/events.log "DISPATCH fire_response" 8; then
  EV=$(clean $L/events.log | grep -o "ev[0-9]*_[0-9]* DISPATCH fire_response" | head -1 | cut -d' ' -f1)
  sleep 2
  N=$(clean $L/gcs.log | grep -c "注入 $EV.* → 任務")
  [ "$N" = "1" ] && ok "B1 火：事件 $EV 派 fire_response（伯宇的範本）、閘道注入 1 個角色" || bad "B1 注入 $N 個角色（看 $L/gcs.log）"
else
  bad "B1 沒有派遣（看 $L/events.log）"
fi

# ---------- B2 ----------
if wait_has $L/dog_bt.log "插隊" 15; then
  LINE=$(clean $L/dog_bt.log | grep "插隊" | head -1)
  D=$(echo "$LINE" | python3 -c "
import re, sys, math
m = re.search(r'站 \(([-0-9.]+), ([-0-9.]+)\)', sys.stdin.read())
print('%.2f' % math.hypot(float(m.group(1)) - $FX, float(m.group(2)) - $FY) if m else 'none')")
  if ! has $L/dog_bt.log "BAD_SPEC" && [ "$D" != "none" ] && python3 -c "import sys; sys.exit(0 if abs($D - 2.5) < 0.3 else 1)"; then
    ok "B2 BT 收下 spec、站在火前 $D m（standoff_m 2.5）"
  else
    bad "B2 站點離火 $D m 或 BAD_SPEC（看 $L/dog_bt.log：$LINE）"
  fi
else
  bad "B2 狗的 BT 沒有收到任務（看 $L/dog_bt.log、$L/dog_cbba.log）"
fi

# ---------- B3 ----------
if wait_has $L/events.log "$EV [A-Z_]* -> EXECUTING" 20 && has $L/dog_cbba.log "task_progress .*：ARRIVED"; then
  PATH_STATES=$(clean $L/events.log | grep -o "$EV [A-Z_]* -> [A-Z_]*" | sed "s/$EV //" | tr '\n' ' ')
  ok "B3 BT 的 task_progress（$(grep -c "^phase:" $L/progress.txt) 則：前往、到場、開始）→ 事件 EXECUTING（$PATH_STATES）"
else
  bad "B3 事件沒有變 EXECUTING 或沒有到場的進度（看 $L/progress.txt、$L/dog_cbba.log、$L/events.log）"
fi

# ---------- B4 ----------
if wait_has $L/events.log "$EV [A-Z_]* -> AWAITING_REVIEW" 20; then
  has $L/dog_cbba.log "success 1" && ok "B4 做完、回報成功 → 事件 AWAITING_REVIEW（等值班看照片）" ||
    bad "B4 AWAITING_REVIEW 了但狗的 cbba_node 沒有成功回報（看 $L/dog_cbba.log）"
else
  bad "B4 沒有進 AWAITING_REVIEW（看 $L/dog_bt.log、$L/events.log）"
fi

# ---------- B5 ----------
ros2 service call /gcs/resolve_incident swarm_interfaces/srv/ResolveIncident \
  "{event_id: '$EV', verdict: 0, operator_name: 'op_test', note: 'photos checked'}" > $L/resolve.log 2>&1
grep -q "state='RESOLVED'" $L/resolve.log && ok "B5 值班確認完成 → RESOLVED" || bad "B5（看 $L/resolve.log）"

echo "== $PASS PASS, $FAIL FAIL（log：$L）"
[ $FAIL -eq 0 ]

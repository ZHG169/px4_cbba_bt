#!/usr/bin/env bash
# ============================================================
#  uav_adapter 的 patrol、track（2-1b M1 第三步，2026-11-27）SITL 測試：P1～P3、T1～T3 一次跑完
#
#  前置（照順序）：
#    uav1 容器：CBBA_SPEED=2.0 EXECUTOR=adapter CBBA_SITE_DIR=$HOME/CBBA_BT/site-config/yard cbba_uav.sh
#               （只起 adapter，沒有 BT；CBBA_SITE_DIR 給 patrol 的 area 用；cbba_uav.yaml 已開 publish_agent_presence）
#    sim 容器 ：CBBA_WORLD=fire_site px4_sitl.sh 1
#  然後在 uav1 容器另一個 terminal：bash ~/CBBA_BT/ros2_ws/src/uav_px4_bt/test/uav_m1_sitl.sh
#
#  track 的目標是一隻假狗：這支在 uav1 容器起一個狗的 cbba_node（機號 60、/v61，不和 dog 容器的 50～52 撞），
#  用 robot_state 讓它在 (4, −8) ↔ (14, −8) 來回走（0.5 m/s）；無人機的 cbba_node 從 AGENT_STATE 拿到它的位置
#  （/uav1/agent_presence）給 adapter。
#
#  P1 patrol waypoints（3 點、1 圈）→ 成功
#  P2 patrol area Z_PADS（yard 的起降區，6 × 6 m，2026-12-10 起）→ 成功
#  P3 patrol area 不存在 → E_PRECONDITION
#  T1 track agent:60 10 s → 成功、findings 有 track
#  T2 track agent:60，途中停掉假狗 → E_TARGET_LOST
#  T3 track person（只給 location）5 s → 成功
#  紀錄：/tmp/uav_m1_sitl/<時間>/
# ============================================================
set -u
NS=uav1
DOG=60
L=/tmp/uav_m1_sitl/$(date +%Y%m%d_%H%M%S)
mkdir -p "$L/lock" "$L/state"
CFG=$(ros2 pkg prefix swarm_cbba)/share/swarm_cbba/config
export PYTHONUNBUFFERED=1
PASS=0; FAIL=0
ok()  { echo "PASS  $1"; PASS=$((PASS+1)); }
bad() { echo "FAIL  $1"; FAIL=$((FAIL+1)); }
PIDS=()
stop_dog() {
  pkill -f "__node:=m1_fake_dog( |$)" 2>/dev/null
  pkill -f "m1_dog_mover.py" 2>/dev/null
}
cleanup() {
  stop_dog
  kill "${PIDS[@]}" 2>/dev/null
  wait 2>/dev/null
  echo "PASS $PASS／FAIL $FAIL；紀錄在 $L"
}
trap cleanup EXIT

# ---------- 假狗：cbba_node＋來回走的 robot_state ----------
cat > "$L/m1_dog_mover.py" <<'EOF'
import sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from swarm_interfaces.msg import RobotState

agent, ns = int(sys.argv[1]), sys.argv[2]
rclpy.init()
node = Node("m1_dog_mover")
pub = node.create_publisher(RobotState, f"/{ns}/robot_state", QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
x, v = 4.0, 0.5
t0 = time.time()
while rclpy.ok():
    m = RobotState()
    m.agent_id = agent
    m.position.x, m.position.y = x, -8.0
    m.battery = 90.0
    m.mode = 0
    pub.publish(m)
    time.sleep(0.2)
    x += v * 0.2
    if x > 14.0 or x < 4.0:
        v = -v
EOF
CBBA_LOCK_DIR="$L/lock" ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/v61 -r __node:=m1_fake_dog \
  --params-file "$CFG/cbba_v60.yaml" -p agent_id:=$DOG -p state_dir:="$L/state" > "$L/fake_dog.log" 2>&1 &
PIDS+=($!)
python3 "$L/m1_dog_mover.py" $DOG v61 > "$L/mover.log" 2>&1 &
PIDS+=($!)

# ---------- 工具 ----------
# step 名稱 秒 goal（YAML）→ 結果存在 $L/<名稱>.log，印 status
step() {
  timeout "$2" ros2 action send_goal /$NS/execute_step swarm_interfaces/action/ExecuteStep "$3" > "$L/$1.log" 2>&1
  grep -m1 -o "status: [0-9]" "$L/$1.log" | cut -d' ' -f2
}
code() { grep -m1 "failure_code:" "$L/$1.log" | sed "s/.*failure_code: //; s/'//g"; }
detail() { grep -m1 "detail:" "$L/$1.log" | sed "s/.*detail: //"; }

echo "等 uav1 起飛、看到假狗（/$NS/agent_presence 有機號 $DOG）"
for _ in $(seq 60); do
  timeout 3 ros2 topic echo --once /$NS/platform_state 2>/dev/null | grep -q AIRBORNE && break
  sleep 1
done
for _ in $(seq 30); do
  timeout 3 ros2 topic echo --once /$NS/agent_presence 2>/dev/null | grep -q "agent_id: $DOG" && break
  sleep 1
done
if ! timeout 3 ros2 topic echo --once /$NS/agent_presence 2>/dev/null | grep -q "agent_id: $DOG"; then
  echo "看不到假狗：uav1 的 cbba_node 有開 publish_agent_presence 嗎（重編 swarm_cbba 後重開 cbba_uav.sh）？看 $L/fake_dog.log"
  exit 1
fi

# ---------- patrol ----------
echo "== P1 patrol waypoints"
r=$(step P1 120 "{step_id: 0, action: patrol, params_json: '{\"waypoints\":[[5,5],[10,5],[10,10]],\"loops\":1}'}")
[ "$r" = "0" ] && ok "P1 巡了 3 點：$(detail P1)" || bad "P1 status=$r $(code P1) $(detail P1)"

echo "== P2 patrol area Z_PADS"
r=$(step P2 180 "{step_id: 0, action: patrol, params_json: '{\"area\":\"Z_PADS\",\"loops\":1}'}")
[ "$r" = "0" ] && ok "P2 區域巡查：$(detail P2)" || bad "P2 status=$r $(code P2) $(detail P2)（CBBA_SITE_DIR 有給嗎？）"

echo "== P3 patrol area 不存在"
r=$(step P3 20 "{step_id: 0, action: patrol, params_json: '{\"area\":\"Z_NONE\"}'}")
[ "$r" = "1" ] && [ "$(code P3)" = "E_PRECONDITION" ] && ok "P3 拒絕：$(detail P3)" || bad "P3 status=$r $(code P3)"

# ---------- track ----------
echo "== T1 track agent:$DOG 10 s"
r=$(step T1 90 "{step_id: 0, action: track, object: 'agent:$DOG', params_json: '{\"duration_s\":10,\"distance_m\":2}'}")
grep -q '\\"kind\\":\\"track\\"\|"kind":"track"' "$L/T1.log" && f=yes || f=no
[ "$r" = "0" ] && [ "$f" = yes ] && ok "T1 跟了假狗：$(detail T1)" || bad "T1 status=$r $(code T1) $(detail T1) findings=$f"

echo "== T2 track 途中停掉假狗 → E_TARGET_LOST"
timeout 60 ros2 action send_goal /$NS/execute_step swarm_interfaces/action/ExecuteStep \
  "{step_id: 0, action: track, object: 'agent:$DOG', params_json: '{\"duration_s\":60}'}" > "$L/T2.log" 2>&1 &
T2=$!
sleep 12
stop_dog
wait $T2
r=$(grep -m1 -o "status: [0-9]" "$L/T2.log" | cut -d' ' -f2)
[ "$r" = "1" ] && [ "$(code T2)" = "E_TARGET_LOST" ] && ok "T2 目標遺失：$(detail T2)" || bad "T2 status=$r $(code T2) $(detail T2)"

echo "== T3 track person（只給 location）5 s"
r=$(step T3 60 "{step_id: 0, action: track, object: person, location_json: '{\"x\":0,\"y\":6}', params_json: '{\"duration_s\":5}'}")
[ "$r" = "0" ] && ok "T3 跟最後出現的位置：$(detail T3)" || bad "T3 status=$r $(code T3) $(detail T3)"

#!/bin/bash
# 接伯宇的部分（2026-11-23，docs/event_pipeline_unification.md R7、R8）的節點測試：閘道（200）＋ event_manager ＋ 轉換器
# watch_to_detection.py，假裝伯宇的相機程式發 /intruder_watch/detections（每一拍的框，JSON），不用狗、不用 Gazebo，約 1 分鐘
#   W1 火的框（counted，5 Hz、6 s：火要連續 5 s，2026-11-25）→ 轉換器發 Detection → 事件派 fire_response、閘道注入 2 個角色
#   W2 沒算進去的人框（counted false、why not_in_zone）→ 轉換器不轉、沒有新事件
#   W3 Z_HV_A 的人框（counted，上班時段設成空的 = 一律下班）→ 事件派 perimeter_intrusion
#   W4 不認得的 label、壞掉的 JSON → 轉換器跳過、不會掛
#   K1 zones_to_keepout.py：yard 的遮罩、yaml、Nav2 片段都產生；禁區中心是黑、區外的任務點是白
# 用法（uav 或 gcs 容器裡，編譯完）：bash ros2_ws/src/swarm_events/test/watch_iface.sh；log 在 $OUT（預設 /tmp/cbba_watch）
# 和正在跑的節點隔離：ROS_DOMAIN_ID 92、UDP port 14692、程序鎖與世代檔另開；節點名稱 wtch_*，結束時只關自己開的
WS=$(cd "$(dirname "$0")/../../.." && pwd)
REPO=$(cd "$WS/.." && pwd)
source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-92} CBBA_LOCK_DIR=/tmp/cbba_watch_lock
L=${OUT:-/tmp/cbba_watch}; rm -rf "$L" "$CBBA_LOCK_DIR"; mkdir -p "$L/state" "$L/ev" "$CBBA_LOCK_DIR"
CFG=$(ros2 pkg prefix swarm_cbba)/share/swarm_cbba/config
REG=$REPO/registry
SITE=$REPO/site-config/yard
PASS=0; FAIL=0
ok()  { echo "PASS  $1"; PASS=$((PASS+1)); }
bad() { echo "FAIL  $1"; FAIL=$((FAIL+1)); }
clean() { sed 's/\x1b\[[0-9;]*m//g' "$1"; }
has() { clean "$1" | grep -q -- "$2"; }
wait_has() { local t=0; until has "$1" "$2" || [ $t -ge $(( $3 * 5 )) ]; do sleep 0.2; t=$((t+1)); done; has "$1" "$2"; }
stop_all() {
  pkill -f "__node:=wtch_[a-z0-9]+( |$)" 2>/dev/null
  pkill -f "watch_to_detection.py --ros-args -r __node:=wtch_conv" 2>/dev/null
  pkill -f "timeout 120 ros2 topic echo /gcs/" 2>/dev/null; sleep 1
}
trap stop_all EXIT

ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/gcs -r __node:=wtch_gcs --params-file $CFG/cbba_gateway.yaml \
  -p udp_port:=14692 -p state_dir:=$L/state -p registry_dir:=$REG -p site_dir:=$SITE > $L/gcs.log 2>&1 &
ros2 run swarm_events event_manager --ros-args -r __ns:=/gcs -r __node:=wtch_events \
  -p registry_dir:=$REG -p site_dir:=$SITE -p state_dir:=$L/ev -p on_hours_start:=0 -p on_hours_end:=0 > $L/events.log 2>&1 &
ros2 run swarm_events watch_to_detection.py --ros-args -r __node:=wtch_conv > $L/conv.log 2>&1 &
timeout 120 ros2 topic echo /gcs/detections swarm_interfaces/msg/Detection > $L/detections.txt 2>&1 &
sleep 6

# boxes <JSON 陣列> <幾筆>：像伯宇的相機程式一樣每秒 5 拍
boxes() {
  timeout 20 ros2 topic pub -r 5 -t $2 -w 1 /intruder_watch/detections std_msgs/msg/String "{data: '$1'}" > /dev/null 2>&1
}
injected() { clean $L/gcs.log | grep -c "注入 $1.* → 任務"; }

# ---------- W1 ----------
boxes '[{"cam":"cam4","track":3,"kind":"fire","label":"fire","x":0.0,"y":-25.0,"r":0.4,"conf":0.9,"counted":true,"why":""}]' 30
if wait_has $L/events.log "DISPATCH fire_response" 8; then
  FIRE=$(clean $L/events.log | grep -o "ev[0-9]*_[0-9]* DISPATCH fire_response" | head -1 | cut -d' ' -f1)
  sleep 3
  SRC=$(grep -c "fixed_camera:cam4" $L/detections.txt)
  [ "$(injected "$FIRE")" = "2" ] && [ "$SRC" -ge 5 ] &&
    ok "W1 相機的火框 → Detection（$SRC 筆 fixed_camera:cam4）→ $FIRE 派 fire_response、注入 2 個角色" ||
    bad "W1 注入 $(injected "$FIRE")、Detection $SRC 筆（看 $L/events.log、$L/conv.log）"
else
  bad "W1 沒有派遣（看 $L/conv.log、$L/events.log、$L/detections.txt）"
fi

# ---------- W2 ----------
BEFORE=$(grep -c "^detector:" $L/detections.txt)
N_EV=$(clean $L/events.log | grep -c "新候選")
boxes '[{"cam":"cam4","track":null,"kind":"person","label":"person","x":20.0,"y":-25.0,"conf":0.8,"counted":false,"why":"not_in_zone"}]' 10
sleep 2
[ "$(grep -c "^detector:" $L/detections.txt)" = "$BEFORE" ] && [ "$(clean $L/events.log | grep -c "新候選")" = "$N_EV" ] &&
  ok "W2 沒算進去的框（not_in_zone）：沒轉、沒有新事件" || bad "W2 沒算進去的框被轉了（看 $L/detections.txt）"

# ---------- W3 ----------
boxes '[{"cam":"cam2","track":8,"kind":"person","label":"person","x":-10.0,"y":15.0,"conf":0.9,"counted":true}]' 20
if wait_has $L/events.log "DISPATCH perimeter_intrusion" 10; then
  ok "W3 Z_HV_A 的人框 → 事件派 perimeter_intrusion"
else
  bad "W3 沒有派入侵（看 $L/events.log；入侵要 restricted 區域、下班時段）"
fi

# ---------- W4 ----------
timeout 10 ros2 topic pub --once -w 1 /intruder_watch/detections std_msgs/msg/String "{data: 'not json'}" > /dev/null 2>&1
timeout 10 ros2 topic pub --once -w 1 /intruder_watch/detections std_msgs/msg/String \
  "{data: '[{\"cam\":\"cam1\",\"track\":1,\"kind\":\"car\",\"label\":\"car\",\"x\":1,\"y\":1,\"conf\":0.9,\"counted\":true}]'}" > /dev/null 2>&1
sleep 1
pgrep -f "watch_to_detection.py --ros-args -r __node:=wtch_conv" > /dev/null && ! grep -q "Traceback" $L/conv.log &&
  ok "W4 壞掉的 JSON、不認得的 label：跳過、轉換器還活著" || bad "W4 轉換器掛了（看 $L/conv.log）"

# ---------- K1 ----------
K=$L/keepout_yard
python3 $(ros2 pkg prefix swarm_events)/lib/swarm_events/zones_to_keepout.py $SITE/zones.geojson --out $K > $L/keepout.log 2>&1
if [ -s $K.pgm ] && [ -s $K.yaml ] && [ -s ${K}_nav2.yaml ]; then
  PIX=$(python3 - "$K" <<'EOF'
import sys, yaml
k = sys.argv[1]
meta = yaml.safe_load(open(k + ".yaml"))
data = open(k + ".pgm", "rb").read().split(b"\n", 3)
w, h = map(int, data[1].split()); px = data[3]
ox, oy = meta["origin"][:2]; res = meta["resolution"]
def at(x, y):
    return px[(h - 1 - int((y - oy) / res)) * w + int((x - ox) / res)]
# 2026-12-08 起禁狗區只有 Z_PADS、Z_NODOG_TB34：它們的中心是禁區；禁狗區邊線外 0.5 m、高壓區 Z_HV_A（不再禁狗）、空地是可以走的
print("ok" if at(-40, -25) == 0 and at(-5, 0) == 0 and at(-14, 3.5) != 0 and at(-10, 15) != 0 and at(0, -25) != 0 else "bad")
EOF
)
  [ "$PIX" = "ok" ] && ok "K1 keepout 遮罩：禁區中心黑、邊線外 0.5 m 與空地白（$(tail -1 $L/keepout.log | cut -c1-60)…）" ||
    bad "K1 遮罩的格子不對（$PIX，看 $K.pgm、$K.yaml）"
else
  bad "K1 沒產生遮罩（看 $L/keepout.log）"
fi

echo "== $PASS PASS, $FAIL FAIL（log：$L）"
[ $FAIL -eq 0 ]

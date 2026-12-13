#!/bin/bash
# must_return 的節點測試（2026-12-13）：閘道（200）＋兩隻狗在同一個位置、同樣電量 30 %、存量 20 %（可用 10 %）；
# 狗 50 照 platforms.yaml 的 must_return true（耗電算回程），狗 51 給 must_return:=false（不算回程）。不用 BT，約 40 s
#   M0 啟動時兩隻狗的 log 印出各自的設定（註冊表的平台…「耗電算回程」／「不用回返航點」）
#   M1 遠點（60 m、做 10 s）：算回程 6＋0.5＋6 = 12.5 % > 可用 10 % → 狗 50 不出價（infeasible）；
#      不算回程 6.5 % → 狗 51 出價、得標
#   M2 近點（20 m，重開節點）：兩隻都出價，不算回程的狗 51 耗電少、出價較高、得標
# 用法（uav 容器裡，編譯完）：bash ros2_ws/src/swarm_cbba/test/must_iface.sh；log 在 $OUT（預設 /tmp/cbba_must）
# 和正在跑的節點隔離：ROS_DOMAIN_ID 89、UDP port 14689、程序鎖與世代檔另開；節點名稱 mustt_*，結束時只關自己開的
WS=$(cd "$(dirname "$0")/../../.." && pwd)
REPO=$(cd "$WS/.." && pwd)
source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-89} CBBA_LOCK_DIR=/tmp/cbba_must_lock
L=${OUT:-/tmp/cbba_must}; rm -rf "$L" "$CBBA_LOCK_DIR"; mkdir -p "$L" "$CBBA_LOCK_DIR"
CFG=$(ros2 pkg prefix swarm_cbba)/share/swarm_cbba/config
PASS=0; FAIL=0
ok()  { echo "PASS  $1"; PASS=$((PASS+1)); }
bad() { echo "FAIL  $1"; FAIL=$((FAIL+1)); }
info() { echo "INFO  $1"; }
clean() { sed 's/\x1b\[[0-9;]*m//g' "$1" 2>/dev/null; }
wait_re() { local t=0; until clean "$2" | grep -qE -- "$1" || [ $t -ge $(( $3 * 5 )) ]; do sleep 0.2; t=$((t+1)); done; clean "$2" | grep -qE -- "$1"; }
stop_all() { pkill -f "__node:=mustt_[a-z0-9]+( |$)" 2>/dev/null; sleep 1; }
trap stop_all EXIT
DOG=(-p participate:=always -p initial_position:="[0.0, 0.0, 0.0]" -p home_position:="[0.0, 0.0, 0.0]" -p battery:=30.0
     -p registry_dir:=$REPO/registry)

start() {   # start 目錄
  mkdir -p $1/state
  local C=(-p udp_port:=14689 -p state_dir:=$1/state)
  ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/gcs -r __node:=mustt_gcs --params-file $CFG/cbba_gateway.yaml \
    "${C[@]}" > $1/gcs.log 2>&1 &
  ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/v60 -r __node:=mustt_dog50 --params-file $CFG/cbba_v60.yaml \
    "${C[@]}" "${DOG[@]}" -p agent_id:=50 > $1/dog50.log 2>&1 &
  ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/v60_1 -r __node:=mustt_dog51 --params-file $CFG/cbba_v60.yaml \
    "${C[@]}" "${DOG[@]}" -p agent_id:=51 -p must_return:=false > $1/dog51.log 2>&1 &
  sleep 6
}
inject() {   # inject 目錄 名稱 x
  ros2 service call /gcs/inject_task swarm_interfaces/srv/InjectTask \
    "{incident_id: '$2', revision: 1, platform: 2, required_capabilities: ['mobility_ground'], priority: 2,
      position: {x: $3, y: 0.0, z: 0.0}, value: 100.0, service_time_s: 10.0}" > $1/inject_$2.log 2>&1
  grep -o "task_id=[0-9]*" $1/inject_$2.log | head -1 | cut -d= -f2
}
# 某隻狗對任務最後一筆出價表：bid why。別台得標鎖定之後這台記成 locked（不再出價），要看鎖定之前的那一筆
bid_of() {   # bid_of log 檔
  clean "$1" | grep "出價表 task=" | grep -E "agent=(50|51) " | grep -v "why=locked" | tail -1 | grep -oE "bid=[-0-9.]+ why=[a-z_]+"
}

# ---------- M0、M1 ----------
A=$L/far; start $A
wait_re "註冊表的平台 quadruped.*耗電算回程" $A/dog50.log 3 && wait_re "註冊表的平台 quadruped.*不用回返航點" $A/dog51.log 3 &&
  ok "M0 狗 50 耗電算回程（platforms.yaml）、狗 51 不用回返航點（參數）" || bad "M0 設定（看 $A/dog50.log、$A/dog51.log）"
TID=$(inject $A far 60.0)
if [ -n "$TID" ] && [ "$TID" != 0 ]; then
  wait_re "指派給 BT：[0-9A-F]{4}\\." $A/dog51.log 8
  sleep 2
  b50=$(bid_of $A/dog50.log); b51=$(bid_of $A/dog51.log)
  info "M1 遠點 60 m：狗 50 ${b50:-沒有出價表}；狗 51 ${b51:-沒有出價表}"
  if echo "$b50" | grep -q "why=infeasible" && clean $A/dog51.log | grep -qE "指派給 BT：[0-9A-F]{4}\\." &&
     ! clean $A/dog50.log | grep -qE "指派給 BT：[0-9A-F]{4}\\."; then
    ok "M1 遠點：算回程的狗 50 電量不夠不出價，不算回程的狗 51 得標"
  else
    bad "M1 遠點（看 $A/dog50.log、$A/dog51.log）"
  fi
else
  bad "M1 注入失敗（看 $A/inject_far.log）"
fi
stop_all

# ---------- M2 ----------
B=$L/near; start $B
TID=$(inject $B near 20.0)
if [ -n "$TID" ] && [ "$TID" != 0 ]; then
  wait_re "指派給 BT：[0-9A-F]{4}\\." $B/dog51.log 8 || wait_re "指派給 BT：[0-9A-F]{4}\\." $B/dog50.log 2
  sleep 2
  b50=$(bid_of $B/dog50.log); b51=$(bid_of $B/dog51.log)
  info "M2 近點 20 m：狗 50 ${b50:-沒有出價表}；狗 51 ${b51:-沒有出價表}"
  v50=$(echo "$b50" | grep -oE "bid=[-0-9.]+" | cut -d= -f2); v51=$(echo "$b51" | grep -oE "bid=[-0-9.]+" | cut -d= -f2)
  if [ -n "$v50" ] && [ -n "$v51" ] && awk -v a="$v50" -v b="$v51" 'BEGIN{exit !(a > 0 && b > a)}' &&
     clean $B/dog51.log | grep -qE "指派給 BT：[0-9A-F]{4}\\."; then
    ok "M2 近點：兩隻都出價，不算回程的狗 51 出價較高（${v51} > ${v50}）、得標"
  else
    bad "M2 近點（看 $B/dog50.log、$B/dog51.log）"
  fi
else
  bad "M2 注入失敗（看 $B/inject_near.log）"
fi

echo "== $PASS PASS, $FAIL FAIL（log：$L）"
[ $FAIL -eq 0 ]

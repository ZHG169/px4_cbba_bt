#!/bin/bash
# 時鐘偏差的節點測試（2026-12-13）：閘道（200）＋狗 50（時鐘正常）＋狗 51（時鐘偏 SKEW 秒，clock_skew_shim.c 的 LD_PRELOAD），
# 不用 BT。模擬裡所有容器共用主機的時鐘，做不出 chrony 沒對好的情況，所以只偏狗 51 一個程序。每個偏差約 45 s。
#   K1 告警：閘道、狗 50 印「機號 51 的時鐘比本機慢／快」，狗 51 也印別台的（clock_skew_warn 0.5 s）
#   K2 失聯判定不被偏差騙：狗 51 拿著 P0 任務 20 s，閘道、狗 50 都沒有把它當成失聯（「持有者 agent 51 失聯」「失聯接手」），
#      也沒有印「鄰居 51：不參與出價」
#   K3 expires（絕對時刻）：注入 15 s 後過期的任務，列出各節點實際（主機時間）在什麼時候停止出價／收到關閉——INFO，
#      兩邊都在 5 s 內結束就算 PASS（偏差會讓本機判定差 SKEW 秒，建立者的 TASK_CLOSE 會先到）
# 用法（uav 容器裡，編譯完）：bash ros2_ws/src/swarm_cbba/test/skew_iface.sh；SKEWS="-2.0 2.0"（預設兩個方向都測）；log 在 $OUT
# 和正在跑的節點隔離：ROS_DOMAIN_ID 88、UDP port 14688、程序鎖與世代檔另開；節點名稱 skewt_*，結束時只關自己開的
WS=$(cd "$(dirname "$0")/../../.." && pwd)
HERE=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-88} CBBA_LOCK_DIR=/tmp/cbba_skew_lock
L=${OUT:-/tmp/cbba_skew}; rm -rf "$L" "$CBBA_LOCK_DIR"; mkdir -p "$L" "$CBBA_LOCK_DIR"
CFG=$(ros2 pkg prefix swarm_cbba)/share/swarm_cbba/config
PASS=0; FAIL=0
ok()  { echo "PASS  $1"; PASS=$((PASS+1)); }
bad() { echo "FAIL  $1"; FAIL=$((FAIL+1)); }
info() { echo "INFO  $1"; }
clean() { sed 's/\x1b\[[0-9;]*m//g' "$1" 2>/dev/null; }
wait_re() { local t=0; until clean "$2" | grep -qE -- "$1" || [ $t -ge $(( $3 * 5 )) ]; do sleep 0.2; t=$((t+1)); done; clean "$2" | grep -qE -- "$1"; }
stop_all() { pkill -f "__node:=skewt_[a-z0-9]+( |$)" 2>/dev/null; sleep 1; }
trap stop_all EXIT
gcc -shared -fPIC -O2 -o "$L/skew.so" "$HERE/clock_skew_shim.c" -ldl || { echo "FAIL 編譯 clock_skew_shim.c"; exit 1; }

# 第一次出現某一行的主機時間（偏差的程序 log 時間也是偏的，所以從外面量）
first_seen() {   # first_seen 正規式 檔案 秒 → 印主機時間（秒）；沒等到印空
  local t=0
  until clean "$2" | grep -qE -- "$1" || [ $t -ge $(( $3 * 10 )) ]; do sleep 0.1; t=$((t+1)); done
  clean "$2" | grep -qE -- "$1" && date +%s.%N
}

for SKEW in ${SKEWS:--2.0 2.0}; do
  D=$L/skew_${SKEW}; mkdir -p $D/state
  COMMON=(-p udp_port:=14688 -p state_dir:=$D/state)
  echo "== 狗 51 的時鐘偏 ${SKEW} s"
  ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/gcs -r __node:=skewt_gcs --params-file $CFG/cbba_gateway.yaml \
    "${COMMON[@]}" > $D/gcs.log 2>&1 &
  ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/v60 -r __node:=skewt_dog50 --params-file $CFG/cbba_v60.yaml \
    "${COMMON[@]}" -p agent_id:=50 -p participate:=always -p initial_position:="[-30.0, 0.0, 0.0]" -p battery:=100.0 \
    > $D/dog50.log 2>&1 &
  LD_PRELOAD=$L/skew.so CLOCK_SKEW_S=$SKEW ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/v60_1 -r __node:=skewt_dog51 \
    --params-file $CFG/cbba_v60.yaml "${COMMON[@]}" -p agent_id:=51 -p participate:=always \
    -p initial_position:="[20.0, 0.0, 0.0]" -p battery:=100.0 > $D/dog51.log 2>&1 &
  sleep 6

  # ---------- K1 ----------
  if [ "${SKEW:0:1}" = "-" ]; then W51="慢"; WOTHER="快"; else W51="快"; WOTHER="慢"; fi
  wait_re "時鐘：機號 51 的時鐘比本機${W51}" $D/dog50.log 5 && wait_re "時鐘：機號 51 的時鐘比本機${W51}" $D/gcs.log 5 &&
    ok "K1(${SKEW}) 閘道、狗 50 告警：51 的時鐘比本機${W51}（$(clean $D/dog50.log | grep -oE '時鐘：機號 51 的時鐘比本機. [0-9.]+ s' | head -1)）" ||
    bad "K1(${SKEW}) 閘道／狗 50 沒有告警（看 $D/dog50.log、$D/gcs.log）"
  wait_re "時鐘：機號 (50|200) 的時鐘比本機${WOTHER}" $D/dog51.log 5 && ok "K1(${SKEW}) 狗 51 也告警別台比本機${WOTHER}" ||
    bad "K1(${SKEW}) 狗 51 沒有告警（看 $D/dog51.log）"

  # ---------- K2 ----------
  ros2 service call /gcs/inject_task swarm_interfaces/srv/InjectTask \
    "{incident_id: 'k2_${SKEW}', revision: 1, platform: 2, required_capabilities: ['mobility_ground'], priority: 0,
      position: {x: 20.0, y: 0.0, z: 0.0}, value: 100.0, service_time_s: 120.0}" > $D/inject_k2.log 2>&1
  if wait_re "指派給 BT：[0-9A-F]{4}\\." $D/dog51.log 10; then
    sleep 20
    lost=$( (clean $D/dog50.log; clean $D/gcs.log) | grep -cE "持有者 agent 51 失聯|失聯接手|鄰居 51：不參與出價")
    stolen=$(clean $D/dog50.log | grep -cE "指派給 BT：[0-9A-F]{4}\\.")
    [ "$lost" -eq 0 ] && [ "$stolen" -eq 0 ] && ok "K2(${SKEW}) 狗 51 拿著 P0 任務 20 s：沒有被當成失聯、沒有被接手" ||
      bad "K2(${SKEW}) 失聯誤判 ${lost} 行、狗 50 接手 ${stolen} 次（看 $D/dog50.log、$D/gcs.log）"
  else
    bad "K2(${SKEW}) 狗 51 沒拿到任務（看 $D/dog51.log、$D/inject_k2.log）"
  fi

  # ---------- K3 ----------
  T0=$(date +%s.%N)
  ros2 service call /gcs/inject_task swarm_interfaces/srv/InjectTask \
    "{incident_id: 'k3_${SKEW}', revision: 1, platform: 2, required_capabilities: ['mobility_ground'], priority: 2,
      position: {x: -5.0, y: 0.0, z: 0.0}, value: 100.0, service_time_s: 600.0, expires_sec: 15.0}" > $D/inject_k3.log 2>&1
  TID=$(grep -o "task_id=[0-9]*" $D/inject_k3.log | head -1 | cut -d= -f2)
  if [ -n "$TID" ] && [ "$TID" != 0 ]; then
    END='過期（expires 到了）|已過期（建立者關閉'
    first_seen "$END" $D/gcs.log 30 > $D/k3_gcs.t &
    first_seen "$END" $D/dog50.log 30 > $D/k3_dog50.t &
    first_seen "$END" $D/dog51.log 30 > $D/k3_dog51.t &
    wait
    g=$(cat $D/k3_gcs.t); a=$(cat $D/k3_dog50.t); b=$(cat $D/k3_dog51.t)
    rel() { [ -n "$1" ] && awk -v t="$1" -v t0="$T0" 'BEGIN{printf "%.1f s", t - t0}' || echo "沒有"; }
    how51=$(clean $D/dog51.log | grep -oE "$END" | head -1)
    info "K3(${SKEW}) 注入後（主機時間）：閘道 $(rel "$g")、狗 50 $(rel "$a")、狗 51 $(rel "$b")（${how51:-—}）"
    if [ -n "$a" ] && [ -n "$b" ] && awk -v a="$a" -v b="$b" 'BEGIN{d=a-b; exit !(d < 5 && d > -5)}'; then
      ok "K3(${SKEW}) 兩隻狗都在 5 s 內停止出價／收到關閉"
    else
      bad "K3(${SKEW}) 過期沒有在兩隻狗上結束（看 $D/*.log）"
    fi
  else
    bad "K3(${SKEW}) 注入失敗（看 $D/inject_k3.log）"
  fi
  stop_all
done

echo "== $PASS PASS, $FAIL FAIL（log：$L）"
[ $FAIL -eq 0 ]

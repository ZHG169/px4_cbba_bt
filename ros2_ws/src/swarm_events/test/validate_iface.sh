#!/bin/bash
# PLN-2 九層檢查器（M2，2026-12-01；registry/api.md 2.1）的節點測試：指令 validate_task_spec＋event_manager 的 /gcs/validate，
# 不用閘道、BT，約 20 秒
#   V1 指令：api.md 第 4 節的入侵範例 → 結束碼 0、九層都 ok、requires_approval
#   V2 指令：狗第一步就 inspect → 結束碼 1、PRECONDITION_UNMET；狗 go_to 進高壓區 → NO_ENTRY_ZONE
#   V3 服務 /gcs/validate：同 V1 → ok True
#   V4 服務：fleet_state 只有沒喇叭的狗 → ok False、use_fallback、ROLE_NO_ROBOT
#   V5 回歸：展開器打開新的層之後，yard 的範本（入侵、火警、區域巡查、巡檢需求）照樣展開成功
# 用法（uav 或 gcs 容器裡，編譯完）：bash ros2_ws/src/swarm_events/test/validate_iface.sh；log 在 $OUT（預設 /tmp/cbba_validate）
# 和正在跑的節點隔離：ROS_DOMAIN_ID 89；節點名稱 valt_*，結束時只關自己開的
WS=$(cd "$(dirname "$0")/../../.." && pwd)
REPO=$(cd "$WS/.." && pwd)
source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-89}
L=${OUT:-/tmp/cbba_validate}; rm -rf "$L"; mkdir -p "$L"
REG=$REPO/registry
SITE=$REPO/site-config/yard
PASS=0; FAIL=0
ok()  { echo "PASS  $1"; PASS=$((PASS+1)); }
bad() { echo "FAIL  $1"; FAIL=$((FAIL+1)); }
stop_all() { pkill -f "__node:=valt_[a-z0-9]+( |$)" 2>/dev/null; sleep 1; }
trap stop_all EXIT

cat > $L/intrusion.json <<'EOF'
{"schema_version": "1.1", "priority": "P0", "expires_s": 600,
 "incident": {"event_id": "ev_1", "event_type": "perimeter_intrusion", "revision": 1, "location": {"x": -10.0, "y": 15.0}},
 "roles": [
  {"role": "aerial_overwatch", "platform": "uav", "required_capabilities": ["mobility_air", "rgb_camera"], "optional": true,
   "steps": [{"action": "go_to", "location": {"poi": "OBS_HV_A_AIR"}},
             {"action": "track", "object": "person:trk_88", "params": {"distance_m": 3.0, "duration_s": 30}},
             {"action": "return_to_dock"}]},
  {"role": "front", "platform": "quadruped", "required_capabilities": ["mobility_ground", "rgb_camera", "speaker"],
   "steps": [{"action": "go_to", "location": {"poi": "OBS_HV_A_FRONT"}},
             {"action": "inspect", "object": "person", "params": {"mode": "rgb", "duration_s": 5}},
             {"action": "speak", "params": {"template": "intrusion_warning"}}]},
  {"role": "rear", "platform": "quadruped", "required_capabilities": ["mobility_ground", "rgb_camera"],
   "steps": [{"action": "go_to", "location": {"poi": "OBS_HV_A_REAR"}}, {"action": "inspect", "object": "person"}]}],
 "coupling": {"precedence": [["aerial_overwatch", "front"]], "sync_window_s": 15},
 "fallback_template": "single_dog_verify"}
EOF
cat > $L/bad.json <<'EOF'
{"schema_version": "1.0", "priority": "P2", "roles": [
  {"role": "a", "platform": "quadruped", "steps": [{"action": "inspect"}]},
  {"role": "b", "platform": "quadruped", "steps": [{"action": "go_to", "location": {"x": -10.0, "y": 0.0}}]}]}
EOF

VAL="ros2 run swarm_cbba validate_task_spec --registry $REG --site $SITE"

# ---------- V1 ----------
$VAL $L/intrusion.json > $L/v1.json 2> $L/v1.err; rc=$?
if [ $rc -eq 0 ] && grep -q '"requires_approval":true' $L/v1.json && [ "$(grep -o '"ok":true' $L/v1.json | wc -l)" = "10" ]; then
  ok "V1 指令：入侵範例九層都過（要核准：實作還沒 field_verified）"
else
  bad "V1（結束碼 $rc，看 $L/v1.json、$L/v1.err）"
fi

# ---------- V2 ----------
$VAL $L/bad.json > $L/v2.json 2> $L/v2.err; rc=$?
if [ $rc -eq 1 ] && grep -q '"code":"PRECONDITION_UNMET","path":"roles\[0\].steps\[0\]"' $L/v2.json &&
  grep -q '"code":"NO_ENTRY_ZONE","path":"roles\[1\].steps\[0\].location"' $L/v2.json; then
  ok "V2 指令：inspect 前沒有 go_to → PRECONDITION_UNMET；狗進高壓區 → NO_ENTRY_ZONE"
else
  bad "V2（結束碼 $rc，看 $L/v2.json）"
fi

ros2 run swarm_events event_manager --ros-args -r __ns:=/gcs -r __node:=valt_events \
  -p registry_dir:=$REG -p site_dir:=$SITE > $L/events.log 2>&1 &
for i in $(seq 1 20); do ros2 service list 2>/dev/null | grep -q "^/gcs/validate$" && break; sleep 1; done

# validate 名稱 請求 JSON（不能有單引號）
validate() {
  ros2 service call /gcs/validate swarm_interfaces/srv/ValidateTaskSpec "{request: '$2'}" > $L/svc_$1.log 2>&1
}
resp() { sed -n '/^response:/,$p' $L/svc_$1.log; }
SPEC=$(tr -d '\n' < $L/intrusion.json)

# ---------- V3 ----------
validate v3 "$SPEC"
resp v3 | grep -q "ok=True" && ok "V3 服務 /gcs/validate：入侵範例 ok" || bad "V3（看 $L/svc_v3.log）"

# ---------- V4 ----------
validate v4 "{\"task_spec\": $SPEC, \"fleet_state\": [{\"id\": 50, \"available_capabilities\": [\"mobility_ground\", \"rgb_camera\"]}]}"
resp v4 | grep -q "ok=False" && resp v4 | grep -q '\\"use_fallback\\":true\|"use_fallback":true' &&
  resp v4 | grep -q 'ROLE_NO_ROBOT' &&
  ok "V4 服務：狗沒有喇叭 → ROLE_NO_ROBOT、use_fallback" || bad "V4（看 $L/svc_v4.log）"

# ---------- V5 ----------
expand() {
  ros2 service call /gcs/expand_incident swarm_interfaces/srv/ExpandIncident \
    "{event_id: '$1', event_type: '$2', location: {x: $3, y: $4, z: 0.0} $5}" > $L/expand_$1.log 2>&1
  sed -n '/^response:/,$p' $L/expand_$1.log | grep -q "ok=True"
}
fails=""
expand e1 perimeter_intrusion -20.0 8.0 || fails="$fails e1"
expand e2 perimeter_intrusion -10.0 15.0 || fails="$fails e2"
expand e3 fire 20.0 -25.0 || fails="$fails e3"
expand e4 fire -10.0 0.5 ", rule: 'zone_patrol'" || fails="$fails e4"
expand e5 inspection_request 0.0 8.0 || fails="$fails e5"
[ -z "$fails" ] && ok "V5 展開器（新的層打開）：入侵、火警、區域巡查、巡檢需求都展開成功" ||
  bad "V5 失敗：$fails（看 $L/expand_*.log）"

echo "== $PASS PASS, $FAIL FAIL（log：$L）"
[ $FAIL -eq 0 ]

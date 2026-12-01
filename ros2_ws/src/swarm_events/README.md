# swarm_events：地面站的事件流水線（使用說明）

偵測 → 事件 → 派遣 → 結案。跑在地面站（GCS），和閘道（不出價的 cbba_node，機號 200）一起用：

```
偵測器（固定監視器、機器人的相機）─ Detection ─► /gcs/detections ─► event_manager ─ inject_task ─► 閘道 ─► CBBA ─► 各台的 BT
                                                     │  L3 關聯（同一件事的偵測合併）
                                                     │  L2 累積（log-odds、遺忘）→ L4 VLM（介面，預設關）
                                                     │  L5 事件狀態機、派遣政策 → L6 範本展開（event_rules.yaml）＋檢查
閘道的回饋 assignments、task_closed、task_reports、fallback_request、task_orphaned、incident_updates、approvals ─► event_manager
event_manager ─► /gcs/incidents（事件狀態）、/gcs/operator_notices（給值班）
值班 ─► /gcs/resolve_incident（結案、誤報、判真、重新派遣）
```

設計與決定：`docs/l5_l6_plan.md`；和伯宇的 event_bridge 對齊：`docs/event_pipeline_unification.md`；
對外格式：`registry/api.md`。狗端（伯宇）怎麼接：`docs/dog_side_guide.md`。

## 1. 需要什麼

| 東西 | 從哪來 |
|---|---|
| 註冊表 `registry/` | repo 根目錄（事件類型、偵測器、動作、機隊、平台） |
| 場域 `site-config/<場域>/` | `zones.geojson`（區域、禁入）、`devices.csv`、`pois.csv`（觀察點）、`docks.csv`、`event_rules.yaml`（範本） |
| 閘道 | `swarm_cbba/cbba_node` 加 `cbba_gateway.yaml`，namespace `/gcs` |
| 套件 | `swarm_interfaces`（2.16.0）、`cbba_core`、`swarm_cbba`、`swarm_events`，同一版編譯 |

目前只有 yard（`site-config/yard`，模擬的變電所）；8F 還沒做。

## 2. 啟動（地面站，兩個 terminal）

```bash
source /opt/ros/jazzy/setup.bash && source ~/CBBA_BT/ros2_ws/install/setup.bash
REPO=~/CBBA_BT
CFG=$(ros2 pkg prefix swarm_cbba)/share/swarm_cbba/config

# terminal 1：閘道（機號 200，不出價；/gcs/inject_task、/gcs/assignments）
ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/gcs -r __node:=gcs_cbba_node --params-file $CFG/cbba_gateway.yaml \
  -p registry_dir:=$REPO/registry -p site_dir:=$REPO/site-config/yard

# terminal 2：事件管理（/gcs/detections → 事件 → 注入）
ros2 run swarm_events event_manager --ros-args -r __ns:=/gcs \
  -p registry_dir:=$REPO/registry -p site_dir:=$REPO/site-config/yard
#   伯宇的規則（每個事件 1 隻狗、站開 2.5 m、等值班看照片）：加 -p rules_file:=$REPO/site-config/yard/event_rules_boyu.yaml
#   要重開沿用事件：加 -p state_dir:=<目錄>
```

註冊表、場域、範本有錯時 event_manager **拒絕啟動**，會印出哪一份、哪一筆。

## 3. 話題與服務（namespace `/gcs`）

**輸入**

| 名稱 | 型別 | 誰發 | 說明 |
|---|---|---|---|
| `detections` | `swarm_interfaces/Detection` | 固定攝影機直接發；機器人的偵測經各台 cbba_node → 閘道轉發 | `detector`、`label` 要和 `event_types.yaml` 的偵測器一致；有位置就填 `position`（map ENU）。**要連續送**（像真的偵測器，每秒幾筆）：事件要分數 ≥ θ_on 持續 `min_duration_s` 才派遣，超過 1 s 沒新偵測就開始遺忘 |
| `assignments`、`task_closed`、`task_reports`、`fallback_request`、`task_orphaned`、`incident_updates`、`approvals`、`agent_presence` | | 閘道 | 角色進度、完成、失敗、降級、定位、核准、到場；不用手動送 |
| `vlm_result` | `VlmResult` | VLM（還沒有） | `vlm_enabled` 預設關 |

**輸出**

| 名稱 | 型別 | 說明 |
|---|---|---|
| `incidents` | `swarm_interfaces/EventIncident` | 事件狀態（內容變了才發，transient_local）：CANDIDATE → CONFIRMED／NEEDS_CHECK → DISPATCHED → ON_SITE → EXECUTING → AWAITING_REVIEW → RESOLVED；另外 FALSE_ALARM、ESCALATED、MERGED、EXPIRED；各角色的狀態、task_id |
| `operator_notices` | `std_msgs/String` | 給值班的通知（升級、到不了、等判斷…） |
| `cancel_task` | `Task` | 事件結束時取消還開著的角色（閘道收） |
| `vlm_request` | `VlmRequest` | 要 VLM 判讀時 |

**服務**

| 名稱 | 型別 | 用途 |
|---|---|---|
| `resolve_incident` | `ResolveIncident` | 值班判定：`verdict` 0 結案、1 誤報（同一處冷卻 `false_alarm_cooldown_s`）、2 判真（到場後才能判）、3 重新派遣（AWAITING_REVIEW 時）；`operator_name` 必填 |
| `expand_incident` | `ExpandIncident` | 只回傳規劃結果（角色、位置、TaskSpec），**不注入**；試範本用 |
| `validate` | `ValidateTaskSpec` | 九層檢查器（`registry/api.md` 2.1）：注入前檢查一份 TaskSpec |

任務核准（要核准的事件類型）由閘道處理：`/gcs/approve_task`，狀態看 `/gcs/approvals`。

## 4. 參數（常用的）

| 參數 | 預設 | 說明 |
|---|---|---|
| `registry_dir`、`site_dir` | 必填 | 和閘道同一份 |
| `rules_file` | `<site_dir>/event_rules.yaml` | 範本；伯宇的規則用 `event_rules_boyu.yaml` |
| `auto_dispatch` | true | false = 只判斷、不注入，派遣交給值班 |
| `vlm_enabled` | false | 沒有 VLM 時直接用 L2 的信心 |
| `state_dir` | 空 | 存事件狀態、`incidents.log`，重開沿用 |
| `on_hours_start`／`on_hours_end` | 8／18 | 上班時段（區域的 `restricted_hours`、事件的 `time_rule`）；兩個都 0 = 永遠算下班 |
| `zone_clearance_m` | 0.8 | 站位、安全錨點離禁區邊線至少多遠（要和 Nav2 禁區層的膨脹一致） |
| `retarget_m` | 3.0 | 目標移動超過這麼多才改版重派（小位移不重新拍賣） |
| `false_alarm_cooldown_s` | 300 | 誤報後同一處多久不再派 |
| `max_unreachable` | 2 | 同一事件的狗到不了幾次就升級、不再派 |
| `upgrade_on_real` | false | 判真時要不要加派完整範本 |
| `storm_max_per_zone` | 3 | 同一區同時派遣的事件上限，超過合併成區域巡查（0 = 不合併） |
| `approval_event_types` | [] | 這些事件類型一律要值班核准 |

全部參數與意義在 `src/event_manager_node.cpp` 開頭。

## 5. 範本（`site-config/<場域>/event_rules.yaml`）

一條規則 = 一組角色。每個角色寫平台（uav、quadruped、any）、需要的能力、位置（事件＋偏移、觀察點、設備、區域）、
steps（2-1b 的通用動作：go_to、inspect、patrol、track、speak、wait、return_to_dock、alert_operator）、協同（precedence、sync、
optional、all_or_nothing、distinct）。事件類型的 `default_rule` 決定用哪一條；中信心用 `single_dog_verify`。

改範本後先試展開，不會注入：

```bash
ros2 service call /gcs/expand_incident swarm_interfaces/srv/ExpandIncident \
  "{event_id: 'try1', event_type: 'fire', location: {x: 20.0, y: -25.0, z: 0.0}}"
```

或用九層檢查器檢查一份手寫的 TaskSpec（不用起 ROS）：

```bash
ros2 run swarm_cbba validate_task_spec --registry ~/CBBA_BT/registry --site ~/CBBA_BT/site-config/yard spec.json
```

## 6. 手動試一次

event_manager＋閘道＋一隻狗的 cbba_node（假的 robot_state 用 `participate:=always`）就能看到派遣：

```bash
# 連續送 20 筆火的偵測（每秒 2 筆）
ros2 topic pub -r 2 -t 20 /gcs/detections swarm_interfaces/msg/Detection \
  "{detector: apriltag_fire, label: fire, score: 0.95, source: 'fixed_camera:cam_s', position_valid: true,
    position: {x: 20.0, y: -25.0, z: 0.0}}"
ros2 topic echo /gcs/incidents          # CONFIRMED → DISPATCHED…
ros2 topic echo /v60/current_task       # 狗收到的角色任務（spec 是 steps）
# 值班結案
ros2 service call /gcs/resolve_incident swarm_interfaces/srv/ResolveIncident \
  "{event_id: '<incidents 的 event_id>', verdict: 0, operator_name: 'me'}"
```

## 7. 附的工具（`ros2 run swarm_events …`）

| 指令 | 說明 |
|---|---|
| `watch_to_detection.py` | 伯宇的相機（`/intruder_watch/detections`，每一拍的框）→ `Detection` → `/gcs/detections`。參數 `in_topic`、`out_topic`、`floor` |
| `zones_to_keepout.py <zones.geojson> --out <名稱> [--platform quadruped] [--resolution 0.1] [--margin 0.3]` | 禁區 → Nav2 KeepoutFilter 的遮罩（pgm、yaml）＋要加進 Nav2 參數的片段 |

## 8. 測試

| 測試 | 指令 |
|---|---|
| 單元 | `test_expander`、`test_incident_manager`、`test_presence`（`colcon test --packages-select swarm_events`） |
| 節點 | `test/expand_iface.sh`（展開）、`test/incident_iface.sh`（事件狀態機）、`test/watch_iface.sh`（伯宇的相機轉換）、`test/validate_iface.sh`（九層檢查器）、`test/dog_bt_iface.sh`（接伯宇的真 BT） |
| 整合 | `python3 docker/itest/itest.py group --dogs 3 --kill-existing`（31 項）；`docker/itest/run_m1_demo.sh`（PX4 SITL＋真 BT） |

節點測試各自用不同的 `ROS_DOMAIN_ID`，不會干擾正在跑的節點。

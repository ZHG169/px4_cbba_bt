# 無人機端：uav_adapter 與 BT 改走 Action（2-1b M1 第二步）

> 2026-11-26 整理。M1 里程碑（12/4）：UAV 在 SITL 經 uav_adapter 完成 go_to、patrol、inspect、track、return_to_dock（可取消、有回饋）。
> 第一步已完成（commit `9fc15ab`）；第二步照**做法 A**（使用者 11/26 定），**11/26 寫好、測過**（單元＋SITL `uav_bt_sitl.sh` S1～S8 共 19 項）；
> 接著是 itest `uav`、`demo` 改成新流程（3.4），第三步 patrol、track 之後。

## 1. 架構（使用者 11/26 定：A，獨立節點）

```
cbba_node ─current_task（spec 的 steps）→ 無人機 BT（ExecuteSteps）─/uavN/execute_step（ExecuteStep.action）→ uav_adapter ─→ PX4
          ←task_result、task_progress ──┘                          ←feedback、result ───────┘      │
                                                                   /uavN/detection（看到火）←──────┘ → cbba_node → 閘道 → event_manager
```

| 誰 | 負責 |
|---|---|
| **uav_adapter**（`uav_px4_bt/uav_adapter`） | **唯一控制 PX4 的程式**：起飛、降落、避碰（路權、VO、二階 CBF）、待命（飛回起降點上空）、低電量返航、被接管偵測；執行一步；看到火發 Detection |
| **無人機 BT**（`uav_task_manager_node`，伯宇骨架） | 這一步做什麼：讀 `current_task.spec`、依序呼叫 adapter、看 `teammates` 的 gate、回報 `task_progress` 與 `task_result`；平板接管、急停、哨兵（換任務立刻中斷） |
| 狗端對照 | 狗的 BT 呼叫 Nav2（走路）、雲台（拍照）；無人機的 BT 呼叫 adapter。實機換成 Node-RED（`/MAV1/api/*`）時只換 adapter 的後端，BT 不用改 |

**和現在不同**：BT 不再直接送 PX4 的 setpoint（`Px4Platform` 從 BT 移到 adapter）。**adapter 和舊的 BT 不能同時跑**（都送 setpoint）；第二步改完之後兩個一起跑。

## 2. 第一步：uav_adapter（11/26 完成）

程式：`include/uav_px4_bt/step_executor.hpp`、`src/step_executor.cpp`（`UavStepExecutor`，不依賴 ROS）、`src/uav_adapter_node.cpp`；
飛行層 `skeleton/uav_flight.hpp`（降落、降落後停在地上）、`Px4Platform::requestLand`、`requestOffboardMode`。

### 2.1 介面

| 話題／Action | 方向 | 說明 |
|---|---|---|
| `/uavN/execute_step`（`swarm_interfaces/ExecuteStep`） | BT → adapter | 一次一個 goal；新的取代舊的（舊的 ABORTED、detail「被新的 goal 取代」）；可取消（CANCELED） |
| feedback | adapter → BT | `phase`（takeoff、moving、capturing、waiting、landing）、`progress` 0～1、`platform_state`（LANDED／AIRBORNE／EMERGENCY）、位姿；每 0.5 s |
| result | adapter → BT | `status`（0 成功、1 失敗、2 取消、3 逾時）、`failure_code`、`findings_json`、`detail` |
| `/uavN/detection`（`swarm_interfaces/Detection`） | adapter → cbba_node | 看到火（tag 101，confidence ≥ 0.85、5 張）；同一個火（3 m 內）只送一次；detector `apriltag_fire` |

`location_json` 只收座標（`{"x", "y"[, "z"]}`）；觀察點、設備、區域由閘道的展開器換成座標。`return_to_dock` 的 `{"dock": id}` 收下不用（回第一次起飛的位置）。

### 2.2 動作

| 動作 | 行為 | 參數 |
|---|---|---|
| go_to | 飛到 location 正上方，到 `reach_tolerance` 內成功 | `altitude_m`（沒給用巡檢高度）；`standoff_m` 是地面載具的，收下不用 |
| inspect | 沒到 location 先飛過去；懸停 `duration_s`，看到的火記進 findings | `duration_s`（預設 5）、`mode` 只收 rgb |
| wait | 原地懸停（在地上就在地上等） | `duration_s`（預設 5） |
| return_to_dock | 飛回起降點上空 → PX4 原地降落 → 落地成功，之後停在地上 | — |
| 其他（patrol、track…） | 拒絕 `E_PRECONDITION`（第三步） | |

### 2.3 平台狀態與失敗碼

| 情況 | 結果 |
|---|---|
| LANDED 時收到要飛的步驟 | 自動起飛（平台內部步驟）；自己降落過的話先切 offboard 模式（PX4 落地後停在 Land 模式，起飛前檢查不過；11/26 SITL 發現） |
| 執行中低電量（≤ `min_battery`）→ PX4 返航 | 失敗 `E_LOW_BATTERY`；之後新的步驟都拒絕 |
| 執行中被接管（遙控器、地面站切模式）、PX4 失效保護 | 失敗 `E_SAFETY_STOP` |
| 超過時限（goal 的 deadline；沒給時依距離估） | 逾時 `E_TIMEOUT` |
| 參數不合法、不支援的動作、go_to 沒有 location | 拒絕 `E_PRECONDITION` |

### 2.4 測試

- 單元：`test_step_executor`（6 項：自動起飛、inspect 與火、取消與取代、降落後停在地上再起飛〔含 Land 模式〕、拒絕與低電量、逾時）；回歸 `test_skeleton`、`test_tree`。
- SITL 手動（`fire_site`，火 tag 101 在 (14, −6)）：uav1 容器 `CBBA_SPEED=2.0 EXECUTOR=adapter cbba_uav.sh`；sim 容器 `CBBA_WORLD=fire_site px4_sitl.sh 1`、`gz_bridge.sh`；
  再用 `ros2 action send_goal --feedback /uav1/execute_step swarm_interfaces/action/ExecuteStep "{…}"` 依序測：
  ① go_to (5, 5) ② inspect (14, −6)、`duration_s` 5（findings 有火、`/uav1/detection` 一筆）③ wait 30 s 按 Ctrl+C（CANCELED）
  ④ wait 中另一個終端下 go_to（舊的 ABORTED「被新的 goal 取代」）⑤ return_to_dock（降落、停在地上）⑥ 地上再 go_to（自動起飛）
  ⑦ patrol（拒絕 E_PRECONDITION）。**11/26 全部通過。**

## 3. 第二步：BT 改成呼叫 adapter（做法 A）

### 3.1 BT 要改的

| 項目 | 現在 | 改成 |
|---|---|---|
| 控制 PX4 | BT 用 `Px4Platform` 送 setpoint；`UavFlight` 在 BT 裡（起飛、待命、返航） | **全部移到 adapter**；BT 只用 ROS（current_task、Action、task_result、task_progress） |
| 葉節點 | `NavigateTo`（CPF＋避碰飛過去）、`AirRecon`（懸停、認 tag、火警流程） | **一個通用的 Action client 葉節點 `ExecuteStep`**：把這一步的 action、location、params 送給 adapter，等結果；RUNNING 時被哨兵 halt → 取消 goal（照狗的 `GoTo` 對 Nav2 的寫法） |
| 新型任務（spec 有 steps） | 不支援（無人機 BT 只會舊型） | 照 steps 依序執行；每一步 `wait_for` 的 gate 看 `teammates`（沒開 → 停住，`task_progress` 發 BLOCKED，不計逾時）；`sync` 會合點到了發 ARRIVED_WAITING |
| 舊型任務（spec 空，AIR_RECON） | NavigateTo → AirRecon（懸停 duration、看到火建地面任務、懸停監控到地面任務結束） | **轉成 steps**：`go_to`（任務位置）→ `inspect`（`duration_s` = 任務的 duration）。看到火**只發 Detection**（adapter 做），不建地面任務、不懸停監控 |
| `task_progress` | 沒有 | **BT 直接發**（和狗一樣，使用者 11/26）：第一步 go_to 開始 = EN_ROUTE、做完 = ARRIVED（`arrived`）、第一個非移動的步驟開始 = EXECUTING（`started`）、inspect 做完加 `has_observation`、gate 沒開 = BLOCKED |
| `task_result` | 骨架的 ReportTaskResult | 照舊；失敗時 `failure_code` 照 adapter 的結果（E_*），cbba_node 依它決定排除與 TASK_RELEASE 的原因 |
| `bt_mode`（robot_state 的 mode） | BT 依 `UavFlight` 的階段：起飛完成 AUTO；地上、爬升中、被接管、返航 MANUAL | 依 adapter 的平台狀態（見 3.2）＋BT 自己的平板接管、急停 |
| 平板接管（`manual_override`） | BT 自己飛去指定點懸停 | 交還手上的 CBBA 任務（PREEMPTED_BY_MANUAL）→ 對 adapter 下 `go_to` ＋ `wait`（duration_sec） |
| 急停（`/uavN/emergency_stop`） | 樹 halt、原地懸停 | 樹 halt（取消 adapter 的 goal）→ 對 adapter 下 `wait`（很長）原地懸停；解除時取消 |

### 3.2 adapter 要補的

| 項目 | 原因 |
|---|---|
| 發 `/uavN/platform_state`（平台狀態＋原因，定期、變化時立刻）**11/26 完成**：std_msgs/String（JSON `{"state","failure_code","detail","phase","busy"}`）、transient_local、每 `platform_state_period` 1 s＋state／原因／busy 變化時；`UavStepExecutor::emergencyCode()`／`emergencyDetail()` | BT 沒有 goal 的時候也要知道平台狀態（決定 `bt_mode`、要不要交還任務）；feedback 只在 goal 執行中才有 |
| 待命時的行為不變 | 沒有 goal 時照 `UavFlight` 待命（`return_home_delay` 後飛回起降點上空）；看到火照樣只發 Detection |

### 3.3 要你決定的

| # | 問題 | 建議 |
|---|---|---|
| 1 | 停在地上（LANDED）時要不要出價（`bt_mode` AUTO）？ | **要**：要飛的步驟會自動起飛。EMERGENCY、平板接管、急停才 MANUAL／ESTOP |
| 2 | 舊型火警流程（懸停監控到狗處理完）拿掉 | 照 11/15 的決定：無人機只回報偵測；「空中盯火」改由 event_manager 的 `fire_response` 範本的 `aerial_overwatch` 角色（optional）派給無人機 |
| 3 | 舊型任務以後還要不要支援 | 第二步先保留（轉成 go_to＋inspect），M3 前拿掉 `new_task`（照 M0 合約） |

**使用者 11/26 的回覆**：
1. 同意 LANDED 也出價。不加新的 mode（RobotState 照舊 AUTO／MANUAL／ESTOP）：BT 依 adapter 的 `platform_state` 換算，LANDED、AIRBORNE → AUTO，EMERGENCY（低電量返航後鎖住、被接管、失效保護）→ MANUAL。
2. 拿掉舊的懸停盯火流程。**火由任何 agent（無人機、狗的相機）或場景的固定監視器看到都發 Detection**，同一條路徑（閘道 → event_manager → fire_response）；
   itest 要加模擬的固定監視器（看到範圍內的火就發 detection，source kind fixed_camera）。舊的 `task_executor`（`EXECUTOR=task_executor`）一起刪。
3. **第二步不再支援舊型任務**：spec 空的回 `BAD_SPEC`（PERMANENT，和狗一樣）；`uav`、`demo` 的 itest 改成閘道注入新型任務（G、M、T 都帶 steps）。
   備用 BT `uav_bt_node`（`EXECUTOR=bt`）一起刪掉（只會舊型任務，和 adapter 搶 PX4）。

### 3.3b 實作（11/26 寫好、測過）

| 項目 | 內容 |
|---|---|
| 葉節點 | `skeleton/step_leaves.hpp`：`ExecuteStep`（看 gate → 送 goal → 等結果；halt 取消 goal；發 task_progress：go_to 開始 EN_ROUTE、做完 ARRIVED＋arrived、其他步驟開始 EXECUTING＋started、inspect 做完＋has_observation、gate 沒開 BLOCKED／會合點 ARRIVED_WAITING）、`HandleStepFailure`（一步失敗 = 任務失敗，detail 開頭是失敗碼；接管改成 PREEMPTED_BY_MANUAL）、`makeSpecWaypoint`（spec 的 steps → 外部點；go_to、inspect 沒寫 location 用任務位置）、`makeManualWaypoint`（go_to＋wait）。ROS 經 `StepPort` 注入 |
| 樹 | `trees/uav_mission.xml`：哨兵、佇列照舊；`RunTaskSteps` = LoadTasks → LoopTask（report_result → ReportTaskResult，其他 → ExecuteStep），失敗 → HandleStepFailure |
| node | `uav_task_manager_node.cpp` 重寫：不碰 PX4；`RosStepPort`（Action client、teammates 的 gate、task_progress 里程碑累積）；`/uavN/platform_state` 換算 mode（沒收到 3 s = MANUAL）；spec 空 → `E_PRECONDITION BAD_SPEC`；新 revision 從手上那一步照新 steps 重做；急停對 adapter 下長時間 wait 原地懸停；task_result 的 failure_code 從 detail 拆 |
| 刪掉 | `uav_bt_node`（備用 BT）、`main_uav_tree.xml`、`test_tree`、`skeleton/uav_leaves.hpp`（NavigateTo、AirRecon）、`bt_nodes.cpp` 的備用 BT 節點（UavContext 留給 adapter）、`external_task.hpp` 的 `makeExternalWaypoint`、`px4_waypoint_node/task_executor` |
| 啟動 | `cbba_uav.sh`：`EXECUTOR=task_manager`（預設）= adapter ＋ BT ＋ 火警偵測；`adapter` = 只有 adapter；`bt`、`task_executor` 拿掉。itest `--executor` 改成 task_manager／adapter |
| 單元 | `test_skeleton`：BT 的部分換成 `SpecWaypoint`（5 項）＋ `StepTreeTest`（11 項，假的 port）；UavFlight 的測試不動。11/26 通過 |
| SITL | `uav_px4_bt/test/uav_bt_sitl.sh`（uav1 容器跑，閘道也起在 uav1；`fire_site`、`CBBA_SPEED=2.0`）：S1 go_to → inspect 火點（進度、Detection）、S2 舊型 E_PRECONDITION、S3 取消、S4 改版、S5 return_to_dock（LANDED 仍 AUTO）、S6 地上自動起飛、S7 人工指派、S8 急停。**11/26 19 項全過** |
| 還沒做 | adapter 的 Px4Platform 還會建 task_result、new_task 的 publisher（不用，之後清）；UavFlight 的待命看火（adapter 關掉）程式還在 |

**注意：itest `uav`、`demo` 在第 4 步改完之前會失敗**（它們注入的是舊型任務，BT 現在回 E_PRECONDITION）。

### 3.4 對現有 itest 的影響

舊型流程「無人機看到火 → 自己建地面任務 → 懸停監控」拿掉後，**沒有閘道、event_manager 的 itest 不會再有地面任務**：

| itest | 受影響的項目 | 要改成 |
|---|---|---|
| `uav`（U1～U6） | U3「火警：到達後建立地面處置任務」、U6 | 起閘道＋event_manager：U3 改成「到達後發 Detection → 事件派 fire_response」 |
| `demo`（D1～D7） | D2～D4（看到火 → 地面任務 → 狗處理 → 無人機監控到狗處理完） | 起閘道＋event_manager（範本用 `event_rules.yaml` 或 `event_rules_boyu.yaml`）；D4 改成「事件 AWAITING_REVIEW」或 `aerial_overwatch` 角色 |
| `comm`、`loss`、`group` | 不受影響（不跑真的無人機 BT） | — |
| `cbba_uav.sh` | `EXECUTOR=task_manager` 要同時起 adapter | `task_manager` 改成「adapter ＋ BT」；`EXECUTOR=adapter` 保留給只測 adapter |

### 3.5 測試計畫

1. 單元：`ExecuteStep` 葉節點（假的 Action server）：依序執行、哨兵 halt 時取消、失敗碼傳到 task_result、gate 沒開停住、舊型任務轉 steps。
2. SITL 手動：閘道注入新型任務（`inject_task` 帶 spec）→ 無人機 BT → adapter 執行 → `task_progress` → 完成。
3. itest：照 3.4 改 `uav`、`demo`；新增「UAV＋閘道＋event_manager」的火警流程（UAV 發 Detection → 事件 → 地面角色給狗、空中角色給 UAV）。

## 4. 第三步：patrol、track（之後）

- patrol：`waypoints` 依序飛、`loops` 圈；`area`（區域巡查）用區域的外框產生航點。
- track：SITL 跟一隻狗（`object` = 狗的機號）；狗的位置從閘道或本機 cbba_node 的 `agent_presence`（無人機的 cbba_node 打開 `publish_agent_presence`）；實機改跟 Detection 的 track_id。
- 之後：Node-RED 後端（M4，`/MAV1/api/*`）只換 adapter 裡的平台實作，介面不變。

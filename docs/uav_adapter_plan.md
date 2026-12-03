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

### 3.4b itest 的改法（11/26 寫好、待測）

| 項目 | 內容 |
|---|---|
| adapter 的偵測 | 看得到的火每 `detection_period`（0.5 s）送一次 Detection（track_id = tag），log 只印第一次：event_manager 要「持續 5 s」的串流才成立火警事件，只送一次會消退。`test_step_executor` 的 inspect 測試改成檢查串流 |
| `GcsPipeline`（itest.py） | cbba_gcs 起閘道（`group.gateway_start`）＋event_manager（`pipeline.events_start`，不開 VLM）；`air_task` 注入巡檢點（go_to → inspect）、`cancel`、讀 `/gcs/detections`、`/gcs/incidents`、`/gcs/task_orphaned` |
| `uav`（U0～U6） | U0 閘道＋event_manager 上線；任務全部由閘道注入；**U3 改成「看到火 → Detection → event_manager 派 fire_response」**（偵測筆數、位置誤差、事件狀態與角色；這組沒有狗，派出的角色測完取消）；U4 誘餌：沒有火的偵測、沒有火警事件 |
| `demo` | G、T 由閘道注入；火不論誰看到都只送偵測：無人機（adapter）、狗（`dog_watch` 改成用狗的身分送偵測串流）、**固定監視器**（`fixed_camera.py` 在 cbba_gcs，`demo.fixed_cameras`，yard 預設 `cam_n` (−10, 22)、`cam_s` (20, −22)、半徑 15 m）；`pipeline_watch` 把 event_manager 派的地面角色轉寫成 events.jsonl 的 new_task（發現者 = 最早的偵測），D2、D3、動畫照舊；**D4 改成「fire_response 的空中監看角色由無人機完成（或 optional 被略過）」**；結束條件多等空中監看做完。舊的「發現的那台懸停監控到狗處理完」、side 模式的轉向檢查拿掉 |

### 3.4c 無人機的例行巡邏（11/26 寫好、待測；使用者：G1～G3 改成三台固定巡邏，有任務時切換）

| 項目 | 內容 |
|---|---|
| BT | 參數 `patrol_file`（YAML：`points` [[x, y]…] 或 [{name, x, y}…]、`dwell_s`、`altitude_m`）、`patrol_start`（預設依機號錯開）、`patrol_backoff_s`（5）。沒有任務時照路線巡，每點 go_to → inspect（交給 adapter，task_id 0，不回報、不發進度），走完一輪從頭；CBBA 任務、人工指派照骨架插隊（被打斷的點放回後面），做完接著巡。巡邏點一般失敗跳過；E_LOW_BATTERY／E_SAFETY_STOP／E_COMM 中止這一輪，等 backoff 後從中止的點接著巡。**急停解除、被接管後切回、adapter 恢復時自動接著巡**（狗要 /start_mission）；低電量返航後平台鎖住，不再巡。只有巡邏的一輪不印整份報告 |
| 啟動 | `cbba_uav.sh` 的 `PATROL_FILE` → BT 的 `patrol_file` |
| 單元 | `test_skeleton`：`PatrolPointIsGoToThenInspect`、`PatrolRunsQuietlyAndTaskInterruptsThenResumes`、`PatrolPointFailureSkipsButPlatformStopAbortsRound` |
| itest demo | `demo.routine_patrol`（預設 true）：寫 `uav_patrol.yaml`（G1 → G2 → G3，三台共用、起點錯開）；G1～G3 不再建成 CBBA 任務（情境檔裡的也跳過）；人工指派的 busy 包含巡邏中的；**D5 改成「三台巡 G1～G3，有任務時切換、做完接著巡」**（不再等回起飛點）；M2 改成新流程的說明 |

### 3.4d 巡邏點預約（11/27 完成：單元＋demo `20261127_163524_demo` D7 1.21 m、D5 PASS；D7 的修正，使用者的結論一）

D7（`20261127_002554_demo`）：uav2、uav3 同時停在 G2 上空、0.75 m。原因是三台共用 G1 → G2 → G3，被任務打斷的回來從被打斷的點接著巡，
起點錯開的間隔就消失了——是巡邏恢復的問題，不是 CBBA 分配錯誤。

| 項目 | 內容 |
|---|---|
| 位置廣播 `flight_beacon` | 版本 2、46 B：最後加 `patrol_goal`（點名的 FNV-1a 16 位元 `patrolPointId`，0 = 沒有）、`patrol_hold`（預約還剩幾秒，0.1 s 單位；用剩下的時間，不用對時）；照樣收版本 1（42 B，沒有預約）。`NeighborTable::reservations` |
| adapter | 收 `/uavN/patrol_goal`（BT，JSON `{point, hold_s}`）放進位置廣播；`/uavN/patrol_reservations`（別台還沒到期的預約，每 0.5 s） |
| BT | 一次只載入一個巡邏點；`pickPatrolPoint`：從下一個點起找沒被別台預約的；手上的巡邏點每 1 s 續約（`patrol_hold_s` 5 s 後到期）；`patrolConflict`：同時預約同一點 → 機號大的讓、halt、改選下一個；全部被預約 → 原地 `wait` `patrol_wait_s`（3 s）再選；任務插隊時被打斷的巡邏點丟掉（`dropQueuedPatrol`），做完重新選；點失敗、跳過時換下一個點（不一直重試同一點） |
| 單元 | `test_flight_beacon`（版本 2 往返、到期、版本 1 相容）、`test_skeleton`（`PatrolReservation` 2 項） |
| 驗收（重跑 demo） | D7 最近距離 ≥ 0.9 m；D5 任務中斷後重新加入巡邏；不會長時間停住 |

跨任務的空間排程（使用者的結論二：Planner 候選站位、TaskSpec `location`、Gateway 時空衝突、`spatial_mutex_group`、`TaskProgress.WAITING_FOR_SPACE`）列為下一階段，D7 通過後另外用「兩個不同類型、位置接近、時間重疊的正式任務」建測試。

### 3.4e demo 的影片改用 group 的版面（11/27，使用者）

`demo.mp4` 改由 `animate_group.py` 畫（左地圖卡、右任務卡＋相關 Agent、檢查點列、片頭、結果頁）。demo 結束時
`DemoSuite.write_group_video` 把資料轉成 group 的格式放在 `group_video/`：狗的 `dog`／`dog_assigned` 改寫成 `pos`／`assigned`、
mode 變化 → `body_mode`、每個火第一筆偵測 → 偵測標記（固定監視器標監視器 id）、任務（CBBA 任務 P1、fire_response 的地面／空中角色 P0、
人工指派）、檢查點（D2、D3、D1 照實際時刻，其他在結尾）、`node_*.log`（出價表）。`animate_group.py` 讀 `group_plan.json` 的 `video`
（片頭、場景、項目名稱、結果頁）；沒有時照舊是 group 的內容。舊的 `animate_demo.py` 不再呼叫（檔案留著）。

### 3.4f demo 照新流程重整（11/28，使用者看 `20261127_213250_demo` 影片後的五點；寫好、待測）

**定位（使用者 11/29）**：`scenarios/patrol_events.json` 是 **M1 的驗收 demo**。M1 的條件（adapter 的五個動作、可取消、有回饋）已由
`uav_bt_sitl.sh`、`uav_m1_sitl.sh` 驗過；demo 會跟著改，是因為**任務行為改了**（例行巡邏、任務經規劃器、事件派角色、
optional 角色由執行者結束、站位由規劃器算），驗收要看改完之後的整套行為在 Gazebo＋PX4＋狗 BT 上成立。舊的 `assign_random`
留著（照舊流程設計，不再當驗收用）。

| # | 問題 | 做法 |
|---|---|---|
| 1 | 無人機巡邏照狗：每台固定路線；G1～G3 被重複注入成 CBBA 任務（bug） | `worlds.yard.uav_patrol`：uav1 西 G1→W2→W3、uav2 南 G2→S2→S3、uav3 北 G3→N2→N3；itest 寫 `uav_patrol_<機號>.yaml`（`start: 0`），`cbba_uav.sh` 的 `PATROL_FILE` 把 `{id}` 換成機號；情境檔裡是巡邏點的任務照名稱跳過；D5 看每台自己的路線 |
| 2 | 空中監看結束記成 skipped | 閘道 O3：有正式指派的 optional 角色等執行者自己做完（`optional_finish_grace_s` 30 s 後才略過）；無人機 BT 從 teammates 看到必要角色都 DONE 就結束、回報成功；fire_response 空中監看 inspect 10 → 60 s（盯到狗做完） |
| 3 | 狗走進禁區（站位由狗 BT 退 standoff 算） | 展開器 `standPoint` 算站位寫進 `go_to.location`、拿掉 `standoff_m`（`l5_l6_plan.md` 4.9）；ros_bridge 的假身體照 go_to.location 走；Nav2 keepout 列為對接清單第 7 項 |
| 4 | 影片右下角 Agent 狀態不變（沒有 Manual、Executing、Waiting） | ros_bridge 多記 `task_progress`（狗也記）、無人機的 `robot_state` mode、`patrol_goal`；轉換時補 teammates、進度 → 到場、mode → Manual、巡邏點 → 新狀態 Patrolling（狗的巡邏點讀狗 BT 的 log） |
| 5 | 情境照舊流程（任務沒經過規劃器、只有火） | 新情境 `scenarios/patrol_events.json`：巡檢需求 I1～I3（新事件類型 `inspection_request`＋偵測器 `operator_request`〔source kind `operator`〕＋範本 `inspection_point`〔不限平台〕：`fixed_camera.py` 送需求 → event_manager → 規劃器 → 閘道）、火 F1、入侵者 P1（Z_HV_A 裡走，`cam_n` 看到 → `perimeter_intrusion`）、人工指派 M1（照舊 ManualOverride）。`fixed_camera.py` 改成讀現場狀態 `world_now.json`（火、人、需求）。新檢查 D8（巡檢需求經規劃器做完）、D9（入侵 → 狗到場、無人機追蹤）；D1 只在有直接注入的任務時檢查 |

順帶補的：入侵範本前後包夾的狗要等無人機宣告 `target_localized`——無人機 BT 在 track 成功後用 findings 的目標位置送
`incident_update`（`declares_localized`）；展開器也替 track 填 location（目標最後出現的位置，adapter 沒有目標來源會拒絕）。

### 3.5 測試計畫

1. 單元：`ExecuteStep` 葉節點（假的 Action server）：依序執行、哨兵 halt 時取消、失敗碼傳到 task_result、gate 沒開停住、舊型任務轉 steps。
2. SITL 手動：閘道注入新型任務（`inject_task` 帶 spec）→ 無人機 BT → adapter 執行 → `task_progress` → 完成。
3. itest：照 3.4 改 `uav`、`demo`；新增「UAV＋閘道＋event_manager」的火警流程（UAV 發 Detection → 事件 → 地面角色給狗、空中角色給 UAV）。

## 4. 第三步：patrol、track（11/27 完成：單元＋SITL `uav_m1_sitl.sh` P1～P3、T1～T3）

| 動作 | 做法 |
|---|---|
| patrol | `params.waypoints`（[[x, y]…] 或 [{x, y}…]）或 `params.area`（adapter 的 `zones_file`，預設環境變數 `CBBA_SITE_DIR`/zones.geojson；區域的頂點當航點，同假 adapter）；`loops` 圈（預設 1）；每點到了就下一點、不停留；進度 = 已到的點數 / 全部 |
| track | 目標：object `agent:<機號>`（鄰機在 CBBA 的位置：本機 cbba_node 的 `/uavN/agent_presence`，`cbba_uav.yaml` 打開 `publish_agent_presence`；SITL 跟一隻狗）或 location（目標最後出現的位置，位置更新靠閘道改版、BT 重送這一步）。停在目標旁 `distance_m`（預設 2）、巡檢高度；第一次到位（1.5 m 內）算鎖定，鎖定後 `duration_s`（預設 30）成功（findings `{"kind":"track",…}`）；目標位置 `track_lost_s`（5 s）沒有更新 → `E_TARGET_LOST` |
| BT | track 成功回報 `target_locked`、`has_observation` |
| 單元 | `test_step_executor`：`PatrolFliesWaypointsForLoops`、`TrackFollowsMovingAgentThenLosesIt` |
| SITL | `uav_px4_bt/test/uav_m1_sitl.sh`（P1～P3、T1～T3；假狗機號 60，在 uav1 容器） |
| 還沒做 | 註冊表 `actions.yaml` 的 patrol、track 的 uav 實作還是 `not_started`：SITL 通過後再改成 `in_development`（會讓 itest group 的無人機開始能接含 track 的角色，要一起重跑 group）；實機改跟 Detection 的 track_id；Node-RED 後端（M4） |

### 原本的規劃


- patrol：`waypoints` 依序飛、`loops` 圈；`area`（區域巡查）用區域的外框產生航點。
- track：SITL 跟一隻狗（`object` = 狗的機號）；狗的位置從閘道或本機 cbba_node 的 `agent_presence`（無人機的 cbba_node 打開 `publish_agent_presence`）；實機改跟 Detection 的 track_id。
- 之後：Node-RED 後端（M4，`/MAV1/api/*`）只換 adapter 裡的平台實作，介面不變。

## 5. M3 的無人機部分（2026-12-02 起；使用者：先做不用等 dog_adapter 的）

原則（使用者 12/02）：BT 共用一套架構，狗和無人機的差別只在 adapter。下面的 1～5 寫在無人機的 BT 與 uav_adapter；狗那邊照現在的 BT
（`task_manager_1120.patch`：拍完發 `has_observation`、改版時重讀 spec）就接得上，之後換 dog_adapter 只動狗的執行層。

| # | 項目 | 狀態 |
|---|---|---|
| 1 | **track 跟會動的目標**：機上相機的偵測 | ✅ 12/02 單元（5.1） |
| 2 | 鎖定期間送 `incident_update`（目標移動 ≥ 3 m、最短 1 s）→ 事件改版、狗的目標跟著換 | ✅ 12/02 單元（5.2） |
| 3 | 追蹤交接：後一棒（狗）的角色到 `has_observation`／`target_locked` 才結束 track | 12/02 寫好、待測（5.3） |
| 4 | 監視器 → 無人機：機上目標對上事件位置（監視器的 track_id）才算接手 | 12/02 寫好、待測（5.4） |
| 5 | UAV 缺席降級的情境（一開始沒有無人機、追到一半出事） | ✅ 12/04 itest 兩個情境都過（5.6） |

### 5.1 第 1 項：track 跟機上相機看到的目標（12/02）

- **目標來源**：機上的偵測器發標準的 `Detection` 到 `/<ns>/detection`（EVT-1 的介面；cbba_node 照舊轉給閘道，event_manager 當成機器人鏡頭的
  證據）。uav_adapter 也訂這個話題，`UavStepExecutor::addSighting` 記最近的偵測（每個 label＋track_id 只留最新的）。
  不另外開 `/target` 話題：實機（drone_nodered 的 `api/target`，PointStamped、NED）到 M4 由 NodeRedBackend 轉成同一個輸入。
- **挑目標**：label = object 的類別（`person:trk_88` → person）；先挑離目前目標（一開始是 step 的 location＝事件位置）最近、
  `track_assoc_radius`（8 m）內的，之後跟同一個機上 track_id；偵測超過 `track_sighting_age`（1 s）就不用。
- **遺失**：看到過之後 `track_lost_s`（5 s）沒再看到 → `E_TARGET_LOST`。**一直沒看到**時照舊跟 location（M1 的行為，M1 的情境不受影響）。
- `trackedTarget()`：正在跟的目標位置（看到過才有），給第 2 項的 BT 定時回報用。findings 多 `onboard_track_id`。
- **模擬**：`docker/itest/onboard_person_sim.py`（每台 uav 容器一支，itest 的 `start_cameras` 一起開、結束時關）：讀 `/uavN/robot_state`
  的位置與 `world_now.json` 的 persons，人在水平 `pipeline.onboard_person_radius`（8 m，0 = 不開）內就每 1/`camera_hz` 秒發
  person 偵測（機上編號 1000＋人的追蹤編號，和固定監視器的不同，event_manager 靠位置關聯）。只看距離、不算遮蔽。
- **測試**：`test_step_executor` 的 `TrackFollowsOnboardSightingsOfAMovingPerson`（人以 0.3 m/s 走、遠處另一個人不跟、別的類別不影響、
  看到過後不見 → E_TARGET_LOST）；整合：`itest.py demo --world yard --scenario m1_s3_intrusion --seed 7 --dog nav2`（入侵者在走，
  看 `stack_uavN.log` 的「機上相機看到 person」「改跟它」、`onboard_person_uavN.log`）

### 5.2 第 2 項：track 鎖定期間回報目標（12/02）

照「BT 共用、adapter 分平台」：目標由 adapter 經 Action 的 feedback 交給 BT，回報（里程碑、incident_update）寫在共用的 BT 葉節點，
之後狗的 adapter 照填就有同樣的行為。

- **介面**（swarm_interfaces 2.17.0）：`ExecuteStep.action` 的 Feedback 加 `target_valid`、`target`、`target_track_id`、`target_locked`。
  uav_adapter 從 `UavStepExecutor::trackedTarget()` 填（機上相機看到過才有；`locked` = 已到跟隨位置）。
- **BT**（`skeleton/step_leaves.hpp` 的 `ExecuteStep::watchTarget`，只對 CBBA 的 track 步驟）：feedback 的目標第一次 `locked` →
  里程碑 `target_locked`（一次；成功時不再重報）＋`incident_update`（`declares_localized`、`track_id` = 機上編號）；之後目標離上次
  回報 ≥ `kLocalizeMoveM`（3 m）而且離上次 ≥ `kLocalizeMinPeriodS`（1 s）再送；track 成功時 findings 的位置離上次 < 3 m 就不重送
  （閘道每收一次就改版一次）。3 m 和 event_manager 的 `retarget_m`（小位移不重新拍賣）一樣。
- 節點（`uav_task_manager_node` 的 `RosStepPort`）：`feedback_callback` 記每個 goal 最近的目標（`target(token)`），`localize` 帶 track_id。
- **測試**：`test_skeleton` 的 `TrackReportsMovingTargetWhileLocked`（沒跟上不報、鎖定報一次、動 < 3 m 不送、≥ 3 m 但 < 1 s 不送、
  之後再送、成功時不重送）；`test_step_executor` 的 track 測試多驗 `trackedTarget()` 的 track_id。
- 整合要看：`m1_s3_intrusion` 裡入侵者在走，閘道 log 有一連串 `incident_update` Accepted（revision 遞增）、event_manager 改版
  front／rear（位移 > 3 m）、狗的目標跟著換（狗的 BT 改版時重讀 spec）。

### 5.3 第 3 項：追蹤交接（12/02 寫好、待測）

2-1b「前者確認後者已鎖定才釋放」（第八節協同模式：固定攝影機 → UAV → 狗；範本的 `precedence: [aerial_overwatch, front]`）。
照「BT 共用、adapter 分平台」寫在共用的 BT，adapter 不用改（`duration_s` 照舊是跟滿就成功，現在當上限）。

- **「後者」是誰**：在等我的角色。cbba_node 在 `teammates` 的每個角色填 `depends_on_me`（swarm_interfaces **2.18.0**）：那個角色的
  A 層 precedence 有我的 role_index，或它 spec 某一步的 `wait_for` 指到我（`dependsOn`）。入侵範本裡是 front、rear（precedence 0b1），
  不是 observer（不限平台，第一次 itest 由 uav1 接）。
- **交接條件**（node 層 `RosStepPort::handedOver`）：`depends_on_me` 的必要角色有 `has_observation` 或 `target_locked`，或已 DONE。
  **看到一次就記住到換任務**：我們的 incident_update 一改版，事件結果型的 `has_observation` 就從 teammates 消失（只在同一個
  incident revision 算），每拍重新判斷會錯過。
- **BT**（`ExecuteStep`，只對 CBBA 的 track 步驟）：track 執行中 `handedOver` → 先拿最後一次 feedback 的目標、取消 adapter 的 goal、
  這一步成功；`trackDone` 和 adapter 回成功時同一套：沒報過就補 `target_locked`、報 `has_observation`、目標離上次定位 ≥ 3 m 再送一次
  incident_update。之後照 spec 做下一步。
- **範本**（`event_rules.yaml` 的 aerial_overwatch）：track `duration_s` 5 → **90**（上限，狗一直沒到才跟滿）；後面照 2-1b 加
  **`return_to_dock`**（飛回起降點、降落；之後巡邏由 adapter 自動起飛）。`event_rules_boyu.yaml` 的 track 是狗的單一角色，不受影響。
- **第一次 itest**（`20261202_133648_demo`，還沒有 depends_on_me）：全部 PASS、第 2 項驗到（閘道 incident 接受 revision 1、2，
  入侵者走了 3.2 m），但交接是被 observer（uav1）觸發的（uav3 鎖定 7.8 s 就走，狗 30 s 後才做完）→ 加 depends_on_me。
- **第二次 itest**（加 depends_on_me 後，`20261202_151632_demo`）：交接對象對了（角色 1，dog 50），但**狗的 BT 不看 gate**
  （patch 沒訂 teammates）：狗沒等 target_localized 就拍、has_observation 比無人機開始 track 還早 → 無人機一開始 track 就交接、沒鎖定。
  交接時機要等狗的 BT 會看 gate 才驗得到（A：patch 伯宇的 BT；C：共用 BT＋暫時的 dog_adapter，待定）。另外修了 optional 提前結束
  打斷 return_to_dock（PX4 照樣原地降落、停在半路）：手上是 return_to_dock 時不打斷（`RosStepPort::actionInHand`）。
- **回歸**（12/02）：`20261202_154114_demo`（m1_s3_intrusion）return_to_dock 回到起降點降落；`patrol_events` 通過；itest uav
  `20261202_160712_uav` 的 U6 FAIL 是 Gazebo 伺服器崩潰（ODE 碰撞斷言 abort，被 kill 的 uav1 掉落後），uav2、uav3 的 PX4 跟著停；
  單獨重跑 `20261202_171449_uav` U6 PASS（uav1 斷線 → uav2，2.4 s，完成）。
- **測試**：`test_skeleton` 的 `TrackHandsOverWhenSuccessorObservesTarget`；整合照 5.1 的 `m1_s3_intrusion`：`stack_uavN.log` 的
  「追蹤交接：同組角色 1 或 2（機號 5x）已看到目標」「交接、結束追蹤」、之後 return_to_dock 降落；閘道 log 的「incident 接受」。

### 5.4 第 4 項：監視器 → 無人機的接手（12/02 寫好、待測）

交接鏈「固定攝影機 → UAV → 狗」的第一棒。原本：無人機挑「同類、離事件位置最近、8 m 內」的機上目標**馬上**跟，沒有確認是不是監視器在追的那個；
aerial_overwatch 是 `retarget: false`，派出後監視器看到人走了，無人機拿到的還是派遣當下的位置；事件的 `track_id` 被任何偵測覆蓋（無人機機上的
8001 會蓋掉監視器的編號），範本的 `person:{incident.track_id}` 也跟著換。

| 改哪裡 | 內容 |
|---|---|
| event_manager（`IncidentManager::onDetection`） | 事件的 `track_id` 是第一棒（固定攝影機、VMS）的編號：`robot_camera:` 來源的偵測在事件已經有編號時不覆蓋（`test_incident_manager` +1 `RobotCameraKeepsTheFixedCameraTrack`） |
| 範本（`event_rules.yaml` 的 aerial_overwatch） | `retarget: true`：監視器看到人走了 > 3 m 就改版、參考位置送到無人機（itest group 的 G6、`test_expander` 的 `RevisionChangesOnlyMovedRoles` 跟著改：空中也改版、observer 不改）；track 的 object 照 2-1b 寫 `person:{incident.track_id}`（例如 `person:trk_7001`） |
| adapter：接手（`UavStepExecutor::trackTarget`） | 還沒跟上時：候選 = 同類、新鮮、離參考位置（goal 的 location＝監視器看到的最新位置）`track_handover_radius` 4 m 內；兩個以上、最近兩個離參考位置的差 < `track_ambiguity_m` 1.5 m → 分不出來，先不跟、在參考位置上空等（log「分不出」）；唯一的候選、同一個機上編號連續 `track_confirm_s` 1 s → 接手（log「track：接手 trk_N：機上相機的 person（機上編號 K）離參考位置 d m」）。接手後照舊跟同一個機上編號、換號時 8 m 內找最近的 |
| adapter：改版沿用（`UavStepExecutor::start`） | 手上是同一個任務、同一步的 track，新的 goal（BT 因改版重送）→ 舊的 goal 照樣結束（CANCELED），但接手、鎖定、逾時沿用，只換參考位置；新的參考位置離正在跟的目標 > `track_assoc_radius` 8 m → 跟錯了，重新接手（log「跟錯了」）。參數都開成 adapter 的 ROS 參數 |
| BT（`ExecuteStep`） | 同一個 track 改版重送時沿用回報狀態（`TrackMemo`）：不重報 target_locked、目標沒再動 3 m 不重送 incident_update（否則每次改版閘道都多改一版） |
| itest | 情境 `m3_two_persons`（P1 入侵者＋W1 路人 `bystander: true`，禁區外 1.5 m 並排走 7 m 再往北離開；Gazebo 灰藍色方塊）；入侵者的 `bystander` 不算進 E1；新檢查 **T1**：從 `stack_uavN.log` 的「接手」讀機上編號（= 1000 + 人的 track），跟到路人就 FAIL |

**第一次 itest（12/02）**：`20261202_180840_demo`（m3_two_persons）全 PASS、**T1：uav1 接手 P1（機上 8001），沒跟到路人**；
`20261202_182011_group` 31／31（G6 照新期望）；`20261202_183630_demo`（m1_s3_intrusion）8／8。log 裡兩個問題，已修、待測：
1. **改版時沒有沿用追蹤狀態**（uav1 15 s 內「接手」3 次、沒有「改版，參考位置」）：BT 改版時哨兵**先 halt、取消舊的 goal** 才送新的，
   adapter 拿到新 goal 時手上已經沒有 track（單元測試直接送新 goal，沒抓到）→ adapter 記下被取消的 track（任務、步驟、時刻），
   `track_resume_s` 3 s 內又來同一步就沿用（`test_step_executor` 補「先取消再送」、超過 3 s 當新的一步）。
2. **E2「aerial_overwatch DONE，事件紀錄停在 ACTIVE」**：空中角色交接後要回起降點降落，比狗晚約 25 s 完成，那時事件已經 AWAITING_REVIEW，
   event_manager 不看角色狀態 → 等值班時照樣記下角色的結束（DONE／CANCELLED／SKIPPED），事件狀態不變（`test_incident_manager`
   `AwaitingReviewWaitsForOperator` 補一段）。

**第二次 itest（12/03，`20261203_115507_demo`，m3_two_persons）**：上面兩點都生效——「接手」只一次，之後兩次改版都是
「改版，參考位置更新」；E2 的空中角色記成 DONE；T1 PASS。D5 FAIL 是**檢查太早**：uav3 交接後 return_to_dock 降落，
自動起飛（爬升 27 s）再飛回 N2 要約 54 s，測試迴圈在任務都做完時就打分數 → `check_routine` 先等（最多 120 s）做過任務的每台回到巡邏點再判。

**第三次 itest（12/03，`20261203_124521_demo`，7／7）**：第一次碰到「分不出」——uav3 到場時 P1、W1 並排，log「參考位置附近有 2 個
person（8001、8002），分不出…先在參考位置上空等」，T1 INFO（沒有接手）。不到 1 s 後 dog50（狗的 BT 不看 gate，沒等定位就拍）先看到
目標 → 無人機交接結束。兩個問題，已修、待測：
1. **沒跟上卻報了 target_locked、has_observation**：交接時 BT 照樣補報 → 改成自己沒跟上過（沒報過鎖定、最後的 feedback 也不是鎖定）
   就不報里程碑、不送 incident_update，只結束這一步（`trackDone` 的 `claim`；`test_skeleton` +1 `TrackHandOverBeforeLockClaimsNothing`）。
2. **Gazebo 的入侵者、路人方塊都沒生出來**：`intruder_actor.py` 加顏色時寫錯變數（`args` → `a`），NameError。偵測不受影響
   （監視器、機上相機的模擬讀 itest 寫的人員位置）。

**第四次 itest（12/03，`20261203_130045_demo`，8／8）**：整條「監視器 → 無人機」照設計走完：uav3 到場兩個人並排 →「分不出」先等 →
監視器位置改版（-12.3, 17.5）→ 路人走開，1 s 後接手 P1（機上 8001，離參考位置 0.5 m）→ 之後兩次改版沿用追蹤狀態（-8.5、-5.2）→
dog52 看到目標 → 交接、return_to_dock → 回到巡邏（D5 PASS）。T1 PASS。

已知限制（合理就好，先不做）：參考位置只在監視器看到人走了 > 3 m 才更新（event_manager 的 retarget_m），路人剛好站在舊的參考位置上、入侵者已經走遠時，
無人機還是可能接手到路人；之後要更準就讓 event_manager 把監視器 track 的位置（不改版）直接送到無人機。

測試：`test_step_executor` +1 `TrackHandoverNeedsUniqueMatchNearCameraPosition`（兩個人分不出 → 不跟；路人走開 → 1 s 後接手 7；改版移 2 m → 沿用；
改版離目標 20 m → 重新接手）、`test_skeleton` +1 `TrackRevisionDoesNotRepeatLocalize`、`test_incident_manager` +1、`test_expander`（改期望）。

### 5.5 狗看得到彼此、狗的前方相機看人（12/03 寫好、待測）

`m3_two_persons` 的影片裡 dog1、dog2 重疊（最近 0.15 m）：dog1 做完 observer 回到巡邏，A1 剛好是 dog2 站著的 front 觀察點 (-10, 7.5)，
B 模式的 Nav2 看不到別隻狗。照 `docs/reference` 伯宇 `v60_sim` 的 `others_cloud.py` 的想法補上（細節 `docs/dog_nav2_b_mode.md` 已知限制）；
同時加狗的前方相機看人（伯宇那邊沒有），新情境 `m3_dog_spots_intruder`：入侵者走進兩台監視器都看不到的 Z_HV_B 西半段，
由巡邏的 dog1 發現。itest 新檢查：**Z2** 狗之間機身不重疊（中心距離 ≥ 0.9 m）、**E3** 每個入侵者第一筆偵測的來源（`found_by: dog` 時要是狗）。

**第一次 itest（12/03）**：`20261203_152047_demo`（m3_dog_spots_intruder）9／10——狗的前方相機有用（三隻都看到 P1、偵測進閘道），
但 **E3 FAIL：uav1 的例行巡邏經過 B 排西半段，比狗早 4.6 s 看到**（情境位置沒算到無人機巡邏，待決定：換位置或放寬 E3）；
另外**同一個入侵者成立了兩個事件**（ev_1 用 uav1 的機上編號 8001，無人機交接離開後狗的 9001 進來，編號不同又超過 dt_s → 開了 ev_2，
派了兩組角色）。修：事件記下 track_id 的來源（`EventRecord::track_source`），**只有同一個來源的編號不同才算另一個目標**，不同來源照位置併
（`test_incident_manager` +1 `DifferentSourceTrackIdsStillAssociateByPosition`，29 項全過）。`20261203_153355_demo`（m3_two_persons）8／8，
dog52 在無人機跟上前就拍到 → 交接不報里程碑那條路有走到；Z2 兩輪都過（10.4、13.4 m），但都沒有兩隻狗走到同一點，避開彼此還沒實際驗到。

**第二次 itest（12/03，`20261203_171454_demo`）**：E3 PASS（這次 dog1 比無人機早看到），但**同一個入侵者三個事件**——track_source 的修正有生效，
是位置關聯過不了：dog1 在 (-25, 2.5) 看到後轉身，7 s 後 uav1 在 3.6 m 外看到（> r_m 3 m）→ ev_2；再 16 s 後 dog2 在 8 m 外 → ev_3。
之前都有固定監視器一直看著、事件位置持續更新，所以沒遇到。修：註冊表 `associate` 加 `speed_mps`、`max_gap_s`（可省略，預設 0、10），
關聯半徑 = r_m ＋ speed_mps ×（離事件上一筆偵測的秒數，最多 max_gap_s）；perimeter_intrusion 1.5 m/s（最大 18 m），火等不動的照舊。
`test_incident_manager` +1 `MovingPersonSeenIntermittentlyStaysOneEvent`（30 項）、`test_registry` 16、`test_expander` 18 全過，隔離編譯零警告。

**12/04 使用者**：E3 原本要求「狗先看到」，要挑只有狗看得到的位置才會過——那是為了測而測（無人機剛好巡過就先發現是對的）。
改成 **E3 每個入侵者只成立一個事件**（兩個以上 FAIL，前兩輪的重複派遣會在這裡抓到），誰先看到、還有誰看到只列出；拿掉 `found_by`。
入侵者改成一直走動（Z_HV_B 北側 x −30 → 5 → −20，約 120 s，不出禁區），讓不同機器人斷斷續續看到、測事件位置的關聯。

### 5.6 第 5 項：UAV 缺席降級（12/04 完成）

使用者 12/04 照 2-1b 定的兩件：**track 上限照範本 30 s**（aerial_overwatch 的 `duration_s` 90 → 30）；**無人機在機上直接跑 cbba_node**
（第八節：UAV 加入同一個 Mesh 與 CBBA 共識；經 Node-RED 橋接時才由地面站代理出價，M4 再看）。

2-1b：「UAV 角色 optional，沒有 UAV 也不阻塞」。兩個 itest 情境（入侵同 `m1_s3_intrusion`）：

| 情境 | 怎麼模擬 | 期望 |
|---|---|---|
| `m3_uav_absent` | `uav_absent: [1, 2, 3]`：三台照常起飛、巡邏，cbba_node 不啟動（不在機隊） | 空中監看沒有能做的載具 → 閘道 O1 略過；狗的 wait_for target_localized 照 skip_satisfies 放行，包夾照做 |
| `m3_uav_fails` | 機隊只有 uav1（`uav_absent: [2, 3]`）；`uav_fail.after_s` 15：uav1 拿到 track 任務 15 s 後，`px4-param` 把它的模擬電池改成 5 s 耗盡、最低 5% | 電量 ≤ 20% → adapter 返航、步驟 E_LOW_BATTERY → 任務交回；沒有別台 → optional 角色略過，狗照樣做完 |

itest：新檢查 **F1**（入侵事件到 AWAITING_REVIEW／RESOLVED、必要角色都做完；列出缺席的、出事那台的回報、空中角色最後的狀態）；
D5 不算出事的那台（它降落後不會再巡）。

**itest（12/04）**：`20261204_012059_demo`（m3_uav_absent）10／10——三台都不參與，空中監看沒人接 → CANCELLED（閘道略過），
front dog51、observer dog50、rear dog52 都做完，事件 AWAITING_REVIEW。`20261204_013200_demo`（m3_uav_fails）11／11——uav1 接手 P1、
49.9 s 模擬電池耗盡 → 回報「E_LOW_BATTERY 低電量返航」，空中監看 CANCELLED，狗三個角色都做完。
限制：狗的 BT 現在不看 gate，所以「狗靠 skip_satisfies 放行」這段沒有真的被驗到（狗本來就不等）；換共用 BT 後再驗。


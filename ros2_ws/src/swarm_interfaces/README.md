# swarm_interfaces — 空地 CBBA 介面規格 v2.0

> **2.21.0（2026-12-13）**：`Teammate.msg` 加 `holder_lost`（執行者失聯；無人機的追蹤交接不等失聯的角色）。
>
> **2.20.0（2026-12-12）**：新增 `srv/RestoreCapability.srv`（閘道的 `/gcs/restore_capability`：值班確認某台的工具修好了，下達恢復）。
> E_HW 回報的故障能力是「故障」狀態，不是拿掉；修好後用這個放回來（機間封包 CAPABILITY_RESTORE，種類 17）。訊息、action 不變。

> **2.19.0（2026-12-10）**：`ExecuteStep.action` 併入伯宇 11/23 在他 bt_ws 加的 Result `attachments`、Feedback `attachment`（狗的 adapter 拍一張送一張）。他 12/09 的 task_manager 用到這兩個欄位，併進來後兩邊是同一份；我們的無人機 adapter 不拍照，留空。
>
> **2.18.0（2026-12-02）**：`Teammate.msg` 加 `depends_on_me`（這個角色在等我：precedence 或 spec 的 wait_for 指到我；2-1b M3 追蹤交接，BT 只看這些角色）。
>
> **2.17.0（2026-12-02）**：`ExecuteStep.action` 的 Feedback 加 track 正在跟的目標（`target_valid`、`target`、`target_track_id`、`target_locked`；2-1b M3）。
> **2.16.0（2026-12-01）**：加 `ValidateTaskSpec.srv`（`/gcs/validate`，九層檢查器）。
>
> **2.15.0（2026-11-25）**：`TaskAssignment.msg` 加最近一次正式指派的結束（`released_executor`、`released_assign_version`、`release_reason`〔RELEASE_*〕、`release_inferred`、`release_stamp`；協定的 TASK_RELEASE）；加 `AgentPresence.msg`、`AgentPresences.msg`（閘道的 `agent_presence`：各載具的位置與新鮮度）。
> **2.14.0（2026-11-25）**：`ResolveIncident.srv` 加 `VERDICT_REDISPATCH`（值班重新派遣）；`EventIncident.state` 多 `AWAITING_REVIEW`（任務都完成、等值班看照片判斷）。
> **2.13.0（2026-11-23）**：`ResolveIncident.srv` 加 `verdict`（RESOLVE、FALSE_ALARM、REAL＝值班判真；`false_alarm` 照舊可用）。照伯宇 event_bridge 的值班規則搬進 event_manager。
> **2.12.0（2026-11-23）**：`TaskAssignment.msg` 加角色進度（progress_assign_version、progress_revision、progress_executor、phase、step_index、milestones；L5＋L6 C 批：閘道統一發布，event_manager 依有效版本聚合）。只加欄位；狗的 BT 不用 assignments，但型別雜湊變了，照例全隊重編。
> **2.11.0（2026-11-23）**：加 `EventIncident.msg`（/gcs/incidents）、`VlmRequest.msg`／`VlmResult.msg`、`ResolveIncident.srv`（L5 事件狀態機，swarm_events 的 event_manager）。只加新型別。
> **2.10.0（2026-11-23）**：加 `PlannedRole.msg`、`ExpandIncident.srv`（L6 範本展開 `/gcs/expand_incident`，swarm_events；只回傳規劃結果，不注入）。只加新型別，既有的訊息不變。

> **v2.0（2026-11-14，2-1b M0 合約第四節）只加欄位**：舊的 BT 不讀新欄位，**重新編譯就能跑**（型別雜湊變了，全隊含狗的 BT 都要重編）。
> - `Task`（current_task、task_closed、task_announced）加 `priority`（P0～P3）、`platform`、`required_capabilities`（string[]）、
>   `group_id`、`role_index`、`role_count`、`optional`、`floor`、`deadline_hard`、`release`、`expires`；舊型任務填對應後的值。
>   2026-11-12 已加 `revision`、`spec`（TaskSpec JSON，通用 steps）；task_id 2026-11-11 起 uint64。
> - `TaskResult` 加 `failure_code`（8 個 E_*，有帶時 cbba_node 依它決定排除、BT 填的 reason 不看）、`failed_capability`
>   （E_HW：這台拿掉這個能力到重開）、`findings_uri`（只記 log）。沒帶 failure_code 照舊用 reason。
> - `task_orphaned` 的型別改成新的 `TaskOrphaned`（`task`＋`reason`：NO_WINNER、NO_CAPABLE、EXPIRED、PRECONDITION、
>   OPTIONAL_NO_CAPABLE／UNASSIGNED／GROUP_DONE＋`waited_sec`＋`detail`）。
> - 閘道用：`InjectTask.srv`、`TaskAssignments`／`TaskAssignment`（2026-11-12）。
> - `Detection`（2026-11-14，2-1b 第七節）：機器人的偵測（`/<ns>/detection` → cbba_node → 閘道的 `/<ns>/detections`）。
>
> 以下第 1～7 節是 v1.6 的內容（欄位定義以 `msg/*.msg` 的註解為準）。


> **v1.6（2026-10-12）＝ 機器狗端（伯宇）的 v1.2 ＋ FireDetection**：無人機和機器狗共用同一份，
> `RobotState`、`TaskResult`、`Task` 的欄位和機器狗端**完全一樣**（DDS 會比對型別雜湊，不一樣就連不上）。
> 訊息變了，**用到 swarm_interfaces 的套件都要重新編譯**（含狗端的 task_manager）。
>
> **機間**：載具之間的 CBBA 協商走 UDP（協定版本 2，見 `cbba_core/doc/protocol.md`），不使用第 2 節的 `/swarm/tasks`、`/swarm/cbba`
> （`CBBAMessage`、`Bid`、`AgentStamp` 保留給相容，沒有程式在用）。
>
> **機內**：每台跑同一個 `swarm_cbba/cbba_node`，話題在 launch 的 namespace（`/uavN`、`/v60`）底下，
> 用法與規則見 `swarm_cbba/README.md`：
>
> | 話題 | 型別 | 方向 |
> |---|---|---|
> | `current_task` | `Task`（task_id = 0 表示沒有任務） | CBBA → BT（reliable、transient_local） |
> | `robot_state` | `RobotState`（header、agent_id、position map ENU、battery 0～100，負值 = 不知道、**mode**：AUTO／MANUAL／ESTOP） | BT → CBBA，約 2 Hz；只有 AUTO 參與出價。無人機由 `px4_state_bridge` 從 PX4 轉換；mode 2026-10-17 起由正式 BT 決定（`/uavN/bt_mode`：起飛完成、BT 在控制 = AUTO，被接管、PX4 失效保護、返航 = MANUAL） |
> | `task_result` | `TaskResult`（task_id、success、detail、**reason**：NONE／PERMANENT／TRANSIENT／PREEMPTED／STOPPED） | BT → CBBA，任務結束時一次（reliable）；task_id 要是目前 current_task 上的 |
> | `new_task` | `Task` | BT → CBBA（任何機號都能建立任務） |
> | `cancel_task` | `Task`（只看 task_id） | → CBBA，取消任務：要是建立者或 cancel_authorities |
> | `manual_override` | `ManualOverride.srv`（Task task、bool clear → bool accepted、string message） | 平板 → 狗的 BT（不經過 CBBA；接管時狗發 mode = MANUAL） |
> | `/uavN/fire_detection` | `FireDetection` | 無人機機內：`apriltag_fire_detector` → BT |
>
> 2026-10-09～11 的 v1.2～v1.5（`RobotState` 的飛行狀態欄位、`assignment_version`、`ExecState`、
> `AssignmentRequest`／`Response`）在 v1.6 拿掉，改用機器狗端的定義（指派版本只在 CBBA 節點之間用、不握手）。

## 1. 載具編號與命名空間

| 載具 | agent_id（訊息裡的 sender_id / winner_id） | 自己的話題命名空間 | 備註 |
|---|---|---|---|
| 無人機 N（N = 1~9） | N | `/uavN/...`，PX4 話題為 `/uavN/fmu/...` | 支援多台，所以用編號，不用 `/uav` |
| Ghost V60 機器狗 | 50 | `/v60/...` | 之後若有多隻，依序 51、52… |
| 地面站 | —（不參與出價） | — | 只發任務、監控 |

- `agent_id = 0` 保留給「無人得標」。
- 群體共用的話題放在 `/swarm/` 下，不加載具命名空間。

## 2. 話題

| 話題 | 型別 | 誰發布 | 誰訂閱 | QoS | 發布時機 |
|---|---|---|---|---|---|
| `/swarm/tasks` | `swarm_interfaces/msg/Task` | 建立任務者（地面站、無人機的 `ReportFireEvent`）；完成或取消任務的載具 | 所有載具的 CBBA 節點 | **reliable、transient_local、keep_last 100** | 建立時一次；狀態改變（DONE / CANCELLED）時一次 |
| `/swarm/cbba` | `swarm_interfaces/msg/CBBAMessage` | 每台載具的 CBBA 節點 | 所有載具的 CBBA 節點 | **best_effort、volatile、keep_last 10** | 自己的出價表改變時立即送，另外每 **200 ms** 重送 |

- `/swarm/tasks` 用 transient_local，晚啟動的節點也拿得到已發布的任務（核心收到未知任務的出價會直接略過，所以任務必須比出價先到）。
- `/swarm/cbba` 丟了不重傳，靠 200 ms 週期重送補上；弱網測試（tc）量的就是這一條。
- 收斂判定的時限是 **5 秒**（和計畫第 5 週的指標一致）。

## 3. 訊息

### Task.msg（`/swarm/tasks`）

| 欄位 | 型別 | 說明 |
|---|---|---|
| `task_id` | uint32 | **建立者 agent_id × 65536 + 流水號**，各載具自己編，不會撞號 |
| `type` | uint8 | `AIR_RECON=1`、`GROUND_INTERVENTION=2`、`PATROL=3` |
| `position` | geometry_msgs/Point | **map 座標系（ENU），公尺**，見第 4 節 |
| `created` | Time | 任務發現或建立的時間 |
| `deadline_sec` | float32 | 期限，從 `created` 起算（軟限制：逾期分數降低但不歸零） |
| `value` | float32 | 任務價值 |
| `duration_sec` | float32 | 預估的現場執行時間 |
| `status` | uint8 | `OPEN=0`、`DONE=1`、`CANCELLED=2` |
| `status_stamp` | Time | 狀態最後一次改變的時間 |

**相容表**（不相容的組合出價固定為 0）：

| | AIR_RECON | GROUND_INTERVENTION | PATROL |
|---|---|---|---|
| 無人機 | ✅ | 0 | 0 |
| V60 | 0 | ✅ | ✅ |

**火警任務**：無人機確認 AprilTag 火情後，由 `ReportFireEvent` 發布

```
task_id = 自己的 agent_id × 65536 + 流水號
type = GROUND_INTERVENTION      position = 火點的 map 座標
deadline_sec = 120   value = 100   duration_sec = 20   status = OPEN
```

（數值沿用 `cbba_core/scenarios/fire_demo.csv` 的地面處置任務，之後可依實測調整。）

### CBBAMessage.msg（`/swarm/cbba`）

| 欄位 | 型別 | 說明 |
|---|---|---|
| `header.stamp` | Time | 送出時間 |
| `sender_id` | uint8 | 傳送者 agent_id |
| `sender_type` | uint8 | `UAV=1`、`UGV=2` |
| `seq` | uint32 | 傳送者自己的流水號，用來丟掉舊訊息 |
| `bids[]` | Bid | 每個 OPEN 任務一筆 |
| `stamps[]` | AgentStamp | 傳送者以外、每台已知載具一筆 |

- `Bid`：`task_id`、`score`（float32，傳送者知道的最高分 y）、`winner_id`（uint8，得標者 z，0 = 無人）。
- `AgentStamp`：`agent_id`、`stamp`（傳送者最後一次取得該載具資訊的時間）。

## 4. 座標系

- 所有 swarm 訊息的位置一律用 **map 座標系：ENU，公尺**。模擬時 map = Gazebo 世界座標。
- PX4 的 local position 是 **NED，而且以各自的出生點為原點**。無人機端負責轉換：
  `map_E = 出生點_E + local_y`、`map_N = 出生點_N + local_x`、`map_U = 出生點_U − local_z`。
- V60 使用 Nav2 的 `map`（ENU），只要和 Gazebo 世界座標對齊即可。

## 5. 時間

- 使用系統時鐘（`use_sim_time = false`）。模擬時所有容器在同一台主機上，時鐘一致。
- 實機必須用 chrony／NTP 對時：`created + deadline_sec` 是絕對時間，`stamps` 也要跨機器比較。

## 6. CBBA 共識規則

- 衝突消解採 **Choi 2009 Table 1 的 17 條規則**，實作與測試案例在 `cbba_core`（`test/cbba_rule_cases.csv`）。
- 計畫中寫的「18 條」視為筆誤；如果有第 18 條（例如任務終止的處理），請宜臻提出規則內容，再加進案例檔。
- 共識核心（bundle、消解規則、連鎖退標、出價上限）**兩邊共用同一份程式庫**，各自只提供自己的出價函數。

## 7. 待伯宇、宜臻確認（不在本規格內定案）

| 項目 | 說明 |
|---|---|
| CBBA 結果寫入黑板的欄位 | `robot_blackboard.hpp` 的 `current_task` 等欄位要放哪些 CBBA 結果（任務 ID、順序、得標分數…） |
| 確認得標才寫入黑板的規則 | 暫時得標就寫入會造成反覆中斷；建議「連續 N 個重送週期（200 ms）都沒被搶走」才寫入 |
| Phase 1 的 300 ms 預算分配 | CBBA 協商、寫入黑板、50 ms 哨兵、Nav2 各占多少 |
| V60 的出價函數 | 地面路徑長度（Nav2）與電量模型，由伯宇提供 |

## 8. 版本紀錄

| 版本 | 日期 | 內容 |
|---|---|---|
| v0.1 | 2026-10-02 | 草稿：四個訊息定義 |
| v1.0 | 2026-10-03 | 勝翔定案：命名空間、agent_id、QoS、座標系、時間、火警任務格式、17 條規則 |
| v1.1 | 2026-10-07 | 加入機器狗的 `RobotState`、`TaskResult`（依狗端的介面圖） |
| v1.2 | 2026-10-09 | `RobotState` 加 `flight_state_valid`、`armed`、`offboard`、`landed`（無人機的真實飛行狀態，狗填 false） |
| v1.3 | 2026-10-09 | `Task`、`TaskResult` 加 `assignment_version`（正式指派的版本，BT 回報時帶回）；新增 `/<ns>/cancel_task` |
| v1.4 | 2026-10-09 | `assignment_version` 改 uint64；新增 `ExecState`、`AssignmentRequest`、`AssignmentResponse`（BT 接受、搶占、排隊） |
| v1.5 | 2026-10-09 | 新增 `FireDetection`（無人機機內） |
| v2.0 | 2026-11-11～14 | 2-1b M0：task_id uint64；`Task` 加 `revision`、`spec` 與 A 層欄位（priority、platform、required_capabilities、group／role、floor、deadline_hard、release、expires）；`TaskResult` 加 `failure_code`、`failed_capability`、`findings_uri`；新增 `TaskOrphaned`、`TaskAssignment(s)`、`InjectTask.srv`、`Detection`。只加欄位，BT 重新編譯就能跑 |
| v2.9 | 2026-11-19 | `Task` 加 `assignment_version`（current_task 帶，執行端用來擋舊的指令）。**Task 改了，狗的 BT 要重編**。（11/19 一度加的 `SupportedActions.msg` 11/20 拿掉：能做的動作改由 cbba_node 用註冊表推導） |
| v2.8 | 2026-11-19 | 新增 **`action/ExecuteStep.action`**（2-1b REG-2 的通用 Action **草案**：BT 的 ExecuteSteps 每一步呼叫 `/<ns>/execute_step`；狗、無人機、Node-RED 的 adapter 共用；欄位見 `registry/api.md` 第 5 節，**還要和伯宇、羅凡對**）。只加型別，既有訊息不變（BT 不用重編）；假的 adapter：`swarm_cbba` 的 `fake_adapter` |
| v1.6 | 2026-10-12 | **改成機器狗端（伯宇）的 v1.2**：`RobotState` 用 `mode`（拿掉飛行狀態欄位）、`TaskResult` 用 `reason`（拿掉 `assignment_version`）、`Task` 拿掉 `assignment_version`；刪 `ExecState`、`AssignmentRequest`、`AssignmentResponse`；新增 `ManualOverride.srv`（照狗端介面規格圖）；保留 `FireDetection` |

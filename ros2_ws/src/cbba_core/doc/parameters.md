# CBBA 參數說明

cbba_core · 2026-10-07，2026-10-09 改成協定版本 2（見 [`protocol.md`](protocol.md)）

所有和 CBBA 有關的參數：意義、預設值、為什麼是這個值、改了會怎樣。
出價公式各參數的推導與實驗數據，見 [`cbba_parameters.md`](../cbba_parameters.md)。

參數分成三種，改的方式不一樣：

| 種類 | 在哪裡 | 怎麼改 |
|---|---|---|
| **ROS 參數** | `swarm_cbba/cbba_node` 的 `declare_parameter` | `config/cbba_uav.yaml`、`cbba_v60.yaml`，或 `ros2 run swarm_cbba cbba_node --ros-args -p 名稱:=值`、`cbba_uav.sh -p 名稱:=值` |
| **程式常數** | `CommConfig`（`cbba_comm.hpp`）、`ScoringParams`（`scoring.hpp`）、`wire_header.hpp` | 改程式碼、重新編譯 |
| **SITL 環境變數** | `docker/scripts/cbba_uav.sh`、`px4_sitl.sh` | `變數=值 cbba_uav.sh`；或寫進 `docker/.env` 後 `./start.sh` |

---

## 先講結論：最常要調的

| 參數 | 預設 | 什麼時候要改 |
|---|---|---|
| `energy_per_meter`、`hover_energy_per_sec` | 0.5、0.2（SITL：0.022、0.111） | **一定要校正**。換機型、換電池、上實機都要重量 |
| `energy_weight` | 25 | TDR（2026-11-15）的耗電權重 w_E：用掉全部可用電量相當於少多少分；2026-11-16 依參數實驗從 50 改成 25（`docs/tdr_experiment_plan.md`） |
| `half_life_by_priority` | [60, 120, 300, 600] s | 任務沒帶 half_life 時 P0～P3 的預設；越短越偏好先到的載具 |
| `lost_timeout` | 1.5 s | 網路很差、常誤判失聯時加大（全隊要一樣） |
| `takeover_by_priority` | [10, 15, 30, 30] s | 失聯接手：已接受任務的持有者失聯後多久重新競標，依優先級 P0～P3（2026-11-13；舊的 `takeover_fire`＝P0、`takeover_patrol`＝P1～P3 仍可用，當成它的預設）。全隊要一樣 |
| `assign_hold` | 0.4 s | 同一個任務要連續排在路徑第一位這麼久，才發到 `current_task`（2026-10-12 起 0.4，機器狗端 spec §2.3 規則 1：2 個廣播週期；原本 0.6）。協商途中的 10 ms 級來回換手不會傳給 BT；調低要驗證不會造成指派震盪 |
| `failure_exclude_sec` | 60 s | task_result 失敗且 reason 是 TRANSIENT、STOPPED 時，這台多久不再對同一個任務出價（PERMANENT 永久；PREEMPTED 看 `preempt_exclude_sec`） |
| `preempt_exclude_sec` | = `failure_exclude_sec` | reason 是 PREEMPTED（被接管 PREEMPTED_BY_MANUAL）時的排除時間。狗、無人機的 yaml 都設 5 s（2026-10-17）：只擋「回報先到、mode = MANUAL 晚到」的空檔；接管期間靠 MANUAL 不出價，做完回到 AUTO 就能接回（任務還沒人接時） |
| `max_failures` | 0（不啟用） | 同一個任務 TRANSIENT 失敗到這個次數，這台永久不再出價。不啟用時只靠成功率打折：失敗 f 次，出價用成功率 1/(1+f)（期望價值、期望到達時間，`cbba_core/doc/formula/formula_design.md` 第 5 行）（2026-10-17） |
| `orphan_warn_sec` | 30 s | 孤兒任務：任務還開著，但這麼久沒有人得標、也沒有正式指派，就印警告、發 `task_orphaned` 一次（0 = 不檢查）。全隊能做的都被永久排除、不在 AUTO 或失聯時 CBBA 沒有任何訊號；只通知、不處理（2026-10-17） |
| `orphan_no_capable_sec` | 3 s | 孤兒任務 NO_CAPABLE：全隊（自己＋聽得到的載具，閘道不算）沒有一台的平台、能力符合，持續這麼久就報（不用等 `orphan_warn_sec`；3 s 避免剛啟動、鄰居的 AGENT_STATE 還沒到時誤報）。0 = 不檢查（2026-11-14，介面 v2.0） |
| `registry_dir` | 空（或環境變數 `CBBA_REGISTRY_DIR`） | 2-1b 註冊表的目錄（`<repo>/registry`，2026-11-14）：從 `fleet.yaml` 讀自己的平台與能力（取代 `capabilities`）、閘道的機號（取代 `gateways`）；`tools.yaml` 的位元位置要和程式一致，註冊表有錯就拒絕啟動。空 = 照參數 |
| `endurance_s` | 無人機 900 s、狗 0 | 續航換算的能量模型（M1，2026-11-15）：> 0 時每秒耗電 = 100 / endurance_s、每公尺 = 每秒 / `cruise_speed`（多旋翼依時間耗電）；`energy_per_meter`、`hover_energy_per_sec` 有明確給時以它們為準。`cbba_uav.sh` 傳 `SIM_BAT_DRAIN` |
| `gateways` | [200] | 閘道的機號：多跳時判斷閘道在不在線（某個聽得到的鄰居聽得到它）；直接聽得到的閘道不用列也認得（2026-11-14） |
| `gateway_timeout` | 3 s | 這麼久沒聽到閘道（AGENT_STATE、多跳、確認）= 斷線：新的偵測只暫存，恢復後送出 |
| `detection_buffer` | 64 | 還沒確認的偵測上限；滿了丟最舊的 |
| `detection_merge_radius` | 2 m | 同一個偵測器、類別：track_id 相同，或都沒有 track_id 而且相距這麼近 → 新的取代佇列裡的舊的（0 = 不用位置合併） |
| `detection_retry` | 1 s | 送出後這麼久沒確認就重送 |
| `detection_rate` | 5 則/s | 偵測（含重送）每秒最多送幾則（突發 10 則） |
| `publish_announced` | UAV：true；UGV：false | 要不要發 `task_announced`（2026-11-09）。預設只有無人機發（火點去重複），狗照舊沒有這個話題；整合測試 `itest comm／loss --dogs` 給狗 true，才量得到狗的送達。真的狗不用設 |

---

## 一、cbba_node（ROS 參數）

### 1. 身分與網路

| 參數 | 預設 | 說明 |
|---|---|---|
| `agent_id` | 環境變數 `AGENT_ID`，沒有就 50 | 機號 1～254，全隊不能重複。協定版本 2 以 task_id 識別任務，任何機號都能建立任務（版本 1 只有 1～8 能）。協定本身是 1～65534，節點限制在 254 是因為 `RobotState.agent_id` 是 uint8。狗用 50 |
| `agent_type` | `UGV` | `UAV` 或 `UGV`（2026-10-12 起取代 `vehicle_type`，照機器狗端）：AGENT_STATE 的載具種類（無人機只接 AIR_RECON，狗只接 GROUND_INTERVENTION、PATROL），以及能量模型的預設值 |
| `capabilities` | `[]` | 能力標籤（2026-11-11，2-1b M0 合約第一節；名稱見 `capabilities.hpp`，例如 `[mobility_ground, rgb_camera, thermal_camera]`）。空 = 依 `agent_type` 的預設（UAV：mobility_air、rgb_camera；UGV：mobility_ground、rgb_camera），和原本的相容表結果相同。不認得的名稱拒絕啟動。之後改從 `fleet.yaml` 讀 |
| `state_dir` | `CBBA_STATE_DIR`，沒設時同 `lock_dir` | 世代檔 `epoch_<機號>` 放這裡（協定版本 4，2026-11-11）：每次啟動讀出、+ 1、寫回，版本 4 的 task_id 用這個世代。docker 的預設是主機的 `/tmp/cbba_locks`（主機重開機會清掉，模擬時全隊一起重開所以沒關係）；**實機的閘道要設成不會被清掉的目錄** |
| `epoch_required` | false | true：世代檔讀寫失敗就拒絕啟動（閘道要開，因為它長期建任務）；false：改用隨機世代並警告（機器人） |
| `spec_wait` | 5.0 s | 排第一但 TaskSpec 還沒收齊（WAITING_SPEC）超過這麼久：向每個鄰居要、印警告、發 `task_spec_missing`（每 `spec_wait` 一次）；**不算失敗**、不交還（2026-11-12） |
| `ns` | 空字串 | 空＝話題用相對名稱，由 launch 的 namespace（或 `-r __ns:=/uavN`）決定；給了就是 `/<ns>/current_task`… |
| `mesh_ip` | 環境變數 `MESH_IP` | UDP 只走這張網卡（mesh）。空字串由系統決定，可能會走到 PX4 的線材網路 |
| `udp_group`、`udp_port` | `239.255.42.99`、`14600` | multicast 群組。**全隊（含機器狗）要一樣** |

節點名稱：程式裡固定叫 `cbba_node`，啟動時用 `-r __node:=uav1_cbba_node`（狗 `v60_cbba_node`）加上載具名稱，
`ros2 node list`、`ros2 param get` 才分得出是哪一台。`cbba_uav.sh` 會自動加。

### 2. 參與出價

| 參數 | 預設 | 說明 |
|---|---|---|
| `participate` | `state` | `state`＝`robot_state` 在 `state_timeout` 內有更新**而且 `mode == AUTO`** 才參與（2026-10-12 起；無人機的 robot_state 由 px4_state_bridge 發，mode 2026-10-17 起由正式 BT 決定（`bt_mode`：起飛完成、BT 在控制 = AUTO；被接管、失效保護、返航 = MANUAL）；備用 BT 時 bridge 自己判斷：在空中、爬到 `auto_min_altitude`、offboard = AUTO）。`always`＝一律參與、不訂閱 `robot_state`，位置和電量用 `initial_position`、`battery`（只用來測協商）。不參與時 CBBA_STATE 沒有 s，紀錄照送，手上的任務立刻釋放 |
| `state_timeout` | 1.5 s | `robot_state` 這麼久沒更新就停止參與出價。無人機的轉接節點在 PX4 的位置有在更新時就一直送（地面上也送），PX4 斷線時停送 |
| `initial_position`、`battery` | `[0, 0, 0]`、100 | 只在 `participate:=always` 時用 |
| `recon_altitude` | uav 5.0 m、ugv 0 | 巡檢任務（AIR_RECON）的高度。BT 常給地面座標（z = 0），z 比它低時改成它；不改的話，每段距離都多算到地面的高度差，耗電也估錯。0 = 不調整。**要和執行者的飛行高度一致** |

返航點是第一筆 `robot_state` 的位置，只用在出價時估返航的耗電（不會叫載具飛回去）。轉接節點在地面上就開始送，
所以無人機的返航點是地面的出生點。

AGENT_STATE 的 flight_state_valid、armed、offboard、landed 在 2026-10-12 起送 0（RobotState 改成機器狗端的 mode，沒有飛行狀態了）。

**無人機的轉接節點 `px4_state_bridge`**（`px4_waypoint_node`）的參數：

| 參數 | 預設 | 說明 |
|---|---|---|
| `agent_id`、`px4_ns` | 環境變數 `UAV_ID`、`UAV_NS` | 要和 cbba_node 的 `agent_id`、`ns` 一樣 |
| `position_timeout` | 0.5 s | PX4 的位置這麼久沒更新就停止送（PX4 斷線）；有在更新就一直送，地面上、未解鎖也送 |
| `status_timeout` | 5.0 s | `vehicle_status` 這麼久沒更新，飛行狀態就無效、mode 送 MANUAL（armed 等保留最後的值但不算數）。還要收到過 `vehicle_land_detected`。PX4 只低頻送 vehicle_status（SITL 間隔 1.4～2.6 s），2 s 會誤判（2026-10-12 改） |
| `spawn_enu` | `[0, (機號−1)×UAV_SPAWN_SPACING, 0]` | 出生點（map ENU）。PX4 的 local position 以出生點為原點，加上它才是 map 座標。**要和 `px4_sitl.sh`、`task_executor` 一致** |

### 3. 交給 BT（正式指派、接受、搶占、排隊）

| 參數 | 預設 | 說明 |
|---|---|---|
| `assign_hold` | 0.4 s | 同一個任務要連續排在路徑第一位這麼久，才發到 `current_task`（2026-10-12 起 0.4，機器狗端 spec §2.3 規則 1：2 個廣播週期；原本 0.6）。協商途中的 10 ms 級來回換手不會傳給 BT；調低要驗證不會造成指派震盪 |
| `failure_exclude_sec` | 60 s | task_result 失敗且 reason 是 TRANSIENT、STOPPED 時，這台多久不再對同一個任務出價（PERMANENT 永久；PREEMPTED 看 `preempt_exclude_sec`） |
| `preempt_exclude_sec` | = `failure_exclude_sec` | reason 是 PREEMPTED（被接管 PREEMPTED_BY_MANUAL）時的排除時間。狗、無人機的 yaml 都設 5 s（2026-10-17）：只擋「回報先到、mode = MANUAL 晚到」的空檔；接管期間靠 MANUAL 不出價，做完回到 AUTO 就能接回（任務還沒人接時） |
| `max_failures` | 0（不啟用） | 同一個任務 TRANSIENT 失敗到這個次數，這台永久不再出價。不啟用時只靠成功率打折：失敗 f 次，出價用成功率 1/(1+f)（期望價值、期望到達時間，`cbba_core/doc/formula/formula_design.md` 第 5 行）（2026-10-17） |
| `orphan_warn_sec` | 30 s | 孤兒任務：任務還開著，但這麼久沒有人得標、也沒有正式指派，就印警告、發 `task_orphaned` 一次（0 = 不檢查）。全隊能做的都被永久排除、不在 AUTO 或失聯時 CBBA 沒有任何訊號；只通知、不處理（2026-10-17） |
| `orphan_no_capable_sec` | 3 s | 孤兒任務 NO_CAPABLE：全隊（自己＋聽得到的載具，閘道不算）沒有一台的平台、能力符合，持續這麼久就報（不用等 `orphan_warn_sec`；3 s 避免剛啟動、鄰居的 AGENT_STATE 還沒到時誤報）。0 = 不檢查（2026-11-14，介面 v2.0） |
| `registry_dir` | 空（或環境變數 `CBBA_REGISTRY_DIR`） | 2-1b 註冊表的目錄（`<repo>/registry`，2026-11-14）：從 `fleet.yaml` 讀自己的平台與能力（取代 `capabilities`）、閘道的機號（取代 `gateways`）；`tools.yaml` 的位元位置要和程式一致，註冊表有錯就拒絕啟動。空 = 照參數 |
| `endurance_s` | 無人機 900 s、狗 0 | 續航換算的能量模型（M1，2026-11-15）：> 0 時每秒耗電 = 100 / endurance_s、每公尺 = 每秒 / `cruise_speed`（多旋翼依時間耗電）；`energy_per_meter`、`hover_energy_per_sec` 有明確給時以它們為準。`cbba_uav.sh` 傳 `SIM_BAT_DRAIN` |
| `gateways` | [200] | 閘道的機號：多跳時判斷閘道在不在線（某個聽得到的鄰居聽得到它）；直接聽得到的閘道不用列也認得（2026-11-14） |
| `gateway_timeout` | 3 s | 這麼久沒聽到閘道（AGENT_STATE、多跳、確認）= 斷線：新的偵測只暫存，恢復後送出 |
| `detection_buffer` | 64 | 還沒確認的偵測上限；滿了丟最舊的 |
| `detection_merge_radius` | 2 m | 同一個偵測器、類別：track_id 相同，或都沒有 track_id 而且相距這麼近 → 新的取代佇列裡的舊的（0 = 不用位置合併） |
| `detection_retry` | 1 s | 送出後這麼久沒確認就重送 |
| `detection_rate` | 5 則/s | 偵測（含重送）每秒最多送幾則（突發 10 則） |
| `publish_announced` | UAV：true；UGV：false | 要不要發 `task_announced`（2026-11-09）。預設只有無人機發（火點去重複），狗照舊沒有這個話題；整合測試 `itest comm／loss --dogs` 給狗 true，才量得到狗的送達。真的狗不用設 |
| `max_queued_fires` | 1 | 執行中任務之後最多保留幾個火警 |
| `max_queue_wait` | 120 s | 沒有期限的任務，排隊時最多等多久（從任務建立時算，不會每輪競標重新起算）。有期限時用期限 |
| `overrun_margin` | 10 s | 執行中的任務超過「開始時估的前往＋停留時間」再加這麼多秒還沒完成（例如無人機懸停監控火點、等地面處置）：不再排在它後面接新任務，已排隊、還沒開始的撤回給別台；更高優先級的搶占照常（2026-10-13，SITL 的 U6） |
| `tick_ms` | 10 ms | 主迴圈週期：收 UDP、跑協定、送封包。改大會讓所有反應變慢 |
| `lock_dir` | `CBBA_LOCK_DIR` → `$XDG_RUNTIME_DIR/cbba` → `/tmp/cbba` | 程序鎖 `agentN.lock` 的目錄（同一機號只能跑一個 cbba_node）。docker 的所有容器共用 `/run/cbba`（主機 `/tmp/cbba_locks`） |

### 4. 能量模型

| 參數 | 預設 | SITL（`cbba_uav.sh`） | 說明 |
|---|---|---|---|
| `safety_reserve` | 20 % | 20 | 做完整條路徑並返航後至少要剩這麼多，否則不出價。PX4 的低電量警告 `BAT_LOW_THR` 是 15%，多留 5% 給估計誤差 |
| `must_return` | true | true | 做完要回返航點：耗電算回程（2026-12-11 起照 `platforms.yaml` 的 `must_return`，參數優先）；false 時只算去程與執行 |
| `energy_per_meter` | 0.5 %/m | 0.022 | 每公尺耗電。**預設值是舊測試值**，刻意放大到 100 m 的場地也碰得到電量限制（滿電只能飛 200 m），和真實的多旋翼差 20 倍以上 |
| `hover_energy_per_sec` | 0.2 %/s | 0.111 | 現場懸停（任務的 `duration_sec`）每秒耗電 |
| `cruise_speed` | 5.0 m/s | 5.0 | 估到達時間用（再乘 `speed_margin` 0.8）。**要和執行者實際的速度一致** |

電量來自 `robot_state.battery`；無人機由轉接節點從 PX4 的 `battery_status.remaining`（× 100）換算。
上面是 `agent_type: UAV` 的預設值；`UGV` 的預設是 0.1 %/m、0.05 %/s、1.0 m/s（佔位值，見 [`ugv_tuning.md`](ugv_tuning.md)）。

SITL 的值是從模擬電池換算的：PX4 的模擬電池依時間線性耗電、和飛多遠無關，續航 `SIM_BAT_DRAIN` = 900 s，
所以懸停 = 100 / 900 ≈ 0.111 %/s，以 5 m/s 前飛 = 0.111 / 5 ≈ 0.022 %/m。
上實機時要用 ulog 的 `battery_status`、`vehicle_local_position` 實際量。

> **電量會決定任務接不接得起。** 例如用預設值、電量 50% 時，可用只有 30%：飛 20 m（10%）＋懸停 60 s（12%）＋返航 17 m（8.5%）
> 就超過了，這個任務沒有人會出價，也沒有任何提示（見最後的已知限制）。

### 5. 出價

| 參數 | 預設 | 說明 |
|---|---|---|
| `energy_weight` | 25 | **時間折扣報酬（TDR，2026-11-15，`doc/formula/tdr_design.md`）**的耗電權重 w_E：路徑報酬 = Σ 成功率 × 價值 × 2^(−到達時間 / half_life) − w_E × 耗電 / 可用電量。用掉全部可用電量相當於少 25 分（2026-11-16 從 50 改成 25，`docs/tdr_experiment_plan.md`）。全隊要一樣 |
| `half_life_by_priority` | [60, 120, 300, 600] s | 任務沒帶 `half_life_s` 時依優先級 P0～P3 的預設：晚到 half_life 秒價值剩一半。0 = 不打折。全隊要一樣 |
| `max_bundle` | 5 | 一台最多同時排幾個任務。限制計算量（約 O(任務數 × n³)）和規劃視野 |
| `coop_bidding` | true | 協同出價（任務欄位補齊 09，2026-11-18，`doc/cb4_design.md`「協同出價」）：依賴的角色等前置角色的里程碑、會合的角色等隊友，出價時當成等待（有效到達 = max(自身、前置里程碑、同步)）。false = 第一階段（只在執行端 gate）。全隊要一樣 |
| `platform_speed` | [0.5, 1.0] m/s | 估別台到達用的平台速度 [uav, quadruped]（再乘 `speed_margin`）；有 `registry_dir` 時預設用 `platforms.yaml` 的 cruise_speed。**要和各平台的 `cruise_speed` 一致** |
| `coop_eta_tolerance` | 2 s | 前置、會合的預估時刻變動超過這麼多才更新（不讓出價跟著位置小幅抖動） |

公式與實驗見 `cbba_parameters.md`。

### 6. 協定

| 參數 | 預設 | 說明 |
|---|---|---|
| `lost_timeout` | 1.5 s | 某台的時間戳 s 這麼久沒更新就判定失聯，釋放它的任務重新分配（規格的 1.5 s）。CBBA_STATE 每 200 ms 一則，1.5 s 約 7 則都沒收到才判定。**全隊要一樣**，否則對同一台的判斷會不一致 |
| `takeover_by_priority` | [10, 15, 30, 30] s | 失聯接手（2026-10-12；2026-11-13 改成依優先級）：持有者已接受（保留、執行中）、失聯後再過 [P0, P1, P2, P3] 秒才撤銷、重新競標。「通訊斷了但還在做」和「墜毀」分不出來：P0（舊型火警）寧可重複、P2／P3（舊型巡檢是 P3）寧可等。**全隊要一樣**（各機自己撤銷） |
| `takeover_fire`、`takeover_patrol` | 10 s、30 s | 舊參數（相容）：`takeover_by_priority` 的預設，P0 ＝ fire、P1～P3 ＝ patrol（只改 patrol 時 P1 也跟著改） |
| `max_packet` | 1200 B | CBBA_STATE 每批（整個 UDP 封包）的上限。任務多時分批，每批 (1200 − 37 − 14 × 建立者數（帶摘要時） − 6 × 機數) / 21 筆；依 mesh 的 MTU 調整 |
| `resend_gap` | 1.0 s | 同一個任務直接推送（最近新增、結束的）、保底重播的最短間隔（協定版本 3；`repair_rate`、`push_recent_sec`、`gap_request_gap`、`digest_period` 也是參數，見第二節「補發」） |
| `completion_retry`、`completion_max` | 1.0 s、10 次 | 完成宣告沒收齊確認時的重送間隔、次數；超過次數就以收到的確認送出 TASK_CLOSE（2026-11-04 開成參數）。高掉包時「完成 → 全隊確認」大約是 `completion_retry × completion_max`：2026-11-03 量到 70% 掉包 11.1 s |
| `cancel_authorities` | `[]` | 除了任務的建立者，可以取消任何任務的機號（授權的管理端）。**全隊要一樣**：收到取消的 TASK_CLOSE 時也用它檢查，不一樣的話有的節點會拒絕取消 |
| `clock_skew_warn` | 0.5 s | 時鐘偏差告警（任務欄位補齊 06，`doc/protocol.md` 第九節）：鄰居（含閘道）CBBA_STATE 帶的送出時刻和本機差超過這麼多就印警告一次，降到一半以下才解除。只告警；0 = 不檢查 |

---

## 二、協定層（`CommConfig`，程式常數）

這些大多沒有開成 ROS 參數，改了要重新編譯（例外：補發的 `resend_gap`、`digest_period`、`gap_request_gap`、`push_recent_sec`、`repair_rate`，
完成確認的 `completion_retry`、`completion_max` 是 cbba_node 參數）。大多數是規格書的數字，或和其他參數有連動，不建議單獨改。

### 傳送時機

| 常數 | 值 | 說明 |
|---|---|---|
| `state_period` | 0.2 s | CBBA_STATE 週期（規格的 AGENT_STATE：每架每秒 5 次） |
| `status_period` | 0.5 s | AGENT_STATE（載具狀態）週期 |
| `min_gap` | 0.01 s | 分配表有變動時立即送出，兩則之間最短間隔 |
| `fast_period`、`fast_max` | 0.05 s、60 次 | 和鄰居的得標者不一致時，每 50 ms 重送，同一步最多 60 次（3 s）。規格的「50 ms 沒進展就重送」 |
| `stable_steps` | 3 | 連續 3 個週期（0.6 s）分配不變才算收斂。log 的「收斂」通常在變動後約 0.5 s 才印 |

### 鄰居與失聯

| 常數 | 值 | 說明 |
|---|---|---|
| `neighbor_timeout` | 1.5 s | 這麼久沒直接收到某台的任何封包，就不算直接鄰居。影響完成確認要等誰、轉送的判斷、開機同步 |
| `lost_timeout` | 1.5 s | 見上（ROS 參數）。和 `neighbor_timeout` 不同：多跳時 A、C 不是直接鄰居，但 A 的 s 經由 B 一直更新，C 不會判定 A 失聯 |
| `reevaluate_period` | 1.0 s | 每秒依目前的位置、電量重算手上任務的分數 |

### 補發

| 常數 | 值 | 說明 |
|---|---|---|
| `resend_gap` | 1.0 s | 同一個任務直接推送（最近新增、結束的）的最短間隔 |
| `digest_period` | 1.0 s | 收斂後多久在 CBBA_STATE 帶一次壓縮摘要（協定版本 3；不一致時每次都帶） |
| `gap_request_gap` | 0.5 s | 同一個（鄰居, 建立者）的缺口請求最短間隔；掉包時靠它重複請求 |
| `push_recent_sec` | 10 s | 摘要不同時，不等請求直接推送這麼久之內新增、結束的任務（高掉包時一來一回很難成功） |
| `repair_rate` | 8000 B/s | 補發（SYNC_BATCH）的平均上限；晚加入、重開機時補齊的速度也受它限制（約 90 B／已結束的任務） |
| `repair_burst` | 2400 B | 補發 token bucket 的容量 |
| `stats_log_sec` | 10 s | 節點每隔多久印一次「封包統計」（送出的 kB/s、各種封包則數、缺口請求、補發筆數）；0 = 不印 |
| `replay_period` | 5.0 s | 保底重播：每 5 s 輪流重播一個已知任務。摘要比對漏掉時的最後安全網 |

### 完成確認

| 常數 | 值 | 說明 |
|---|---|---|
| `completion_retry` | 1.0 s | 完成宣告沒收齊確認時，每秒重送一次（每次換新 sequence） |
| `completion_max` | 10 次 | 超過次數就以已收到的確認送出 TASK_CLOSE。宣告後才失聯的飛機不再等 |

### 開機同步

| 常數 | 值 | 說明 |
|---|---|---|
| `join_wait` | 1.5 s | 剛啟動時，這麼久都沒聽到任何鄰居＝單獨一台，可以開始送出自己建立的任務 |
| `join_timeout` | 5.0 s | 有鄰居但摘要一直對不上時最多等這麼久；之後照樣開始 |

摘要和任一鄰居相同時會立刻開始，不用等。目的是重開機後先補回既有任務，BT 重用了開機前的 task_id 時才查得出來
（不送出，log 印「和已知的 task_id 重複」）。

### 其他

| 常數 | 值 | 說明 |
|---|---|---|
| deadline_ms = 0 | 300 s | 收到沒有截止時刻的任務時用 |

### 封包層（`wire_header.hpp`）

| 常數 | 值 | 說明 |
|---|---|---|
| `SessionFilter` 的 `window` | 4096 號 | 每個發送者的滑動視窗：視窗內沒收過的接受（亂序也接受），收過的、比視窗還舊的丟掉。新的 session（重開機）接受，舊 session 的丟掉 |
| `RelayDeduper` 的 `memory` | 60 s | 轉送事件的去重複記多久。鍵是（封包種類, origin_id, origin_session, origin_seq） |

---

## 三、出價公式（`ScoringParams`，程式常數）

| 常數 | 值 | 說明 |
|---|---|---|
| `speed_margin` | 0.8 | 規劃用速度 = `cruise_speed` × 0.8，把到達時間估晚一點，寧可以為會遲到也不要答應了卻趕不上 |
| `score_epsilon` | 1e-3 | 分數相差在這以內視為平手，由機號小的得標。分數用 float32 傳，精度約 1e-5 |
| `rebid_threshold` | 0.1 | 重新評估時，分數變動超過 10% 才更新。避免分數小幅抖動讓任務在兩台之間換手 |

`energy_weight`、`half_life_by_priority`、`max_bundle` 已開成 ROS 參數（見上）。2026-11-15 換成 TDR 時拿掉 `battery_weight`、`cost_ref`、`time_ref`、`min_deadline`（舊公式見 `doc/formula/formula_design.md`）。

---

## 四、任務本身的欄位（`swarm_interfaces/Task`）

BT（或 `cbba_task.sh`）建立任務時給的值，也是出價的一部分：

| 欄位 | `cbba_task.sh` 預設 | 說明 |
|---|---|---|
| `task_id` | 機號 × 65536 + 流水號 | 建立者必須是自己。**同一輪不能重複**，重複的會被拒絕 |
| `type` | 1（AIR_RECON） | 無人機只接 AIR_RECON；GROUND_INTERVENTION、PATROL 只有地面載具接 |
| `position` | z = 0 | map ENU。AIR_RECON 的 z 會被拉到 `recon_altitude` |
| `value` | 80 | 任務價值，分數的上限。火點與例行點的建議值見 `cbba_parameters.md` |
| `duration_sec` | 5 s | 現場停留時間，會算進懸停耗電（`hover_energy_per_sec` × 秒數）。停留久的任務很吃電 |
| `deadline_sec` | 300 s（0 也當 300） | 從建立起算的期限，軟限制。TASK_ANNOUNCE 傳的是絕對截止時刻，轉送、補發都不會把期限往後推 |

---

## 五、SITL 的設定（`docker/scripts`）

| 環境變數 | 預設 | 用在哪 | 說明 |
|---|---|---|---|
| `SIM_BAT_DRAIN` | 900 s | `px4_sitl.sh`、`cbba_uav.sh` | PX4 模擬電池的續航，也用來換算能量模型。**sim 和 uav 兩邊要一樣**。PX4 自己的預設是 60 s |
| `SIM_BAT_MIN_PCT` | 20 % | `px4_sitl.sh` | 模擬電池降到這裡就停住（= 安全存量，不會觸發 PX4 的低電量 failsafe）。PX4 預設 50% |
| `CBBA_SPEED` | 5.0 m/s | `cbba_uav.sh` | 同時給 `cbba_node` 的 `cruise_speed` 和 `task_executor` 的 `cruise_speed` |
| `CBBA_ALTITUDE` | 5.0 m | `cbba_uav.sh` | 同時給 `cbba_node` 的 `recon_altitude` 和 `task_executor` 的 `altitude` |
| `UAV_SPAWN_SPACING` | 2.0 m | `.env` | 出生點沿 y 方向的間隔；`px4_sitl.sh`、`px4_state_bridge`、`task_executor` 都讀它 |
| `EXEC_ARGS` | — | `cbba_uav.sh` | 額外給 `task_executor` 的參數，例如分層高度 `-p altitude:=7.0` |

模擬電池只在解鎖時下降，上鎖後回到 100%。

`task_executor`（代替 BT）自己的參數見 `px4_waypoint_node/README.md`：`altitude`、`cruise_speed`、`reach_tolerance`（0.5 m）、`rate_hz`（10 Hz）、`spawn_enu`。

---

## 六、要互相一致的參數

這些不一致的話，不會報錯，但分配和執行會悄悄地對不上：

| 一致的範圍 | 參數 | 不一致會怎樣 |
|---|---|---|
| 全隊（含機器狗） | `udp_group`、`udp_port`、`lost_timeout`、`takeover_by_priority`、`cancel_authorities`、協定版本 | 收不到彼此、對同一台的失聯判斷不同、有的節點拒絕取消；版本 1 和版本 2 的節點互相拒收 |
| 全隊 | 機號不重複 | 兩台宣布同一個 task_id（log 會印「task_id 衝突」） |
| 每台的 CBBA 與執行者 | `cruise_speed` ↔ 執行者速度 | 到達時間估錯，期限判斷不準 |
| 每台的 CBBA 與執行者 | `recon_altitude` ↔ 執行者飛行高度 | 距離、耗電估錯 |
| 每台的轉接節點與執行者 | 轉接節點 `spawn_enu` ↔ PX4 出生點 ↔ 執行者 `spawn_enu` | 位置差一個出生點的偏移，飛到錯的地方 |
| 每台的轉接節點與 CBBA | `agent_id`、`px4_ns` ↔ `agent_id`、`ns` | 收不到 robot_state（或機號不對被略過），永遠不參與出價 |
| CBBA 與電池 | `energy_per_meter`、`hover_energy_per_sec` ↔ 實際耗電 | 接了做不完，或做得完卻不接 |
| 全隊 | 系統時鐘（chrony） | 時間戳 s 判斷錯誤：誤判失聯或不失聯；閘道的時鐘偏了，全隊看到的 release、期限、expires 跟著平移（`clock_skew_warn` 告警，`doc/protocol.md` 第九節） |
| 全隊 | `coop_bidding`、`platform_speed` ↔ 各平台的 `cruise_speed` | 同一個依賴角色各台估的等待不同，出價基準不一致 |

---

## 七、已知限制

1. **已結束的任務不回收**：一直記著，避免延遲的封包把它加回來。每個任務約 100 B，任務多到上萬才需要考慮。
   協定版本 1 的「每台約 32 個任務」限制已經沒有了。
2. **沒有飛機接得起的任務沒有提示**，會一直留在競標池直到期限。
3. **執行中的任務可能被搶**：別台穩定地出價更高時，任務會換手（CBBA 本來的行為）。`assign_hold` 只擋掉短暫的換手。
4. **能量模型還沒校正**：預設值是舊測試值，SITL 的值只對齊模擬電池，不代表實機。

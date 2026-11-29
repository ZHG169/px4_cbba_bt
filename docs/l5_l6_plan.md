# L5 事件狀態機＋L6 任務生成：實作規劃（2026-11-23，使用者已確認第 6 節的決定）

來源：〈2-1 監視事件轉 CBBA 任務〉第一、二、三節與第五節階段 1；〈2-1b〉第六、七節。使用者 2026-11-23：L1～L8 都是使用者負責，
先做 L5＋L6。這兩層把「偵測」變成「CBBA 任務」：目前 itest 裡的假 Planner（寫死在 `itest.py` 的 TEMPLATES）就是要被取代的東西。

## 0. 現在已經有的（不重做）

| 已有 | 在哪裡 |
|---|---|
| 偵測傳到閘道：Detection → DETECTION 封包 → 閘道發 `/gcs/detections`（斷線暫存、2 m 合併） | cbba_node（M0 第 5 步） |
| 注入：`/gcs/inject_task`（冪等鍵 incident_id＋role＋revision、角色組、改版、核准、TaskSpec 檢查、區域檢查） | 閘道 |
| 回饋：`/gcs/incident_updates`（UAV 更新位置）、`/gcs/fallback_request`、`/gcs/task_orphaned`、`/gcs/task_reports`、`/gcs/approvals`、`assignments` | 閘道 |
| 參數：`event_types.yaml` 的 trigger、accumulate、associate、vlm、cost、locate、default_rule、priority、expires_s | 註冊表 |
| 位置：`site-config/yard` 的 zones（屬性 restricted、high_voltage、no_entry、policies）、pois（各區 front／rear／overwatch 觀察點）、devices（設備與觀察姿態）、docks | site-config |
| 格式：Event（`registry/api.md` 第 6 節）、TaskSpec 組（第 4 節：roles、coupling、fallback_template） | api.md |

## 1. 架構

```
機器人／攝影機的偵測 ──► 閘道 cbba_node ──/gcs/detections──►  event_manager（新，GCS 上另一個節點）
                                                              │ L2 時序累積、L3 關聯（同一件事合併）
                                                              │ L4 VLM 驗證（介面＋逾時退化；VLM 本身之後做）
                                                              │ L5 事件狀態機、派遣門檻
                                                              │ L6 範本展開（event_rules.yaml）→ TaskSpec 組 → 檢查
                                                              ▼
                                         /gcs/inject_task（每個角色一個）──► 閘道 ──► CBBA
   /gcs/incident_updates、fallback_request、task_orphaned、task_reports、assignments ──► event_manager（更新狀態、改版、降級）
   event_manager ──► /gcs/incidents（IncidentState，給控制中心、影片）、事件日誌
```

- **新套件 `swarm_events`**（C++，和 `swarm_cbba` 一樣分兩層）：
  - 不依賴 ROS 的函式庫：`IncidentManager`（L2、L3、L5）、`RuleExpander`（L6）、`EventRules`（讀 `event_rules.yaml`）。用 gtest 測，可用模擬時間。
  - 很薄的節點：`event_manager_node`，只負責話題和服務。
- **為什麼不放進閘道的 cbba_node**：閘道是 CBBA 協定節點，只管任務的建立、同步、監控、關閉（11/13 的定義）。事件判斷、範本會常常調，另一個程序可以單獨重開，不影響 CBBA。這也和 2-1 的流水線一致：L5～L6 是任務生成器，L7 才是閘道。
- 註冊表、site-config 的載入沿用 `swarm_cbba/registry.hpp`；TaskSpec 檢查沿用 `spec_validator`。展開完先在本機檢查，閘道注入時會再檢查一次。

## 2. L5 事件狀態機（含 L2、L3 的邏輯）

L2、L3 一起放進來：沒有累積和關聯，就沒有「候選事件」可以進狀態機。這兩層都是純邏輯，參數已經在 `event_types.yaml` 裡。L1 偵測器、L4 VLM 模型之後再做。

### 2.1 狀態（照 2-1 第一節 L5）

```
CANDIDATE ──L2 分數 ≥ θ_on 且持續 min_duration──► VERIFYING ──VLM 否定──► REJECTED
                                                   │ 信心 ≥ θ_high ──► CONFIRMED ──展開完整範本──► DISPATCHED
                                                   │ θ_low ≤ 信心 < θ_high ──► NEEDS_CHECK ──展開確認範本（1 隻）──► DISPATCHED
                                                   │ 信心 < θ_low ──► 只記錄（LOGGED）
DISPATCHED ──有角色到場──► ON_SITE ──必要角色都完成──► RESOLVED
                         │ 確認任務回報「沒有目標」或值班判定 ──► FALSE_ALARM
DISPATCHED／ON_SITE ──P0 逾時沒人得標、整組失效、值班升級──► ESCALATED（發 fallback 或交給值班）
任一狀態 ──expires_s 到了──► EXPIRED
```

### 2.2 各層的做法

| 項目 | 做法（起始值照 `event_types.yaml`） |
|---|---|
| 偵測進來 | 依 label 找偵測器、事件類型；`score < min_score` 丟掉；`trigger` 不符的丟掉，包括 `zone_attr`（偵測位置所在區域要有這個屬性）和 `time_rule`（`off_hours` 等，時段用節點參數） |
| L3 關聯 | 同一事件類型、還沒結案的事件：同 `track_id` 優先；沒有 track_id 時 `associate.r_m` 內最近的那個（**2026-11-27 起不看隔多久**：原本超過 `dt_s` 就開新事件，處理完還沒結案的火被巡邏的無人機再看到會再派一次）；`dt_s` 只用在雙方 track_id 不同時（dt_s 內才沿用）→ 併進去（加來源、更新位置）；否則開新的候選 |
| L2 累積 | **照 2-1 原文用 log-odds**：`s ← λ·s + log(p/(1−p))`，`s ≥ θ_on` 持續 `min_duration_s` 成立，`s < θ_off` 取消候選（遲滯）。`event_types.yaml` 現在的說明寫「加 score」，要改成 log-odds（見第 6 節決定 3） |
| 融合信心 | 沒有 VLM：`p = sigmoid(s)`；有 VLM：用 VLM 校準後的信心（介面先帶 `confidence`，校準之後做） |
| L4 VLM 驗證 | 有 `vlm` 的事件類型：發 `/gcs/vlm_request`，等 `/gcs/vlm_result`（verdict confirmed／rejected／uncertain＋confidence）。`timeout_s` 到了照 2-1 退化：P0（火、煙）直接用 L2 的信心；P2（遺留物）延後再試一次。現在沒有 VLM，測試用假的 VLM 節點回結果 |
| 派遣門檻 | `θ_low = C_false / (C_false + C_miss)`（例如 fire 1/21 ≈ 0.05、left_object 1/4 = 0.25）；`θ_high` 每個事件類型可設，預設 0.8（新欄位 `dispatch.theta_high`） |
| 去重、改版 | 已派遣的事件又收到同一件事的偵測：附加來源；位置移動超過 `retarget_threshold_m`（3 m，和閘道一致）才 `revision + 1` → L6 重新展開，只有 TaskSpec 變了的角色改版（就是 itest G6 的邏輯，從假 Planner 搬過來）。UAV 的 `incident_updates`（位置更新、定位）走同一條路 |
| 升級 | `task_orphaned` P0_UNASSIGNED、GROUP_BROKEN 或 `fallback_request` → ESCALATED。有 `fallback_template` 就展開那個規則（新的子事件 id）並發給值班；沒有就只通知值班 |
| 結案 | 從 `assignments`、`task_reports` 判斷：必要角色都 DONE → RESOLVED；確認任務的回報帶「沒有目標」→ FALSE_ALARM（判斷方式見決定 4）；值班可以用服務 `/gcs/resolve_incident` 結案或標誤報 |
| 過期 | `expires_s`：展開的任務帶同樣的 expires（閘道會發 TASK_CLOSE reason 3）；事件標 EXPIRED |
| 輸出 | `/gcs/incidents`（新訊息 `IncidentState`：event_id、type、state、revision、confidence、位置＋不確定半徑＋區域、來源、group_id、任務、原因；內容變了才發）＋事件日誌 `<state_dir>/incidents.log`（每次轉換一行，同一個 event_id 可重播，照 2-1 第三節） |
| 重開 | 開著的事件存檔（像閘道的 `gateway_state_file`），重開沿用 event_id、group；閘道注入是冪等的，不會重複建任務 |

## 3. L6 任務生成：`event_rules.yaml`＋展開器

### 3.1 規則格式（放 `site-config/<場域>/event_rules.yaml`：觀察點、語音範本跟場域有關）

```yaml
schema_version: "1.0"
rules:
  perimeter_intrusion:
    requires_approval: false            # 沒寫照事件類型
    roles:
      - role: aerial_overwatch
        platform: uav
        required_capabilities: [mobility_air, rgb_camera]
        optional: true
        skip_satisfies: true
        location: {poi: overwatch}       # 事件所在區域、這個平台、role=overwatch 的觀察點；找不到就用 fallback_offset
        fallback_offset: [0, 0]
        steps:
          - {action: go_to}
          - {action: track, object: "person:{incident.track_id}", params: {duration_s: 30}}
      - role: front
        platform: quadruped
        required_capabilities: [mobility_ground, rgb_camera, speaker]
        location: {poi: front}
        fallback_offset: [3, 0]
        steps:
          - {action: go_to}
          - {action: inspect, object: person, params: {duration_s: 3},
             wait_for: [{role: aerial_overwatch, milestone: target_localized}], sync: front_rear}
          - {action: speak, params: {template: intrusion_warning}}
      - role: rear
        ...
    coupling: {all_or_nothing: true, distinct: [front, rear], sync_window_s: 15}
    fallback_template: single_dog_verify
  fire_response: ...
  single_dog_verify: ...                # NEEDS_CHECK、fallback 用的「派 1 隻確認」
  thermal_check: ...                    # 熱異常：location {asset: "{incident.asset}"}（設備的觀察姿態）
  left_object_check: ...
```

- 角色之間用**名稱**互相參照（`wait_for.role`、`distinct`），展開器換成 `role_index`／位元遮罩。現在 itest 的範本是手寫 `role_index` 和遮罩。
- 位置照 api.md 第五節：`{poi: <role>}`（依事件所在區域、平台挑觀察點，多個時取最近）、`{asset: …}`、`{zone: …}`、`{incident}`（事件位置）、`fallback_offset`。
- **展開時的可達性**（2-1 第三節「目標點不可達 → 移到最近的可達觀察點」）：觀察點落在這個平台不能進的區域，就移到最近的安全點，並記在 Event 日誌。這是把 itest 的 preflight 搬進正式的展開器。
- 檢查：展開後跑 `spec_validator`（格式、詞彙、參數、位置、步數、平台、區域、風險 → 核准），**再補 PLN-2 缺的兩層**：
  - 機隊可行性：非 optional 角色要有存活、能力符合的載具；沒有就改展開 fallback 或交給值班。
  - 續航：用 `platforms.yaml` 估往返加作業時間，對每台可能的載具都不夠就標警告。
- 注入：每個角色呼叫一次 `/gcs/inject_task`，帶 incident_id、event_type、task_type、證據、`requires_approval`、`fallback_template`。

## 4. 分三批做（每批單獨可測）

| 批 | 內容 | 測試 |
|---|---|---|
| **A：L6 展開器** | `event_rules.yaml` 格式＋載入檢查；`RuleExpander`（位置、代換、角色名稱 → index／遮罩、可達性、改版只動有變的角色）；PLN-2 補機隊可行性、續航；節點先提供服務 `/gcs/expand_incident`（給一個 Event 就展開注入） | gtest（展開結果、改版、可達性、錯誤規則）；節點腳本：注入 Event → 閘道收到正確的角色組 |
| **B：L5 狀態機＋L2、L3** | `IncidentManager`（關聯、累積、觸發條件、門檻、狀態轉換、去重改版、升級、結案、過期、存檔）；`IncidentState` 訊息、`/gcs/incidents`、事件日誌；VLM 介面＋假 VLM | gtest（每個轉換、遲滯、關聯、門檻、退化、重開）；節點腳本：連續假偵測 → 事件 → 任務 → 結案 |
| **C：換掉 itest 的假 Planner，補 2-1 階段 1 的案例** | itest group 改成「偵測 → event_manager」（G14、G15 不再呼叫 `plan_from_detection`）；新增 2-1 的案例 3（中信心只派 1 隻）、5（兩事件同時、依優先級）、6（小位移不重新拍賣）、9（告警風暴，若做第 5 節的合併） | itest group 全過＋新案例 |

估計：A 約 2～3 天、B 約 3～4 天、C 約 2 天（不含等待測試）。M2（12/18）要求展開器、檢查器、EVT-1，這三批做完就涵蓋了。

## 4.1 A 批的實作（2026-11-23 測過）

- `site-config/yard/event_rules.yaml`：perimeter_intrusion、fire_response、single_dog_verify（**和 itest 寫死的範本一樣**，
  回歸用）、smoke_check、thermal_check、left_object_check。角色加 `retarget`（false：事件位置更新時不跟著改；入侵的空中追蹤、observer）
- `swarm_events`（新套件）：`event_rules.hpp/.cpp`（讀檔、`checkEventRules`）、`expander.hpp/.cpp`（`expand`：位置、preflight、
  代換、wait_for 角色名稱 → role_index、TaskSpec 檢查、機隊可行性 FLEET_INFEASIBLE、續航 ENDURANCE 警告；`changedRoles`；
  `zoneAt`、`forbiddenZone`、`safeAnchor`）、`event_manager_node.cpp`（`/gcs/expand_incident`，**只回傳規劃結果，不注入**）
- `swarm_cbba` 匯出函式庫 `swarm_cbba_registry`（registry、spec_validator；原本的執行檔不變）
- `swarm_interfaces` 2.10.0：`PlannedRole.msg`、`ExpandIncident.srv`
- 測試：`test_expander`（13 項：三個範本和 itest 一樣、poi、preflight、設備觀察姿態、機隊可行性、續航、改版只動 front／rear、
  錯誤的規則）、`swarm_events/test/expand_iface.sh`（X1～X6，X6 確認閘道沒有收到任務）
- itest group 的 G14、G15、G5／G7 **這批不改**（照舊用假 Planner，當回歸）；C 批才換成 event_manager

## 4.2 B 批（2026-11-23 起；分 B1 純邏輯、B2 節點）

**B1（2026-11-23 測過）**：`swarm_events/incident_manager.hpp/.cpp`（`IncidentManager`，不依賴 ROS、不注入）：
- 偵測 → 偵測器、label、min_score → 事件類型 → 觸發條件（zone_attr、time_rule；上班時段 `on_hours` 8～18 時）
- L3 關聯：同類型、沒結案、同一個 track_id 優先，否則 `r_m` 內最近的（不看時間；2026-11-27）→ 併進去（位置跟著最新的偵測）
- L2 累積（log-odds）：`s ← λ·s + logit(score)`；沒有新偵測超過 1 s 每秒乘 λ 遺忘；`theta_on` 持續 `min_duration_s` → 驗證／決定；候選期間 `< theta_off` 取消
- L4 介面：有 vlm 且 `vlm_enabled` → VLM_REQUEST；rejected → REJECTED、uncertain 最多派確認；逾時：P0、P1 用 L2 決定，P2、P3 再送一次
- L5：信心 ≥ `dispatch.theta_high`（註冊表新欄位，預設 0.8）→ CONFIRMED → 派預設範本；≥ θ_low（cost）→ NEEDS_CHECK → 派範本的 fallback_template；
  其他 LOGGED。證據變強會升級（LOGGED → 派、確認 → 完整範本）。派遣後：到場 ON_SITE、必要角色都完成 RESOLVED、E_TARGET_LOST 或值班 → FALSE_ALARM、
  升級 ESCALATED（派 fallback 子事件，子事件結案原事件跟著結案）、`expires_s` → EXPIRED；incident revision 或偵測移動 > 3 m → REPLAN
- 輸出動作（DISPATCH、REPLAN、VLM_REQUEST、NOTIFY）＋轉換紀錄；`save`／`load`（開著的事件與編號）
- 測試 `test_incident_manager`（14 項，含 2-1 案例 2、3、10）

**B2（2026-11-23 測過）**：`event_manager_node.cpp` 接上 `IncidentManager`：
- 訂 `detections`、`incident_updates`、`task_closed`（DONE／CANCELLED）、`task_reports`（失敗碼）、`assignments`（ASSIGNED／ACTIVE）、
  `fallback_request`（同一個 failure_version 只處理一次）、`task_orphaned`（只處理沒有 fallback_template 的角色）、`vlm_result`；訂閱一律 volatile
- DISPATCH／REPLAN：展開 → 對角色呼叫 `inject_task`（incident_id = 事件編號、role、revision 每次 + 1）；REPLAN 只注入 `changedRoles`；
  換範本（確認升級成完整範本）時對舊範本多出來的角色發 `cancel_task`；展開失敗、注入被拒 → ESCALATED＋通知值班；`auto_dispatch false` 時只判斷不注入
- 輸出：`incidents`（`EventIncident`，內容變了才發）、`vlm_request`、`operator_notices`（std_msgs/String）；服務 `resolve_incident`
- 存檔：`state_dir` 的 `event_manager_state.yaml`（開著的事件＋角色對應的 task_id）、事件日誌 `incidents.log`；重開讀回
- swarm_interfaces 2.11.0：`EventIncident`、`VlmRequest`、`VlmResult`、`ResolveIncident`
- 測試：`swarm_events/test/incident_iface.sh`（N1～N7）
- **還沒接的**：ON_SITE（到場）沒有資料來源——閘道沒有對外發 task_progress（C 批做，見 4.3）；VLM 服務本身（只有話題）

## 4.3 C 批的決定（使用者 2026-11-23）

| # | 決定 |
|---|---|
| 1 | **閘道統一發布角色／任務進度**（目前閘道收得到 TASK_PROGRESS，但沒有對外發布）；event_manager **依有效版本聚合**（只算目前正式指派版本、目前 revision 的進度，換人、改版後的舊進度不算），事件狀態 **DISPATCHED → ON_SITE → EXECUTING → RESOLVED**（比 B 批多 EXECUTING：有必要角色開始執行第一個非移動的步驟） |
| 2 | C 批補 2-1 階段 1 的 **案例 3（中信心只派 1 隻確認）、5（兩事件同時、依優先級）、6（移動入侵者、小位移不重新拍賣）、9（告警風暴合併成區域巡查）**；案例 9 要在 event_manager 加「同一區同時告警任務設上限、超過就合併成區域巡查並通知值班」 |

C 批的內容（照上面）：閘道發布角色進度 → event_manager 聚合（ON_SITE、EXECUTING）→ itest group 換掉假 Planner
（偵測串流 → 閘道 → event_manager → 展開 → 注入；G5／G7 的降級改由 event_manager 收 fallback_request 派子事件）→ 補案例 3、5、6、9。

## 4.4 C 批的實作（2026-11-23 測過：單元 16＋14 項、`incident_iface.sh`、itest `20261123_113449_group` 31／31）

| 項目 | 做法 | 程式 |
|---|---|---|
| 閘道發布角色進度（決定 1） | `TaskAssignment` 加 `progress_assign_version`、`progress_revision`、`progress_executor`、`phase`、`step_index`、`milestones`（有效的，cbba_node 依指派版本、incident revision 判斷過）：和分配放同一則，使用的人一次拿到一致的快照；`assignments` 內容變了才發，進度變了也會發。swarm_interfaces 2.12.0 | `swarm_cbba/src/cbba_node.cpp`（`publishAssignments`）、`TaskAssignment.msg` |
| 依有效版本聚合 | event_manager 只算 `progress_assign_version == assign_version`、`progress_revision == revision`、RESERVED／ACTIVE 的進度：`started` → 角色 EXECUTING、`arrived` 或 phase ARRIVED／ARRIVED_WAITING → ARRIVED；phase EN_ROUTE、ACCEPTED 不算到場（同一次指派改版後重新出發）。事件由全部角色重新聚合：有角色到場 ON_SITE、有**必要**角色開始執行 EXECUTING（optional 的只算到場）、必要角色都完成 RESOLVED；**可以退回**（換人、改版後舊進度不算，原因寫「舊進度不算」）。task_closed 先到的角色不會被晚到的 assignments 改回去 | `IncidentManager::aggregate`、`event_manager_node` 的 `roleOf` |
| 核准 | 訂閘道的 `approvals`：INJECTED → 記角色的 task_id（B 批漏掉：要核准的角色注入時 task_id 是 0，之後一直對不到）；REJECTED → 當成值班判定誤報（FALSE_ALARM）。參數 `approval_event_types`（場域政策：這些事件類型的派遣一律要核准；注入時才讀，可以 `ros2 param set`） | `onApproval` |
| 誤報、拒絕時取消 | 事件變成 FALSE_ALARM／REJECTED 時，取消它還開著的角色任務（`cancel_task`） | `cancelClosedEvents` |
| 證據 | 偵測的 `attrs`（JSON）帶 `snapshot_uri`、`clip_uri`、`evidence_uri` → 事件記分數最高的那筆；注入時帶 `evidence_uri`（沒有就用截圖）、`evidence_confidence`（事件信心）、`snapshot_uri`、`clip_uri`、`camera_ids`（偵測的 source） | `Evidence`、`expandAndInject` |
| 案例 9 告警風暴（決定 2） | 要派遣的事件（CONFIRMED、NEEDS_CHECK）所在區域（`zoneAt` 的最小區域）已有 `storm_max_per_zone`（3）件派遣中的事件，或那一區已有開著的區域巡查 → 不各自派，併進區域巡查（新事件 `storm`，規則 `storm_rule` = `zone_patrol`，`{incident.zone}` 代換成那一區）→ MERGED、通知值班；巡查結案 → 併進來的事件一起結案。已經派過（中信心升級）、降級子事件不併。0 = 不合併 | `absorbIntoStorm`、`event_rules.yaml` 的 `zone_patrol`、`task_types.yaml` 的 `area_patroller`（30）、`zone_patrol`（11） |
| 案例 3、5、6 | 3（中信心只派 1 隻）、6（小位移不重新展開）B 批已經做在 `IncidentManager`；5（兩事件、依優先級）靠範本帶的優先級，CBBA 的搶占、排隊。這三個都在 itest 驗 | — |
| 新狀態 | 事件 EXECUTING、MERGED；角色 EXECUTING（`EventIncident.msg` 的說明跟著改） | `incident_manager.hpp` |
| 規則檢查 | location 的值含 `{incident.` 時不檢查場域裡有沒有（展開時才知道） | `event_rules.cpp` |
| itest group | 拿掉假 Planner（TEMPLATES、plan_from_detection）；`cbba_gcs` 跑 event_manager＋`fake_vlm.py`；偵測用串流。G14、G14D、G15、G18、G19 走 event_manager（G14D 改成「同一個入侵者的偵測繼續送 → 還是同一個事件」；G18 的核准由 `approval_event_types` 打開、拒絕後事件 FALSE_ALARM；G19 的證據來自偵測的 attrs）；G6 改成 event_manager 收 incident_updates 自己重新展開（入侵者從 Z_HV_B 走到 Z_HV_C，front／rear 的觀察點都換）；G5 改成「入侵事件、只剩 1 隻狗」→ 閘道整組取消＋FallbackRequest → event_manager 升級、派降級子事件（G7）。新增 E6、EP1（場景一）、EP2（場景二 G9 的接手）、場景四 E3、E5、E9，共 31 項 | `docker/itest/itest.py`、`fake_vlm.py`、`config.json`、`animate_group.py` |

測試時遇到、已修：`fireAt` 把兩次偵測寫在同一個 `join(...)` 的引數裡，gcc 從右邊求值、時間倒過來（測試的問題）；E9 的巡查排在前 3 件火警的 P0 空中監看後面，測試改成先由值班結掉那 3 件再做巡查。

單元測試：`test_incident_manager` 加 `ProgressAggregatesAndFallsBack`、`AlarmStormMergesIntoZonePatrol`（16 項）；`test_expander` 加
`ZonePatrolUsesIncidentZone`（14 項）。節點腳本 `incident_iface.sh`（N1～N7）照舊當回歸（N3 的比對改成「任何狀態 -> RESOLVED」：角色 DONE 會先聚合成 EXECUTING 再結案）。

## 4.5 接伯宇的部分：值班規則 R1～R5、轉換器、禁區遮罩（2026-11-23 測過：單元 20＋14 項、`watch_iface.sh`、`incident_iface.sh`、itest `20261123_181022_group` 31／31）

照 `docs/event_pipeline_unification.md` 第 5 節（`swarm_events` 當唯一的事件流水線，伯宇的 `event_bridge` 退場；他定案的規則搬過來）：

| 項目 | 做法 |
|---|---|
| R1 誤報冷卻 | 事件 FALSE_ALARM → 記一筆 `Cooldown`（類型、位置、半徑 max(3 m, 關聯半徑)、到期 `false_alarm_cooldown_s` 300 s）；冷卻中同類型、範圍內的偵測不開事件（只記一行 log）；存檔帶著 |
| R2 到不了兩次 | 角色 FAILED、`E_UNREACHABLE` 或 `E_TIMEOUT` 累計 `max_unreachable`（2）次（不分哪一台）→ ESCALATED（UNREACHABLE）、CANCEL、之後的 fallback 不派子事件、有人接手也不回 DISPATCHED |
| R3 判真 | `IncidentManager::confirmReal`：派遣中才有效；`upgrade_on_real` 時中信心的確認任務加派完整範本。`ResolveIncident.srv` 加 `verdict`（RESOLVE、FALSE_ALARM、REAL；swarm_interfaces 2.13.0） |
| R4 升級後 | 只通知值班的升級（沒有可降級的範本）標 `escalated_recoverable`：有角色 ASSIGNED 以上 → 回到 DISPATCHED、通知；升級中又有偵測，通知最多每 `escalated_notify_s`（30 s）一則 |
| 事件結束取消任務 | 新的 Action `CANCEL`：**任何終態**（含 RESOLVED，伯宇 11/18 定案：結束了狗不該繼續做，optional 的空中角色也一樣）都取消還開著的角色任務；取代 C 批只在誤報、拒絕時取消 |
| R5 站位距離 | `fire_response` 的地面角色 `go_to` 帶 `standoff_m: 2.5` |
| R8 轉換器 | `scripts/watch_to_detection.py`：`/intruder_watch/detections` 的框（counted）→ `Detection`（person → `person_yolo_v1`、fire／smoke → `fire_smoke_yolo`；source `fixed_camera:<cam>`、track_id、attrs） |
| R7 禁區遮罩 | `scripts/zones_to_keepout.py`：no_entry 含平台的區域 → map_server 的 pgm＋yaml＋KeepoutFilter 參數片段（往外 0.3 m）；假身體的繞路抽成 `docker/scripts/zone_path.py`，itest 的 ros_bridge 和 demo 的 `fake_nav_body.py`（yard 才用）共用 |

單元測試：`test_incident_manager` 加 `FalseAlarmCoolsDownTheSpot`、`UnreachableTwiceEscalatesAndCancels`、
`EscalatedWithoutFallbackRecoversAndThrottlesNotices`、`OperatorConfirmsReal`（20 項）；節點腳本 `swarm_events/test/watch_iface.sh`（W1～W4 轉換器、K1 遮罩）。itest group 的影響：事件 RESOLVED 時會取消
還開著的 optional 角色（場景一火警的空中角色在地面角色做完後被取消，`finish_role` 多等 10 s 找不到持有者）。

## 4.6 和伯宇的規則逐條對齊、事件狀態確認（2026-11-25；階段一測過：單元、`incident_iface.sh`、`watch_iface.sh`、`expand_iface.sh`、`reg_load.sh`、itest `20261125_153438_group` 31／31）

依據：分析伯宇 bt_ws 快照（`docs/reference/bt_ws_2026-11-20_6273c0a`）的 `EVENT_BRIDGE.md` 逐條對照（16 點），使用者 11/25 的決定，
以及使用者給的〈CBBA 指派、釋放與事件狀態確認設計〉PDF。分兩階段：階段一只動 event_manager、註冊表、展開器、場域；
階段二（第 11 點，釋放原因）跨介面、協定、cbba_node、閘道，還沒做。

| 點 | 決定 | 做法（階段一） |
|---|---|---|
| 6 | 判真只在 ON_SITE（PDF 第 4 節）→ **11/26 改成 ON_SITE、EXECUTING**（`dog_bt_iface.sh` 發現：狗到了立刻拍照，ON_SITE 幾乎不出現，值班沒機會按）。要「值班確認後才拍照」時做成等操作員核准的 gate，不是固定等幾秒（還沒做） | `confirmReal` 改窄（11/26 再放寬到 EXECUTING）；服務的錯誤訊息跟著改 |
| 7 | 升級後只在**正式指派**時恢復並通知值班（PDF 第 4 節）；終態不恢復 | 所有「只通知值班」的升級都能恢復；節點的 `roleOf` 把 PENDING 當 PLANNED（只有 RESERVED／ACTIVE 算接手）；R2 到不了（任務已取消）、降級子事件還開著的不恢復 |
| 8 | 展開器給 `go_to.location`、`standoff_m` 與 `inspect.location`；BT 在任務指派後用狗的實際位置算最終站點，Nav2 再確認可達 | `stepsJson` 沒寫 location 的 inspect 填看的目標（設備的位置，其他是事件位置）；itest 的假身體照 `standoff_m` 站開（收到任務時自己的位置連到目標）。**伯宇的 BT**：有 location 時也套用 `standoff_m` |
| 9 | 門檻照伯宇：火、煙 0.7／0.2，其他 0.8／0.4 | `event_types.yaml` 的 `dispatch.theta_low`（有寫就用，沒寫才用 cost 算） |
| 10 | 每種事件 `dispatch.auto_promote`（預設 false）；火、煙 true，入侵、遺留物、熱異常 false | false：信心升到 θ_high 時維持確認任務、只通知值班一次（`promote_notified`） |
| 11 | 依釋放原因聚合；ON_SITE 要確認仍在現場（PDF 第 1～3、5 節） | **階段二**：`release_reason`（PREEMPTED、MANUAL_TAKEOVER、EMERGENCY_STOP、LOST_COMMUNICATION、BATTERY_LOW、REVISION_CHANGED、TASK_CANCELLED、UNKNOWN）由 cbba_node 用新封包 TASK_RELEASE（種類 16，協定 5 不用升版）送閘道；參數 `presence.onsite_radius_m` 5、`state_timeout_s` 1.5、`release_grace.manual_takeover_max_s` 60、`lost_communication_s` 10、`unknown_reason_s` 5 |
| 12 | L2 只在 swarm_events 算 | 不用改（伯宇的 `watch_core` 留給畫面） |
| 13 | L2 參數照伯宇 | 火、煙：θ_on 3.0、θ_off 1.0、至少 5 s、λ 0.8；火的關聯 3 m／5 s（人原本就一樣） |
| 14 | 禁入時段寫在區域上 | `zones.geojson` 的 `restricted_hours`（always／off_hours／on_hours，預設 always）；yard 的 restricted 區域是 off_hours，`perimeter_intrusion` 的 `time_rule` 改 always（行為和原本一樣） |
| 15 | 不認得的事件種類照 2-1b（開放事件、要核准） | 不用改 |
| 16 | 加入「請看照片判斷」 | 每種事件 `resolution.mode`：operator_review（預設；火、煙、入侵、熱異常、遺留物）→ 必要角色都完成進 **AWAITING_REVIEW**：停止派新任務（目標移動不重新展開）、保留回報與照片、通知值班；值班「確認完成」RESOLVED、「未發現／誤報」FALSE_ALARM（照樣冷卻）、「重新派遣」（`ResolveIncident` 的 `VERDICT_REDISPATCH`，swarm_interfaces 2.14.0）；不過期，`review_timeout_s`（300）沒判斷就再提醒（不自動結案）。auto：直接 RESOLVED（例行巡檢、測試任務；告警風暴的區域巡查一律 auto） |

重新派遣：原本的角色任務都結束了（閘道不會對已結束的任務改版），所以照同一個範本派**子事件** `<id>-rdN`（新的任務組），原本的事件回到
DISPATCHED、之後的偵測交給子事件；子事件完成也等值班判斷，判定後原本的事件跟著結案。原本的事件先被判定時，還開著的子事件一起結案
（`finish` 往下傳，降級子事件也一樣）。

順便修的：一個偵測器發多種 label（`fire_smoke_yolo`：fire、smoke）時，只交給名稱或對象類別和 label 相同的事件類型（原本 smoke 的偵測也會開一個 fire 事件）。

測試（使用者 11/25 跑過，全過）：
- 單元：`test_incident_manager` 改了舊的（火要連續 5 s、完成後 AWAITING_REVIEW、判真只在 ON_SITE、入侵不自動加派），加
  `AwaitingReviewWaitsForOperator`、`OperatorRedispatchesFromReview`、`AutoResolutionSkipsReview`、`ThetaLowAndAutoPromoteFromRegistry`、
  `RestrictedHoursComeFromTheZone`；`test_expander` 加 `InspectLooksAtTheTargetNotTheStandPoint`；`test_registry` 加 `EventPolicyAndZoneHours`、
  `ObjectAndEventErrors` 多 3 條
- 節點：`incident_iface.sh`（N1 火 13 筆、N3 改成 AWAITING_REVIEW → 值班確認完成 → RESOLVED）、`watch_iface.sh`（W1 30 拍）
- itest group：`review_and_resolve`（測試當值班按確認完成）取代等 RESOLVED；火的偵測串流 2～3 s → 6 s

## 4.7 階段二：釋放原因與到場保留（第 11 點，2026-11-25；測過：單元、節點腳本、itest `20261125_221134_group` 31／31）

照〈CBBA 指派、釋放與事件狀態確認設計〉PDF 第 1～3、5、6 節。

| 層 | 內容 |
|---|---|
| 協定 | TASK_RELEASE（種類 16，63 B，轉送；協定版本仍是 5，見 `cbba_core/doc/protocol.md` 第十節）；`CbbaComm::endAssignment(reason)`、`setReleaseHint`、`lastRelease`、推定（UNKNOWN／LOST）；失聯接手送 LOST_COMMUNICATION |
| cbba_node | robot_state 的 mode → 原因提示（MANUAL → MANUAL_TAKEOVER、ESTOP → EMERGENCY_STOP）；BT 的失敗回報 → 原因（`releaseReasonOf`）；`assignments` 帶 `released_executor`、`released_assign_version`、`release_reason`、`release_inferred`、`release_stamp`；閘道發 `agent_presence`（各載具位置、`age_s`、參與，0.5 s；參數 `publish_agent_presence`、`agent_presence_period`）。swarm_interfaces 2.15.0 |
| event_manager | `PresenceTracker`（`swarm_events/presence.hpp`）：目前持有者的有效到場進度要它的狀態沒失聯（> 1.5 s 不確定、> 10 s 不算到場）；持有者換掉時依原因：搶占、電量、改版、取消、執行失敗 → 清；平板接管 → 5 m 內、60 s 內保留（離開半徑立即清）；急停 → 5 m 內、沒失聯就保留，只算到場（停止 EXECUTING），安全告警一次；失聯 → 狀態 10 s 內保留；原因不明 → 寬限 5 s（期間收到明確的照它）。每 200 ms 重新檢查。參數 `onsite_radius_m`、`presence_state_timeout_s`、`manual_takeover_max_s`、`lost_communication_s`、`unknown_reason_s` |

「現場」用角色的任務點（展開時的位置，站開 2.5 m 在 5 m 內），不是事件位置：前後包夾、觀察者的任務點離事件 3～6 m。

測試（使用者 11/25 跑過）：cbba_core 的 `test_wire_task_release`、`test_task_release`（明確原因到閘道、提示、待接受不送、執行失敗、推定與更正、失聯接手）、
`test_wire_header`（種類 16）；swarm_events 的 `test_presence`（PDF 第 6 節的案例）；回歸：cbba_core 全部、swarm_events、節點腳本、itest group。
節點腳本讀話題的 `timeout 3 ros2 topic echo` 改成 8 s（八個容器都在跑時 CLI 3 s 內常常還沒讀到，cb4c D1、report R1 因此誤判）。

## 4.8 照伯宇規則的 yard 範本（2026-11-25；寫好，還沒測）

伯宇的 yard（`v60_sim/config/yard_layout.yaml`）就是我們 `site-config/yard` 的同一個場景（設備、三隻狗的出生點＝DOCK_1～3 都一樣），
所以不另建 8F 場域（R6 延後），先在 yard 用他的規則：`site-config/yard/event_rules_boyu.yaml`，規則名稱和 `event_rules.yaml` 相同、
內容照他 event_bridge 的範本（每個事件 1 隻狗；入侵 go_to → track 30 s → speak → 通知值班；火、煙站開 2.5 m → inspect → 通知值班；
確認與他沒有範本的種類用 single_dog_verify）。參數名稱照 2-1b（他的 BT 照 REG-2 對齊）。event_manager 的 `rules_file` 切換；
預設照舊用 `event_rules.yaml`（itest group 不受影響）。他那邊 yard 沒有禁區檔、Nav2 地圖由 `make_yard.py` 產生（不進 git）：
禁區用我們的 `zones.geojson`，Nav2 遮罩用 `zones_to_keepout.py` 產生。

測試：`test_expander` 的 `BoyuRulesAreOneDogEach`（每種事件都能合法展開、1 隻狗、站開與步驟）。

## 5. 先不做（之後再說）

- L1 偵測器（人員、煙霧、熱像、遺留物）、L4 的 VLM 模型與信心校準：要有影像、模型、GPU；照 2-1，感知用離線評估集另外驗證。
- 攝影機投影（L3 的座標由偵測直接帶 map 座標；投影是空間對位那一塊）。
- 攝影機異常事件、機器人自身遮罩（告警風暴合併 C 批做了）。
- 開放事件（`unknown`）的 VLM 提案：現在只支援「外部給 steps＋一律要核准」。

## 6. 使用者的決定（2026-11-23）

| # | 問題 | 決定 |
|---|---|---|
| 1 | 放哪裡 | **新套件 `swarm_events`、GCS 上獨立的 `event_manager` 節點**（閘道只管 CBBA 任務） |
| 2 | L2、L3 | **這次一起做，累積照 2-1 原文用 log-odds**：`s ← λ·s + log(p/(1−p))`，`event_types.yaml` 的說明跟著改、`theta_on`／`theta_off` 數值重新對 |
| 3 | 誤報 | **確認任務回報 `E_TARGET_LOST` → FALSE_ALARM，值班也可以用 `/gcs/resolve_incident` 結案或標誤報** |
| 4 | 順序 | **A 展開器 → B 狀態機＋L2、L3 → C 換掉 itest 的假 Planner、補 2-1 階段 1 案例** |

### 4.9 站位由規劃器算（2026-11-28）

itest demo（`20261127_213250_demo`）：F_T2 在中間的高壓區 Z_HV_B、F_M1 在 Z_HV_C 旁，狗兩次走進禁狗區。展開器已經把觀察點移到禁區外 0.5 m，
但 `go_to` 帶 `standoff_m: 2.5`，狗 BT（伯宇的 `standoffPose`）依自己過來的方向往後退 2.5 m——不看禁區、退回禁區裡；
假 Nav2 遇到目標點在禁區內就直接走進去（真的 Nav2 沒有 keepout，也一樣）。伯宇的 BT、Nav2 都不讀 `no_entry`（他的 8F
`zones.geojson` 是入侵警戒的 `rule`）。改成：限平台的角色、第一個 go_to 有 `standoff_m` → 展開器 `standPoint` 在目標（inspect 看的點）
周圍找離目標 ≥ standoff、禁入區外、離邊線 ≥ 0.5 m 的點（由近往遠，同半徑先找背離最近禁入區的方向），寫進 `go_to.location`、
`params` 拿掉 `standoff_m`；任務位置（出價、可行性）照舊是禁區外的觀察點。`location_source` 記「-> stand (x, y)」。
狗 BT 不用改（沒有 standoff 時照 location 站、面向任務位置）；路上不穿過禁區仍要 Nav2 keepout（對接清單第 7 項）。


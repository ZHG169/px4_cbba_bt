# 機間通訊協定 版本 2（2026-10-28 起版本 3）

> **版本 3（2026-10-28）只改補發**：CBBA_STATE 多了壓縮摘要（`digest_count` 和每個建立者 14 B，flags bit 1）、新增
> GAP_REQUEST（種類 7）、SYNC_BATCH（種類 8），拿掉「round_key 不同就把所有已結束的任務各補一次」。表頭 version = 3。
> 設計、格式、參數見 **`protocol_v3_sync.md`**；本文件其他部分照舊有效。

cbba_core · 2026-10-09 · 狀態：**實作完成；2026-10-11 在 PX4 SITL（3 台）驗證**（`docker/itest` 的 comm、uav 兩組）。
2026-10-11 修正：停止參與的節點照樣送正式指派的紀錄（不送 s），否則它自己的撤銷傳不出去

版本 1 照「機間通訊封包規格」2026-10-06 的格式。版本 2 **不相容於規格書**：每筆任務資料都帶 uint32 task_id，
不再用 AGENT_STATE 裡 z、y 陣列的位置代表全隊共用的任務編號。版本 1 和版本 2 的節點不能互通
（magic、version 不同會被拒收），全隊要一起升級。

逐位元組的格式寫在各標頭檔的開頭：`wire_header.hpp`、`wire_agent_state.hpp`、`wire_cbba_state.hpp`、
`wire_task_announce.hpp`、`wire_completion.hpp`。這份文件寫整體設計和為什麼。

---

## 一、為什麼改

版本 1 的 AGENT_STATE 用陣列位置當任務識別：`z[49]`、`y[49]` 是「任務編號 49」的得標者和得標價。
所有節點要先同意「49 是哪個任務」才能交換資訊，因此：

| 版本 1 的限制 | 原因 |
|---|---|
| 機號超過 8 的載具（狗 50）不能建立任務 | 任務編號依機號交錯切份：第 k 台用 (k−1)+8j。50 的 49 = uav2 的 1+8×6 |
| 每台一輩子只能建立約 32 個任務 | 任務編號是 uint8（0～254），切成 8 份，已完成的不回收 |
| 完成確認不會等機號超過 8 的載具 | 鄰居、存活名單是 8 個位元 |
| 重開機要先和鄰居同步才敢自編號碼 | 怕撞到還沒補到的編號 |
| 重開機要把 seq 存在檔案裡（seq_file） | 從 0 開始的話，鄰居的去重複會把新封包當舊的丟掉 |

版本 2：封包裡每筆任務資料都帶 task_id，各節點自己維護 task_id → 本機資料的對照。上面的限制都不存在；
容量只受記憶體、封包大小限制（CBBA_STATE 每筆 10 B，任務多時分批）。

## 二、封包總覽

所有封包共用 20 B 表頭，網路位元組順序（大端序），逐欄位寫入（不直接傳 struct 的記憶體，沒有補位）。

| 種類 | 名稱 | 內容 | 大小 | 什麼時候送 | 轉送 |
|---|---|---|---|---|---|
| 1 | AGENT_STATE | 參與出價、遙測、飛行狀態（armed／offboard／landed）、位置、電量、BT 的執行狀態（狀態、可否中斷、預估剩餘時間）、執行中與保留的任務和版本、路徑、鄰居 | 74 + 4L + 2K | 每 0.5 s | 否 |
| 2 | CBBA_STATE | round_key、各任務的得標者與得標價、**最新的正式指派（版本、執行者、狀態）**、時間戳 s | 36 + 6N + 21R，每批 ≤ 1200 B | 每 200 ms；表有變動時立即；和鄰居不一致時每 50 ms | 否 |
| 3 | TASK_ANNOUNCE | 任務定義（task_id、類型、位置、價值、建立時刻、截止時刻、執行時間） | 65 | 建立時；補發、每 5 s 保底重播 | 是 |
| 4 | COMPLETION | 完成宣告（帶指派版本） | 53 + 2V | 回報完成時；沒收齊每 1 s 重送 | 是 |
| 5 | COMPLETION_ACK | 完成確認（接受／不認得／指派已過期） | 54 + 2V | 收到宣告時 | 需要時 |
| 6 | TASK_CLOSE | 任務結束（完成；取消），帶 actor 與指派版本 | 55 + 2V + 6K | 收齊確認時、取消時；補發 | 是 |
| 10 | DETECTION | 機器人的偵測 → 閘道（版本 4，2026-11-14；`wire_detection.hpp`）：偵測流水號、時刻、score、位置、bbox、track_id、偵測器／感測器／類別、attrs | 89 + 字串（≤ 1181） | 本機偵測、閘道在線時；沒確認每 1 s 重送；閘道斷線時暫存 | 是 |
| 11 | DETECTION_ACK | 閘道收到偵測的確認（目標機號、session、流水號清單） | 45 + 4C | 閘道收到時（重複的也回） | 是 |

L = 路徑長度、K = 鄰居數或確認數、N = s 的筆數、R = 紀錄數、V = 存活名單長度、C = 確認的筆數（≤ 64）。
種類 7～9（GAP_REQUEST、SYNC_BATCH、TASK_SPEC）見 `protocol_v3_sync.md`、`cbba_m0_contract.md`；上表的大小是版本 2 的，版本 4 的見各 `wire_*.hpp`。

### 表頭（20 B）

| 欄位 | 型別 | 說明 |
|---|---|---|
| magic | uint16 | 0x4342（"CB"） |
| version | uint8 | 2 |
| type | uint8 | 上表的種類 |
| sender_id | uint16 | 直接發送者（轉送時是轉送者）。0 保留為「無人」，0xFFFF 保留 |
| session_id | uint64 | 每次節點啟動隨機產生 |
| sequence | uint32 | 同一個 session 內的序號，所有種類共用一個計數器 |
| payload_length | uint16 | 表頭之後的位元組數，要等於實際長度 |

session_id + sequence 只用來丟掉重複、過期的封包和辨識轉送事件，**不是任務指派版本，也不取代 CBBA 的時間戳 s**。

### 轉送區塊（14 B，TASK_ANNOUNCE、COMPLETION、COMPLETION_ACK、TASK_CLOSE）

origin_id 2 | origin_session 8 | origin_seq 4。轉送 = 換上自己的表頭，payload 原封不動；
去重複的鍵是（種類, origin_id, origin_session, origin_seq）。

### CBBA_STATE 的紀錄（每筆 21 B）

| 欄位 | 型別 |
|---|---|
| task_id | uint32 |
| winner_id | uint16（0 = 無人得標，和現有程式一致） |
| winning_bid | float32 |
| assign_version | uint64（這個任務最新的正式指派版本，見第五節） |
| assignee_id | uint16（那次正式指派的執行者；0 = 撤銷或還沒指派過） |
| assign_state | uint8（0 無、1 待接受、2 保留、3 執行中；2、3 會鎖定：別台不出價） |

只放**自己認得、而且還在進行**的任務。不認得或已結束的不放（版本 1 用 y = −1 表示）。
s 是（機號 2 B + 時間 4 B）的清單，**每一批都帶完整的 s**。

## 三、接收端的處理順序

1. 驗證表頭：magic、版本、種類、sender_id、payload_length 等於實際長度。解碼時再驗證筆數、欄位範圍
   （task_id 的建立者不能是 0、得標價是有限的非負數、part_index < part_count…）。
2. **session 過濾**：每個發送者一個滑動視窗（4096 號，像 IPsec 的 anti-replay）。視窗內沒收過的接受
   （亂序到達的也接受），收過的、比視窗還舊的丟掉。新的 session = 重開機，接受並把舊的記成退役；
   退役 session 的封包（重開機前、在網路上延遲的）丟掉。
3. **狀態的新舊**由內容判斷：CBBA_STATE 的 snapshot_id 比已收到的舊就整批丟掉；AGENT_STATE 的 sequence 比上一則舊就丟掉。
4. **轉送事件去重複**：同一則事件只處理、轉送一次（記 60 s）。
5. 用 task_id 查本機的任務：
   - TASK_ANNOUNCE：不認得就加入；認得但 origin 不同 → `task_conflicts`（兩台用了同一個機號），保留先收到的。
   - CBBA_STATE 的紀錄：還不認得的任務略過（見第五節第 2 點）。
   - TASK_CLOSE：還不認得的任務先暫存，任務到了再套用。
6. 交給原本的 CBBA 規則（Choi 2009 的 17 條）判斷，**不直接覆寫本機結果**。

## 四、分批

CBBA_STATE 每批（整個 UDP 封包）不超過 `max_packet`（預設 1200 B）：
每批 (1200 − 36 − 6N) / 21 筆紀錄，5 台時每批 54 筆。分批欄位：snapshot_id、part_index、part_count、record_count。

- 每收到一批就直接交給 CBBA 規則：規則是逐任務判斷的，只看那個任務的 z、y 和 s，而每批都帶完整的 s。
- 收斂判定、補發要比對「對方知道哪些任務」，只用**收齊**的那一次。缺批時等下一次（每 200 ms），
  不會把缺少的紀錄當成任務被刪掉（`incomplete_snapshots` 記數）。

## 五、正式指派、接受、搶占、排隊（2026-10-09）

> **2026-10-12 起節點（`swarm_cbba`）照機器狗端的介面**：話題 `current_task`、不握手（下面「和 BT 的握手」只留在核心、
> 節點固定不用）、不收 ExecState（一律當可中斷、剩餘時間不知道 → 執行中的火警之後不排隊）、BT 的 task_result 不帶版本
> （節點自己補目前的版本）、失敗依 reason 排除 60 s 或永久。機間封包（版本、鎖定、回報權限）不變。見 `swarm_cbba/README.md`。

CBBA 的得標只是候選；**地面端（BT）保有最終的接受與中斷權**。火警優先級高，不代表能覆蓋地面端的安全判斷。
流程在 `assignment_manager.hpp`，核心的位置限制在 `cbba_agent.hpp` 的 `ExecConstraints`。

### 正式指派的版本與狀態

| 項目 | 做法 |
|---|---|
| 版本 | 每個任務一個版本（uint64）、全隊共用。**請 BT 接受時就預先分配**（已知的最新版本 + 1，狀態「待接受」），當作這次請求的識別碼；接受後同一個版本變成「保留」或「執行中」 |
| 作廢 | 拒絕、逾時、撤銷（任務換掉、搶占、執行失敗、之後的 constraint）時產生新版本（執行者 0、狀態「無」）。作廢的版本不再使用 |
| 傳遞 | 放在 CBBA_STATE 的每筆紀錄裡；各節點取（版本, 狀態, 執行者）較大的那筆。同版本時已接受的勝過待接受的（兩台同時產生同一個版本、其中一台還不知道另一台已接受） |
| 鎖定 | 別台「保留」或「執行中」的任務：不出價。持有者自己的核心也不讓別台的得標資訊把它拿走（剛加入、還不知道鎖定的那台會在收到鎖定後撤回）。**待接受不鎖** |
| 解鎖 | 持有者撤銷、執行失敗 → 重新開放競標；完成、取消 → 永久關閉；**持有者失聯 → 先鎖著**，`lockedByLostAgents()` 列出、節點印「失聯：先鎖著」；失聯（s + `lost_timeout`）後再過 `takeover_fire`（火警 10 s）／`takeover_patrol`（其他 30 s）各機自己撤銷（新版本、執行者 0），重新競標（失聯接手，2026-10-12）。舊持有者恢復連線後指派被取代、舊版本的回報被拒 |

### 和 BT 的握手（`require_accept`：狗預設 true，無人機預設 false）

| 話題 | 方向 | 內容 |
|---|---|---|
| `/<ns>/exec_state`（ExecState） | BT → CBBA | 執行狀態（閒置、前往、處置中、不可中斷、停止中、故障）、`preemptible`、`estimated_remaining_time`、有沒有執行中／排隊中的任務（旗標＋task_id＋版本）。逾時用本機收到的單調時間判斷（`exec_timeout` 1.5 s） |
| `/<ns>/assignment_request`（AssignmentRequest） | CBBA → BT | ACTIVATE（現在執行；`preempt` = 要中斷目前的任務）、RESERVE（排隊保留）、RELEASE（先前的請求或保留作廢） |
| `/<ns>/assignment_response`（AssignmentResponse） | BT → CBBA | task_id、版本、接受／拒絕、原因（暫時／永久）、detail |
| `/<ns>/assigned_task`（Task） | CBBA → BT | 接受後才發：執行中的正式指派，帶版本 |

```
路徑第一個任務連續 assign_hold（0.6 s）沒變
  → 待接受：預先分配版本，送 ACTIVATE；舊的任務照常執行，assigned_task 不變（黑板不覆寫）
  → BT 停止舊的、完成交接，回覆接受 → 執行中，發 assigned_task
  → 拒絕：暫時 → 撤回出價，BT 的執行狀態改變時重新評估；永久 → 不再出價
  → accept_timeout（3 s）沒回覆：當成暫時拒絕、送 RELEASE；之後才到的接受回覆忽略（版本已作廢）
```

`require_accept = false` 只是跳過握手（請求當下就算接受），可行性、版本、回報檢查照常。
`accept_timeout` 是故障處理的上限，不是正常的反應時間。

### 能不能指派（地面端狀態表）

令新任務 j、目前的任務 k：Accept = F_ij ∧ [Idle_i ∨ (P_j > P_k ∧ Preemptible_i)]。優先級：本機安全處置（BT 內部）＞ 火警 ＞ 一般巡檢，同級不搶占。

| 地面 agent 的狀態 | 新火警 |
|---|---|
| 閒置，能力、電量、路徑符合 | 可以 |
| 一般巡檢、可以安全中斷 | 可以：ACTIVATE 帶 `preempt`，BT 停止巡檢、交接後才切換；巡檢撤銷這次指派、任務保留（不送 TASK_CLOSE） |
| 正在處理另一個火警 | 不切換：排在後面（保留），或交給別台 |
| 不可中斷階段 | 暫時不能：只排隊；BT 回報可以中斷（`preemptible` 變 true）時馬上重新評估，保留的火警排到前面、送 ACTIVATE |
| 故障、電量不足、不可達 | 不可以：故障時不加入新任務，還沒被接受的出價全部撤回 |

### 排隊

- 執行中任務之後最多保留 **1 個**火警（`max_queued_fires`），經過 BT 接受（RESERVE），全隊看得到（狀態「保留」、會鎖定）。
- 可行性：now + 預估剩餘時間 + 前往 + 處置 ≤ d_j。有期限時 d_j = 期限；沒有期限時 d_j = **建立時刻** + `max_queue_wait`（120 s），
  建立時刻放在 TASK_ANNOUNCE 裡，各節點、每輪競標都一樣，不會重新起算。
- 預估剩餘時間不知道（ExecState 的負值、或沒有 ExecState）時不接受排隊。
- 排隊不等於立即執行：執行中的任務結束、保留的排到第一時，核心重新檢查可行性，通過才轉成執行中（版本不變，不再問 BT）。
  等待中做不完了（剩餘時間變長）→ 釋放、撤銷保留、送 RELEASE。

### 回報與任務結束的權限

| 項目 | 做法 |
|---|---|
| BT 回報 | `task_result` 的 task_id 和版本要是目前「執行中」的正式指派，否則拒絕、任務狀態不變（X→Y→X 時 X 第一次的版本已經舊了） |
| 完成宣告 | COMPLETION 帶版本。收到的節點知道更新的版本 → ACK status 2（指派已過期），這次完成作廢、任務保留 |
| 完成的 TASK_CLOSE | actor 是執行者自己（等於 origin_id），版本不比收到的節點知道的舊。不合的不結束、不轉送（`rejected_closes`） |
| 取消的 TASK_CLOSE | `/<ns>/cancel_task` 發起。actor 要是任務的建立者，或在 `cancel_authorities`（全隊要一樣）裡。收到的節點也檢查 |
| 執行失敗 | 不送 TASK_CLOSE：撤銷指派（新版本）、任務保留、自己不再出價，由 CBBA 重新分配 |

### 分段量測

每個開始執行的指派，節點印一行：建立 → 排第一 → 請求 → 接受 → 發布 assigned_task → BT 回報執行（ExecState 的版本）。
2026-10-09 的真 UDP 整合測試（假的 BT 以 10 Hz 回覆、回報 ExecState）：

| 段落 | 量到 | 說明 |
|---|---|---|
| 建立 → 排第一 | 約 15 ms | UDP＋共識 |
| 排第一 → 請求 | 600～610 ms | `assign_hold` |
| 請求 → 接受 | 64～134 ms（中斷時 344 ms） | 假 BT 的回覆延遲（50 ms，中斷 300 ms）＋ 10 Hz 迴圈 |
| 接受 → 發布 | 0 ms | |
| 發布 → BT 回報執行 | 約 105 ms | 假 BT 的 ExecState 是 10 Hz |
| 合計 | 約 790～870 ms | **目前不能宣稱符合 300 ms**；主要是 assign_hold |

`assign_hold` 先維持 0.6 s。要調低時，要一起驗證會不會造成指派震盪（協商途中排第一的任務來回）。

### 之後加 constraints

競標前、正式指派前、執行期間的檢查都接在這裡：constraint 觸發撤銷時讓目前的正式指派失效（撤銷 = 新版本），
重新指派時產生新版本，回報與權限檢查不用改。

## 六、和 2026-10-09 的建議不同、或建議沒寫的地方

| # | 項目 | 做法 | 原因 |
|---|---|---|---|
| 1 | 分批的處理 | 每批直接交給規則；只有收斂判定、補發等收齊 | 規則逐任務判斷、每批都有完整的 s，等收齊只會變慢；缺一批時其他批照樣生效 |
| 2 | 還沒有任務定義的紀錄 | 不暫存、不另外發「請求同步」 | 200 ms 後的下一次會再帶；對方從我的 round_key 和紀錄看得出我缺什麼，會補發 TASK_ANNOUNCE（版本 1 就有的補發） |
| 3 | 任務結束 | 保留 COMPLETION → COMPLETION_ACK 的確認流程，TASK_CLOSE 是最後的通知（取代版本 1 的「證明」） | SITL 驗證過的「全隊確認」行為不變；TASK_CLOSE 帶 reason（1 完成、2 取消） |
| 4 | 已結束任務保留多久 | 一直記著，不回收 | 忘記之後，斷線的那台補發時會把任務當新的加回來；每個任務約 100 B，記憶體不是問題 |
| 5 | 指派版本的範圍 | 每個任務一個版本、全隊共用（不是每台各自的計數器），uint64 | 收到的節點只要比「版本大小」就知道是不是舊的；正式指派紀錄跟著 CBBA_STATE 傳，不用另外的封包 |
| 6 | 無人得標 | winner_id = 0 | 和現有程式一致（0 保留為「無人」） |
| 7 | 機號 | 協定是 uint16（1～65534）；節點限制 1～254 | `RobotState.agent_id` 是 uint8 |
| 8 | 舊封包 | 滑動視窗，不是「只收比較新的」 | 一次送很多則時（大量 TASK_ANNOUNCE、分批的 CBBA_STATE）亂序很常見，只收比較新的會把先送晚到的全丟掉（測試發現） |
| 9 | 已停止參與的載具 | 收到的紀錄裡得標者是「已知停止參與」的鄰居時略過那筆 | 別台在知道它停止之前送出、晚到的訊息，會依規則把它寫回得標者，等 1.5 s 失聯才又釋放（測試發現，版本 1 也有） |
| 10 | 重開機 | session_id 取代 seq_file | 新 session 的 (origin, seq) 不會和開機前撞，不用存檔，也不受時鐘往回跳影響 |
| 11 | 先同步再送出自己的任務 | 保留（啟動後和鄰居摘要相同、或 1.5 s 沒鄰居、或等滿 5 s） | 不是為了編號，是為了查出 BT 重開機後重用 task_id（`rejected_local_tasks`） |

已知的限制：沒有認證。同一個機號用不同的 session 送封包，會被當成那台重開機（真的那台的 session 被退役、暫時收不到）；
冒名的 TASK_CLOSE 只擋得住「actor 不等於 origin」「版本舊」「沒有取消權限」這幾種。

## 六、流量

收斂後每架每秒（5 架、5 個任務、每架路徑 1 個）：

| | 版本 1 | 版本 2 |
|---|---|---|
| 共識資料 | AGENT_STATE 80 B × 5 = 400 B | CBBA_STATE 171 B × 5 = 855 B |
| 狀態 | （含在上面） | AGENT_STATE 86 B × 2 = 172 B |
| 保底重播 | 56 B / 5 s | 65 B / 5 s |
| 合計 | ≈ 411 B/s | ≈ 1040 B/s |

增加的主要是每筆紀錄多帶 task_id（4 B）、正式指派（版本 8 B、執行者 2 B、狀態 1 B），s 多帶機號（2 B），
AGENT_STATE 多了 BT 的執行狀態。任務多時版本 2 每個任務 21 B，版本 1 是 5 B，但版本 1 最多只能有 255 個任務編號，
也沒有正式指派的紀錄。

## 七、測試

| 測試 | 內容 |
|---|---|
| `test_wire_header` | 表頭的位元組排列、拒絕不合法的表頭、轉送區塊、轉送後 payload 不變、session 過濾（亂序、重複、視窗、繞回、重開機、退役 session）、去重複的鍵 |
| `test_wire_agent_state` | 大小、位元組排列（含執行狀態、uint64 版本）、來回編解碼、有沒有任務用旗標、flags、拒絕不合法的封包 |
| `test_wire_cbba_state` | 大小、位元組排列（含正式指派的版本、執行者、狀態）、來回編解碼、分批（每批 ≤ 上限、每批都有完整的 s、合起來是全部）、拒絕不合法的封包 |
| `test_wire_task_announce` | 大小、位元組排列（含建立時刻）、轉送後不變、截止時刻、拒絕不合法的封包 |
| `test_wire_completion` | 三種封包的大小、位元組排列（指派版本、ACK status、actor）、來回編解碼、拒絕不合法的封包 |
| `test_comm` | 見 README；正式指派的部分：版本多跳傳遞與正常完成、錯誤回報者（本機拒絕、舊版本與冒名的 TASK_CLOSE 不套用）、X→Y→X 的舊回報（本機拒絕、別台回 status 2）、同時指派時舊的完成作廢、建立者／授權／無權限的取消、取消中止確認中的完成、失敗後任務保留並以新版本重新分配 |
| `test_exec_constraints` | 核心的限制：同級不搶占、優先級較高且可中斷時搶占（重排後不會來回）、不可中斷時排隊並在可中斷時馬上排到前面、剩餘時間不知道不排隊、最多 1 個排隊的火警、期限（有期限、沒期限從建立時算 120 s）、等待變長時釋放、保留不被同級插隊、鎖定不出價、暫時撤回與恢復、不接新任務、故障時撤回還沒接受的出價 |
| `test_assignment` | 指派流程（多台、模擬網路、假的 BT）：閒置可行、巡檢中可中斷（接受前不切換、巡檢保留）、處理火警時排隊並在完成後直接執行（版本不變）、第二個火警交給閒置的狗、不可中斷時等到安全中斷點、故障與電量不足不指派、暫時拒絕與新版本重新請求、永久拒絕、逾時 RELEASE 與延遲的接受無效、鎖定到撤銷或結束、持有者失聯照樣鎖著、不用接受時的版本與回報檢查、逾時後故障不會恢復出價 |

真 UDP 整合測試（2026-10-09，4 個節點：uav1、uav2 用參數、uav3 經轉接節點＋假 PX4、狗 50）：

| 情境 | 結果 |
|---|---|
| uav3 在地面未解鎖 → 解鎖、offboard、離地 | 鄰居看到 `飛行狀態有效 1、armed 0、landed 1`（不參與）→ `armed 1、offboard 1、landed 0`（參與） |
| 離開 offboard、降落 | 旗標跟著變；降落時停止參與，它的任務改派給 uav1 |
| vehicle_status 停掉 | 2 s 後轉接節點標成無效 → 鄰居看到 `飛行狀態有效 0`，uav3 停止出價 |
| uav2 和狗 50 同時建立任務 | 兩個都被接受，全隊一致，沒有衝突 |
| uav3 回報 uav1 的任務 | 拒絕，任務狀態不變 |
| 任務改派後，舊執行者 uav3 回報 | 拒絕 |
| 正確的執行者回報 | 接受，0.01 s 內全隊確認 |
| uav2 一次建立 130 個任務 | 所有參與的節點收斂到同樣的 127 個任務（另外 7 個在 ROS 話題上就掉了：當時 new_task 的佇列只有 20，已加深到 256） |

正式指派的真 UDP 整合測試（2026-10-09，同樣 4 個節點，全隊 `cancel_authorities:=[50]`，用 `cbba_task.sh` 操作）：

| 情境 | 結果 |
|---|---|
| 正常完成 | uav1 收到 00010001 v1，帶 v1 回報 → 0.01 s 內全隊確認 |
| 錯誤回報者 | uav3 回報 uav1 的 00010002 → `回報拒絕：目前指派給 BT 的是 無`；uav1 回報後全隊確認 |
| X→Y→X | 00010003：uav3 v1 → uav3 降落、uav1 v2 → uav3 起飛、v3。uav3 用 v1 回報 → 拒絕；用 v3 → 接受、全隊確認 |
| 取消 | uav2 取消 uav1 的 00010004 → `沒有權限`；uav1（建立者）取消 → 全隊 `已取消`，正在執行的 uav3 放掉；狗（授權）取消 00010005 → 全隊 `已取消` |
| 失敗後重新分配 | uav2 的 00010006 v1 回報失敗 → 任務保留、uav3 以 v3 接手 |

接受、搶占、排隊的真 UDP 整合測試（2026-10-09，uav1 建立任務、狗 50 的 cbba_node、Python 的假狗 BT 回報 ExecState 並回覆請求）：

| 情境 | 結果 |
|---|---|
| R1 閒置、可行 | 一次 ACTIVATE（不中斷）→ 接受 → 執行 |
| R2 巡檢中、可以中斷 | 中斷請求送出、接受前還是巡檢；接受後切換到火警；火警完成後巡檢重新接回（沒有被關閉） |
| R3 處理火警（不可中斷）時來第二個火警 | 只 RESERVE、沒有中斷；火警 1 完成後保留的直接執行，版本不變、沒有新的請求 |
| R4 不可中斷階段 | 火警只排隊；BT 回報可以中斷後送中斷請求並切換 |
| R5 暫時拒絕 | 只請求一次；BT 狀態改變後重新請求，版本較大 |
| R6 BT 沒回覆 | 3 s 後收到 RELEASE（同一個版本）；延遲的接受沒有啟動任務 |
| R7 故障 | 沒有請求（修正前：逾時撤回的任務在 BT 變故障時被「狀態改變 → 恢復出價」又請求了一次） |

## 八、協定版本 5 的簽章（任務欄位補齊 13，2026-11-18）

格式在 `wire_signature.hpp` 開頭；摘要：

| 項目 | 做法 |
|---|---|
| 簽哪些 | 有權限意義的：TASK_ANNOUNCE（建立、改版）、TASK_SPEC、TASK_CLOSE（完成、取消、過期、略過）、INCIDENT_UPDATE。狀態類（AGENT_STATE、CBBA_STATE、TASK_PROGRESS…）不簽 |
| 放哪裡 | 封包最後的 31 B（key_id 2、issued_at_ms 8、tag 16、alg 1、"CBSG" 4），算在 payload_length 裡：轉送、SYNC_BATCH 的補發原樣帶著 |
| 簽什麼 | 協定版本、種類、表頭之後的全部（轉送區塊＋內容）、key_id、issued_at。不簽表頭（轉送時發送者、序號會換）；canonical 就是本來的大端序逐欄編碼 |
| 演算法 | PoC：HMAC-SHA256 取 16 B（`crypto.*`，自己實作、不加依賴）；alg 欄位留給 Ed25519。HMAC 是對稱的：全隊同一份金鑰表、知道金鑰的都能假冒 → 正式部署換 Ed25519 |
| issuer、nonce | issuer ＝ origin_id，金鑰用 (issuer, key_id) 找；nonce ＝ 轉送區塊的 (origin_session, origin_seq)。同一個 nonce 再收到 → `signed_repeats`（重放、轉送、補發都是），去重複照舊；同一個 nonce 內容不同 → 丟掉（`signature_conflicts`） |
| 非 issuer 的重送 | 驗過的（和自己簽的）存成「表頭之後的全部」，重送、轉送、補發時原樣帶上：補發都用原本的 origin，所以補給晚加入的節點也驗得過 |
| 授權 | TASK_ANNOUNCE 的 issuer 要在 `task_issuers`（空 = 有金鑰的都可以；閘道統一建任務時設 [200]）；取消、完成照原本的權限（建立者、cancel_authorities、執行者），有簽章之後 origin 不能冒充 |
| 模式 | `security_mode` none（＝ off，預設；命令列的 off 會被 YAML 讀成 false，要用 none）／sign（自己的簽、沒簽章的照收：換版的過渡）／require（沒簽章、驗不過的丟掉、不轉送） |
| 時間 | issued_at 比現在晚超過 30 s 的不收；不做「太舊」的檢查（補發本來就會帶舊的） |
| 金鑰 | `security_keys_file`（一行「機號 key_id 十六進位金鑰」，不要進 repo）；輪換：全隊先加新的 → 簽的一方 `security_sign_key_id` 換新的 → 舊任務都結束後再拿掉舊的（拿掉 = 撤銷，用舊金鑰簽的任務補發就驗不過了） |
| 機密性 | 不加密：交給 mesh／VPN（一般的 TLS 不能直接用在 UDP multicast） |
| 流量 | 簽的封包每則多 31 B（TASK_ANNOUNCE 128 → 159 B）；狀態類不變 |


## 九、時間的合約（任務欄位補齊 06，2026-11-18）

| 項目 | 合約 |
|---|---|
| 時鐘 | **wall time**（系統時鐘，`CLOCK_REALTIME`），全隊用 chrony 對時（毫秒級）。不用 monotonic offset：offset 要知道對方的開機時刻，重開機、補發、轉送時對不上；wall time 的時刻轉送、補發原封不動，期限不會往後推 |
| 單位與格式 | 程式內一律是秒（double）；封包是 ms 的低 32 位元（約 49.7 天循環），還原成離現在最近的那一個（`fromDeadlineMs`：±24.8 天；時間戳 s 用 `fromStampMs`：不晚於現在，對方稍快的當成現在）。0 = 沒有（`toDeadlineMs` 不會產生 0） |
| 欄位 | `created_ms`（建立時刻）、`release_ms`（可以開始）、`deadline_ms`＋`deadline_hard`（期限）、`expires_ms`（失效），都是建立者時鐘的**絕對時刻**；`duration_sec`（service_time）、`half_life_s` 是長度（秒）。InjectTask 的 `release_sec`、`deadline_sec`、`expires_sec` 是「從注入起算」，閘道換成絕對時刻；改版時相對時間沒變就沿用原本的絕對時刻 |
| 先後 | `release < 硬期限 ≤ expires`（閘道注入時檢查，不合拒絕）；軟期限只影響排隊（沒有期限的任務用 `created + max_queue_wait`），不檢查先後，過了也照做 |
| 出價時怎麼用 | 能開始 = max(到達、release、前置角色的里程碑、會合，09)；硬期限：開始晚於期限 → 不可行；**expires：完成晚於 expires → 不可行（一律是硬限制，不看 deadline_hard**：失效時執行中的也撤銷，做不完的白做）；執行中的任務不檢查這兩項（由 expireTasks、BT 處理）。價值衰減 `reward_decay` 只有 EXPONENTIAL（`half_life_s`，TDR），沒有其他型別的欄位 |
| 到了之後 | release 前不發 current_task（`AssignmentManager::dispatchTime`：release − 前往時間）；expires 到了各節點本機停止出價、撤銷自己的指派，建立者送 TASK_CLOSE reason 3 |
| 時鐘偏差 | 每則 CBBA_STATE 的 s 帶傳送者自己的送出時刻（**不參與出價的閘道也帶**，2026-11-18 起，多 6 B）；收的那端算「它的時刻 − 收到的時刻」（含網路延遲），絕對值超過 `clock_skew_warn`（0.5 s）告警一次（log），降到一半以下才解除。**只告警、不修正**：偏差直接平移那台定的時刻（閘道快 0.3 s → 全隊看到的 expires 晚 0.3 s；不會累積）；超過 `lost_timeout`（1.5 s）時多跳的失聯判定會錯 |
| 亂序 | 狀態類看新舊（CBBA_STATE 的 snapshot_id、AGENT_STATE 的 sequence），舊的丟掉；事件類用（種類, origin, session, seq）去重複；任務定義只收較大的 revision；TASK_CLOSE 比任務定義先到時先暫存。都不靠時間 |

測試：`test_time_contract`（expires 是硬限制、先後檢查、ms 循環、晚到的絕對時刻、偏差告警、偏差平移、±0.3 s 不誤判失聯、舊 revision／舊 CBBA_STATE 晚到）；
PDF 的四個驗收項目對照在 `test_time_contract.cpp` 開頭。

## 十、TASK_RELEASE（種類 16，2026-11-25，事件狀態確認）

依〈CBBA 指派、釋放與事件狀態確認設計〉：閘道的事件狀態要知道一次正式指派**為什麼**結束，才能決定「已到場」要不要保留。
協定版本仍是 5：沒升級的節點在 `parseHeader` 就丟掉種類 16（超過它認得的），其他照常。格式在 `wire_task_release.hpp`（63 B，轉送）。

| 項目 | 做法 |
|---|---|
| 誰送 | 結束自己「保留」或「執行中」指派的節點（`endAssignment` 帶原因）；失聯接手時撤銷別台鎖定的節點（executor 是失聯的那台、LOST_COMMUNICATION）。待接受的指派沒承擔過，不送 |
| 原因 | PREEMPTED（被高優先級任務中斷）、MANUAL_TAKEOVER（BT 回報 PREEMPTED，或 robot_state mode MANUAL）、EMERGENCY_STOP（mode ESTOP、E_SAFETY_STOP、detail 有 EMERGENCY／FAILSAFE）、LOST_COMMUNICATION（失聯接手）、BATTERY_LOW（E_LOW_BATTERY、BATTERY_RTL）、REVISION_CHANGED（改了平台、能力、優先級）、TASK_CANCELLED（過期）、EXECUTION_FAILED（其他執行失敗；我們加的）、UNKNOWN（BT 回報 STOPPED、robot_state 過期）。cbba_node 的 `releaseReasonOf`、`setReleaseHint` |
| 送法 | 錯開送 3 份（0、0.3、1.0 s），每份換新序號；收的一端依 (task_id, executor, assign_version) 合併 |
| 推定 | 沒收到 TASK_RELEASE、但 CBBA_STATE 的指派從別台已承擔的換掉：推定 UNKNOWN（持有者失聯時 LOST_COMMUNICATION），`release_inferred`；之後收到明確的蓋掉，推定的不蓋明確的 |
| 給誰用 | 閘道的 `assignments`（`TaskAssignment` 的 `released_*`、`release_reason`）；event_manager 的到場保留（`swarm_events/presence.hpp`） |

## 十一、CAPABILITY_RESTORE（種類 17，2026-12-12，故障能力的恢復）

E_HW 回報的故障能力是「故障」狀態（`failed_caps`），不是拿掉；修好後由值班從閘道下達恢復。協定版本 5 不變（沒升級的節點在
parseHeader 丟掉這種封包）。

| 項目 | 做法 |
|---|---|
| 格式 | 表頭 20｜轉送區塊 14｜target_id 2｜capability 1（tools.yaml 的位元位置）｜t_ms 8，共 45 B（`wire_capability_restore.hpp`） |
| 誰送 | `cancel_authorities` 裡的節點（閘道），`/gcs/restore_capability`（`RestoreCapability.srv`）；錯開送 3 份（0、0.3、1.0 s），每份換新序號 |
| 收的一端 | 轉送；來源要在 `cancel_authorities`、目標是自己才套用：清掉那個能力的故障標記、印 log，之後的 AGENT_STATE 帶回這個能力 |
| 簽章 | 有權限意義，`security_mode` 開時要簽（`isSignedType`） |
| 閘道的故障清單 | `/gcs/capability_faults`（std_msgs/String JSON）：fleet.yaml 宣告的能力 − 各台 AGENT_STATE 的可用能力（線上的），有變化才發；新故障 WARN、恢復 INFO |

# 補測情境：搶占、協同出價、回報故障能力（2026-12-11 構想；12-12～13 實作 1、3）

這三項 CBBA 內的計算只有單元／節點測試，沒有在完整系統（itest demo，Gazebo＋PX4＋Nav2＋狗 BT）裡驗過。
原則：照實際的事件流程觸發（偵測 → event_manager → 範本 → 閘道注入），**不寫死誰得標**——情境只安排「誰比較近、誰有能力」，
檢查 CBBA 的結果是否符合規則。三個都用 yard、`--dog nav2`，放在 `docker/itest/scenarios/`。

## 1. 搶占：`m3_preempt`——2026-12-13 完成（`20261213_100230`、`100918` 都 10／10）

實作時的調整：範本的 `commit_radius_m`、`preempt_margin_pct` 原本沒有傳到閘道（CBBA 支援、規劃器沒填，完整系統裡一直是 0）→
event_rules 加這兩個欄位、event_manager 填進 inject_task，巡檢需求範本設 3 m。告警從觸發到指派約 5.5 s（事件累積、規劃、注入），
狗又走 8 m：K1 放在東南角 (37, −23)（離每條狗巡檢線 31 m 以上）、執行者離 K1 18 m 以上才觸發、告警放在「5.5 s 後牠會到的位置」旁、
比別隻狗近 5 m 以上的空地（itest 的 `free_grid`）。檢查 P1 看執行者實際的執行順序（current_task 依序換成什麼），
條件一直沒成立判 FAIL。

（以下是原本的構想）

**要驗的**：執行中的低優先級任務，被附近新出現的高優先級任務搶走；接近目標（commit_radius 內）後不能被搶；被搶的任務交回、由別台做完。

| 時間 | 安排 | 預期 |
|---|---|---|
| 0 s | 值班的地面巡檢需求 K1（`ground_inspection_request`，P2），放在 dog50 巡邏線的遠端（約 25 m） | dog50 得標、出發 |
| dog50 走到一半（離 K1 > commit_radius） | dog50 旁邊 5 m 起火 F1（P0，`fire_response` 的地面角色） | dog50 最近 → **搶占**：K1 回報 PREEMPTED、交回；dog50 改做 F1 |
| 之後 | K1 重新競標 | 別隻狗（或 dog50 做完 F1 後）接走、做完 |
| 第二段（同一輪） | dog51 接了巡檢需求 K2，走到 K2 的 commit_radius 內時，旁邊起火 F2 | **不搶**：K2 照做；F2 由別隻狗接 |

**檢查**
- P1：K1 被搶占（dog50 的 task_result reason PREEMPTED、cbba_node log「搶占」），F1 由 dog50 接，從起火到 dog50 拿到 F1 ≤ 10 s
- P2：K1 之後由某隻狗做完（task_closed DONE），沒有重複認領
- P3：K2 沒被搶（dog51 一路做完 K2），F2 由不是 dog51 的狗接
- 狗之間、禁區、設備（Z1～Z3）照舊

**要做的**：情境檔（`requests`、`fires` 照 `after` 觸發：「dog50 拿到 K1 而且離 K1 還有 15 m 以上」、「dog51 離 K2 < commit_radius」）；
itest 加觸發條件（看狗的位置與 dog_assigned）與 P1～P3 檢查。程式本身不用改。

## 2. 協同出價：`m3_coop_bid`（A/B）——2026-12-13 改用 group 場景三 G17 做 A/B（完成）

實作：itest group 的 G17 本來就是這個情境（巡檢中的狗 A 接要等 UAV 觀測的地面角色）。加 `--node-param coop_bidding=false` 的對照組，預期反過來由空閒的 B 接（`docs/cbba_validation_20261213.md` 第 8 節：預設 dog1 90.3 對 89.1、關掉 dog2 93.1 對 91.5，兩組 6／6）。SITL 的 demo 版（下面的構想）沒做：分配對位置很敏感，group 的假身體比較穩定。

（以下是原本的構想）


**要驗的**：角色要等前置角色（precedence）或會合隊友（sync）時，CBBA 用「有效到達時間 = max(自己, 前置角色, 會合隊友)」出價，
不會因為「某隻狗自己到得最快」就硬搶，讓真正順路的狗接、其他狗留給別的任務。

**安排**（入侵範本：無人機先定位，front／rear 要等 target_localized、front／rear 會合）
- dog50：閒著，離 front 觀察點 15 m（自己約 10 s 到）
- dog51：正在做一個 P2 巡檢需求（還要約 25 s），做完離 front 觀察點 5 m
- 無人機定位要約 40 s（無人機從起降板飛過去）

| | 沒有協同出價（`coop_bidding:=false`） | 有協同出價（預設） |
|---|---|---|
| front 誰接 | dog50（10 s 到，比 dog51 的 30 s 早）→ 到了等 30 s | 兩隻的有效到達都是 40 s（等無人機）→ 比耗電：dog51 較近 → dog51 接 |
| 之後來一個 P1 任務在 dog50 旁邊 | dog50 被 front 綁著，要等別隻 | dog50 閒著，馬上接 |

**檢查**
- C1：有協同出價時 front 由 dog51 接、無時由 dog50 接（同一個種子跑兩次，`--node-param coop_bidding=false` 對照）
- C2：有協同出價時 P1 任務的接單時間明顯較短
- C3：兩次都完成入侵處置（E2），沒有重複認領

**要做的**：情境檔（安排 dog51 先接 P2 需求、入侵出現時間）；itest 的 C1～C3。注意：分配結果對位置很敏感，先用 itest group
（假身體、時間可控）確認差異穩定，再放到 demo。

## 3. 回報故障能力（E_HW）：`m3_hw_fault`——2026-12-12 完成（`20261212_012402` 14／14）

使用者 12/12：故障的工具是「故障」狀態，不是拿掉，修好要能恢復。實作：狗 BT patch 第 8 項（E_HW 時帶 failed_capability，
伯宇原本刻意留空）、adapter 的故障注入 `hw_fault_modes`（`DOG_HW_FAULT`）；閘道的 `/gcs/capability_faults`（fleet.yaml 宣告的 −
AGENT_STATE 的可用能力）與 `/gcs/restore_capability`（新機間封包 CAPABILITY_RESTORE，種類 17，轉送、簽章、只接受 cancel_authorities）；
swarm_interfaces 2.20.0（`RestoreCapability.srv`）。結果：H1 由 dog50 → E_HW → dog52 做完；故障期間 H2 不給 dog50、R1 照樣給 dog50；
下達恢復 3.1 s 後故障清單不再列出。

（以下是原本的構想）

**要驗的**：狗回報硬體故障（E_HW＋故障的能力），cbba_node 把那個能力拿掉——那個任務交回、由另一隻有同樣能力的狗接；
這隻狗之後**不再對需要那個能力的任務出價**，但其他任務照常；重開之前不會恢復。

**安排**（同 s4 的 fleet_caps：dog50、dog52 都有 thermal_camera）
- H1：熱像攝影機看到 TB2 過熱（thermal_anomaly，P1，要 thermal_camera）→ dog50 較近、得標
- dog50 到點 inspect（mode thermal）時，adapter 回報 **E_HW、failed_capability thermal_camera**（故障注入）
- 之後：H2 另一個熱異常（要 thermal_camera）、G1 一個儀表異常（不用 thermal）

**檢查**
- H1：dog50 回報 E_HW 後，H1 交回、由 dog52 接、做完
- H2：H2 不給 dog50（出價表 dog50 why=capability），由 dog52 做
- H3：G1 照樣可以給 dog50（只拿掉 thermal_camera，不是整隻狗停用）
- H4：`capability_restored` 沒有出現（故障能力到重開才恢復）

**要做的**：狗 adapter 的故障注入——`dog_adapter.py` 加參數 `hw_fault_modes`（例如 `[thermal]`：用這個模式 inspect 時回
E_HW＋failed_capability），在我們的 patch 加一項（第 8 項）、`dog_bt.sh` 的 `DOG_HW_FAULT`；情境檔、itest 的 H1～H4。
cbba_node 這邊已經有（`failure_codes`、`failed_caps`，單元測試過）。

## 順序建議

1（搶占）最單純、程式不用改 → 2（協同出價）先在 group 確認差異穩定 → 3（E_HW）要動狗 adapter 的 patch。

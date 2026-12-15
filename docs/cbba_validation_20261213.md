# CBBA 的範圍與驗證現況（2026-12-13）

整理 CBBA 在整條流程裡負責什麼、每一項考慮在哪裡算、測到什麼程度，以及 12/11～13 補測的結果與決定。
測試層級：**單元**＝gtest；**節點**＝`swarm_cbba/test`、`swarm_events/test` 的介面腳本（真的 cbba_node＋假 BT）；
**情境**＝itest SITL（Gazebo＋PX4＋Nav2＋狗 BT）。

## 1. 流程與分工

```
偵測器 ─Detection─► event_manager（GCS）─TaskSpec─► 檢查器 ─► 閘道 inject_task
   L1                L2～L6                                       PLN-2     L7（閘道也是一個 cbba_node）
                                                                                │ TASK_ANNOUNCE／TASK_SPEC（UDP）
                                                                                ▼
                                                         各台 cbba_node：可行性 → 出價 → 共識 → 正式指派
                                                                                │ current_task（含 spec）
                                                                                ▼
                                                                  BT（ExecuteSteps）→ adapter → PX4／Nav2
```

一句話：**CBBA 外**決定「有什麼任務、長什麼樣子」（要幾台、哪些角色、步驟、位置）；**CBBA 內**決定「這台能不能做、
做的話值多少、最後誰做」。不可行或不划算的任務這台**不出價**（等同 0）；全隊都不出價時 CBBA 不硬派，發 `task_orphaned`
（沒有能做的 3 s、沒人得標 30 s）、P0 10 s 沒人得標由閘道升級並送降級請求。優先級是分層比較（P0 先），不靠分數。

## 2. CBBA 外（注入任務之前決定）

| # | 考慮的事 | 在哪裡 | 測過 |
|---|---|---|---|
| 1 | 事件是否成立（分數累積、門檻、持續時間） | event_manager | 單元、節點、情境 |
| 2 | 多筆偵測是不是同一件事（時間、距離、track_id） | event_manager | 單元、情境（E3） |
| 3 | 派遣政策（完整範本／只派 1 隻／只記錄） | event_manager | 單元、情境（group） |
| 4 | 一件事要幾台、哪些角色 | 範本展開器 | 單元、情境 |
| 5 | 每個角色的步驟與參數 | 範本展開器 | 單元、情境 |
| 6 | 任務位置（觀察點、站開、移出禁區、站位錯開） | 範本展開器 | 單元、情境（S1） |
| 7 | 優先級、價值、half_life、期限的數值 | 範本 | 單元、情境 |
| 8 | 協同約束（先後、會合、all-or-nothing、optional、fallback） | 範本 | 節點、情境（group） |
| 9 | 搶占的設定（`commit_radius_m`、`preempt_margin_pct`） | 範本 → event_manager → inject_task | 單元、情境（m3_preempt）；**12/12 起才接上**，原本一直是 0 |
| 10 | 九層檢查（格式、詞彙、參數、前置條件、區域、機隊、續航、風險、規模） | 檢查器 | 單元、節點、情境（G20） |
| 11 | 要不要值班核准 | 閘道 | 單元、節點、情境（G18） |
| 12 | 告警風暴合併、誤報、結案 | event_manager | 單元、情境（E9、G18） |
| 13 | VLM 驗證 | event_manager | 只有介面＋假 VLM |
| 14 | 開放事件（VLM 提案）、`OVERFLY_PERSON`、`UNREACHABLE` | — | 沒做（2-1b 列為不做／要人員位置、路徑規劃） |

## 3. CBBA 內（每台 cbba_node 計算）

| # | 類別 | 考慮的事 | 測過 |
|---|---|---|---|
| 1 | 可行性 | 平台 | 單元、情境（跨能力分配 0） |
| 2 | 可行性 | 能力 ⊆ 現有能力 | 單元、情境（s4 的 C1） |
| 3 | 可行性 | **故障的能力**（E_HW）：標成故障、需要它的任務不出價，修好由閘道下達恢復 | 單元、情境（**m3_hw_fault，12/12**） |
| 4 | 可行性 | 樓層 | 單元、節點（場景都單一樓層） |
| 5 | 可行性 | 禁入區、禁飛區 | 單元、節點、情境（G16） |
| 6 | 可行性 | 高度上限、室內飛行 | 單元、節點 |
| 7 | 可行性 | 電量（做完並返航後 ≥ 存量；`must_return`＝false 時不算回程） | 單元、節點（`must_iface.sh`，12/13）、情境（m3_uav_fails） |
| 8 | 可行性 | 硬期限、release、expires | 單元、節點 |
| 9 | 可行性 | bundle 上限 | 單元、情境（U5） |
| 10 | 可行性 | 同組不同人（distinct） | 單元、節點、情境（G5） |
| 11 | 可行性 | 別台鎖定的任務 | 單元、情境（C10：分區恢復後執行中的不被搶） |
| 12 | 可行性 | 失敗後排除（永久／暫時） | 單元、節點 |
| 13 | 分數 | 到達時間、插入位置 | 單元 |
| 14 | 分數 | 時間折扣（half_life） | 單元、離線實驗（TDR 階段 A～D） |
| 15 | 分數 | 耗電比例 × w_E | 單元、離線實驗（狗的速度、耗電是佔位值） |
| 16 | 分數 | 成功率打折 | 單元、節點 |
| 17 | 分數 | 協同出價（等前置角色、會合隊友） | 單元、情境（group G17 A/B，12/13） |
| 18 | 排序 | 優先級 → 分數 → 機號 | 單元、情境 |
| 19 | 共識 | 17 條消解規則 | 單元（逐條） |
| 20 | 共識 | 鄰居失聯釋放 | 單元、情境（comm） |
| 21 | 指派 | 搶占（`can_preempt`、`preempt_margin`、commit_radius） | 單元、節點、情境（**m3_preempt，12/13**） |
| 22 | 指派 | 持有者失聯接手（P0 10、P1 15、P2／P3 30 s） | 單元、情境（C9、blackout、G9／G10） |
| 23 | 指派 | 改版（只改位置保留指派） | 單元、節點、情境（G6） |
| 24 | 協同 | 整組提交、gate、連鎖撤銷、降級 | 單元、節點、情境（group、M3） |
| 25 | 監控 | 孤兒任務、P0 10 s 沒人得標 | 單元、節點、情境（group） |

## 4. 12/11～13 補測的結果

| 測試 | 記錄 | 結果 |
|---|---|---|
| 弱網 loss（空地 6 台、12 個任務、每級 20 次） | `20261211_214218_loss` | 30%：5 s 收斂 **100%**、中位數 0.75 s／P90 1.06 s；70%：**90%**（1 次沒收斂）、2.81／4.72 s；兩級重複認領 0、跨能力 0。70% 和 11/15 的 100% 比稍差，在以往 90～100% 的起伏內。任務還是機器人直接建（舊路徑） |
| 網路分區 C10（新）：兩群 8 s 互相聽不到 | `20261211_220527_comm` | PASS：手上的任務照樣拿著、群內確認完成；各群建的任務由群內接、對面不知道；恢復後立刻一致、執行中的不被對面搶、沒有重複認領 |
| 100% 斷網 blackout（新流程，閘道也斷） | `20261211_221053_demo` | 13／13：P0 的火警角色斷網超過 10 s 由別台接手（設計：火警寧可重複）；恢復後全隊一致 |
| 搶占 m3_preempt（新） | `20261213_100230`、`100918` | 兩次 10／10：P1 告警搶走還沒接近目標的 P2 需求，需求之後做完；已在 commit_radius（3 m）內的不被搶 |
| 故障能力 m3_hw_fault（新） | `20261212_012402` | 14／14：E_HW 後交給別隻有同樣工具的狗；故障期間需要那個工具的不給牠、其他照接；值班下達恢復 3.1 s 後恢復 |
| 6 個情境回歸 | `test_20261211_143017`、`154925`、`172350` | 63／63、63／63、61／63（兩項避碰擦近，重跑都過，見第 5 節） |

## 5. 決定與發現

| 項目 | 內容 |
|---|---|
| 巡邏被插隊後 | 使用者 12/11：**回到被打斷的點、照順序繼續**（狗、無人機一樣；伯宇 BT 的設計）。〈2-1〉寫的「從最近的巡檢點接續」不照做 |
| E_HW 的故障能力 | 使用者 12/12：**故障狀態，不是拿掉**；修好由值班從閘道下達恢復（`/gcs/restore_capability`）。狗 BT 原本刻意不帶故障能力（理由：一次失敗就被排除到重開太重），改成可恢復後就帶上（patch 第 8 項） |
| `must_return` | `platforms.yaml` 的設定生效（原本讀了沒用）；目前兩個平台都是 true，行為不變 |
| commit_radius 沒接上 | CBBA、閘道都支援，但規劃器沒填，完整系統裡一直是 0（隨時可被搶）→ 12/12 補上 |
| D7 量測 | itest 原本拿另一台「最後收到的位置」比，兩台對飛時偏小（0.79 m 實為 0.97 m）→ 改成時間對齊（內插）。m3_two_persons 有一個每次都會發生的巡邏交會，避碰守在 0.9～1.0 m（安全距離 1.0 m），之後可能偶爾低於門檻 0.9 m |
| 狗擦近（Z2 0.77 m） | 真的擦近：Nav2 的碰撞預看只看自己的路線、局部 costmap 5 Hz、碰到才算碰撞。**模擬的 Nav2 參數是我們自己寫的**（RPP＋ObstacleLayer），不是伯宇的（MPPI＋STVL，`legged_nav2` 的參數檔我們沒有）。建議 `footprint_padding` 0.15 m＋局部 costmap 20 Hz，待決定 |
| 斷網中做完、被拒收 | 斷網中別台把持有者判失聯、接手（新版本），恢復後原持有者的完成版本較舊被拒收，任務重做一次。列在「待決定」，目前算設計 |
| 模擬架構 | 狗的 Nav2 搬到狗容器、相機橋接搬到無人機容器（`docs/sim_architecture_plan.md`）：Nav2 等不到接單 0、sim 丟包 20 % → 0.3～1.5 %（開場的 discovery） |

## 6. 還沒測、或測得不夠

- **弱網用新流程**：loss 的任務還是機器人直接建，沒經過閘道、TASK_SPEC、角色組
- **多樓層**：只有單元、節點（使用者 12/13：沒有場景，先不做）
- **TDR 參數**：E（狗的實測速度、耗電）、F（Gazebo）沒做（使用者 12/13：等伯宇的實測資料）
- **VLM、開放事件**：只有介面
- **實機**：真狗、Node-RED 無人機、真的 mesh、chrony、Jetson；實機狗上的 cbba_node 要跟伯宇一樣用 Cyclone DDS
- 12/13 補上的：協同出價（情境）、`must_return`＝false（節點）、簽章（完整系統）、時鐘偏差（節點），見第 8 節

## 7. 相關文件

- `docs/scenario_design_cbba_gaps.md`：搶占、協同出價、故障能力三個情境的設計與實作
- `docs/nav2_udp_drop_analysis.md`、`docs/sim_architecture_plan.md`：Nav2 丟包的原因、模擬架構調整
- `cbba_core/doc/protocol.md`：協定（CAPABILITY_RESTORE 的格式在 `wire_capability_restore.hpp`）

## 8. 12/13 的第二批（使用者 12/13 定的五件事＋補測；`docker/itest/test.sh batch1213`）

| 項目 | 做法 | 結果（記錄） |
|---|---|---|
| O3：空中角色被略過 | **甲**：入侵範本的 aerial_overwatch 拿掉最後的 `return_to_dock`，交接就是角色的終點，回程交給平台（做完照平常接回巡邏）。和 2-1b 範本不同，原因寫在 `event_rules.yaml`。itest 新檢查 **A1**（空中角色交接後 DONE、不是被 O3 略過） | 入侵情境 3 輪 A1 PASS；O3 一次都沒觸發（m3_uav_absent 走 O1、m3_uav_fails 走 O2，照設計） |
| 追蹤交接的條件 | 使用者 12/13：**全部＋不等＋底線**。在等無人機的角色（front、rear）裡，目前有執行者、連得上的都 `target_locked`（或 has_observation、已完成）才交接；沒有執行者、執行者失聯的不等；至少一個已鎖定才放手；最多跟 30 s。`handoverReady`（`step_leaves.hpp`，`test_skeleton` +2）；`Teammate.holder_lost`（swarm_interfaces **2.21.0**）；狗 BT patch 第 9 項：inspect 一開始就發 `target_locked` | `20261213_173052`、`173547`、`174146` 的 A1 都列出交接時兩隻狗都已鎖定或已完成 |
| Nav2 擦近 | `nav2_dog_params.yaml`：`footprint_padding` 0.15 m、local costmap 5 → 20 Hz | Z2 最近 1.63～12.98 m（原本 0.77 m）；Nav2 等不到接單 0、CPU 沒變重 |
| 一件事派多台 | 範本 `inspection_team_ground`／`_air`（三個角色、distinct、all_or_nothing）、事件 `team_*_inspection_request`（id 12、13）、角色 team_a～c；m3_close_tasks 改成兩則需求各要三台；itest 新檢查 **M1** | `20261213_121009` 11／11：三隻狗、三台無人機各一個角色，站位錯開剛好 2.00 m |
| 斷網後完成被拒收 | 不改，照設計（火警寧可重複） | — |
| `must_return`＝false | `swarm_cbba/test/must_iface.sh`（M0～M2） | 3／3：遠點 60 m 算回程的狗 infeasible、不算回程的出價 67.8 得標；近點 83.1 對 88.1 |
| 時鐘偏差 | `swarm_cbba/test/skew_iface.sh`＋`clock_skew_shim.c`（LD_PRELOAD 只偏一個程序的 CLOCK_REALTIME） | ±2 s 各 3／3：告警、持有者沒被誤判失聯、expires 兩邊差 < 5 s |
| 簽章 | itest 的 `--node-param` 擴充到 demo（閘道、無人機、狗），全隊 `security_mode require` 跑 m3_two_persons | `20261213_124746` 12／12，7 個節點都簽章、擋下 0 |
| 協同出價 | group 場景三 G17 加 `coop_bidding=false` 對照組 | 預設：巡檢中的 dog1 接（90.3 對 89.1）；關掉：空閒的 dog2 接、到了乾等觀測（93.1 對 91.5）。兩組 6／6 |
| 錄影改成事後重播 | 可行性試驗：`px4_sitl.sh` 的 `GZ_RECORD_DIR`、itest `--gz-state-log`、`docker/itest/gz_replay.sh`（重播＋錄俯瞰攝影機＋PSNR 比對）、`gz_replay_server.config` | ① 錄得出來：重播的世界叫 `default`、不載入紀錄裡的外掛 → 重播時用 `entity/system/add` 替俯瞰攝影機補掛 CameraVideoRecorder；PX4 的 server.config 重播時 Imu 當掉 → 只留場景廣播＋Sensors。248 s 對即時 228 s，差約 4 s。② 畫面一不一樣，PSNR 分不出（重播對即時 35.8～47.0 dB，即時自己隔 20 s 也有 37.9～45.2 dB）→ 要人看 `gz_replay/live_*.png`、`replay_*.png`。③ 省多少負載不量（使用者 12/13：即時錄影不會卡，不用再測） |
| 順便修的 | PX4 會把改過的參數存進 `rootfs/<N>/parameters.bson`：m3_uav_fails 設的 `COM_LOW_BAT_ACT 0` 之後每一輪 uav1 都留著 → `px4_sitl.sh` 開機時還原；`test_registry` 的事件數量 11 → 13 | s4_multi_dog 第一輪 uav3 起飛時 PX4 報電池異常、自己返航（141 輪只有這一次），重跑 11／11 |

**target_locked 是代用（使用者 12/13：先用 A，單純測功能）**：雲台 action 只有「每存一張照片」才回 feedback，模擬的雲台不拍照、等幾秒就回 OK，沒有「轉到位」的訊號，所以用 inspect 開始（狗已站到位、gate 開了、雲台開始轉向）代替「相機鎖到人」。
影響：狗已經在站位等無人機定位時，無人機一定位、gate 一開，兩隻狗同時開始 inspect、同時鎖定 → 無人機接手目標後很快就交接（`20261213_173547`：0.4 s）。之後：B 實機改成「第一張照片」；C 用狗前方相機的偵測（要接到 BT，和伯宇對）。

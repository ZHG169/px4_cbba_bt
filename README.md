# px4_cbba_bt

空地異質自主系統的**無人機端**：PX4 旋翼無人機以 CBBA 分散式拍賣分配任務，搭配行為樹（BT）執行，
與 Ghost Robotics V60 機器狗經由 Ad-hoc mesh 協同。

目前的流程（2-1b，`hetero-tasking`）：**偵測**（固定監視器、無人機下視相機、狗）→ **事件管理**（累積、關聯、事件狀態機）
→ **規劃器**把事件展開成一組角色（範本 `event_rules.yaml`）並檢查 → **閘道**注入 → **CBBA** 決定哪一台做哪個角色
→ 各台的 **BT** 逐步呼叫 **adapter**（`ExecuteStep`）執行 → 進度、結果回到事件管理，結案。

## 分支 `hetero-tasking`：異質機隊的任務分派

這個分支是 **2-1b（標準化模組、任務規劃器與事件偵測）** 的 CBBA 端與無人機端：從「每台看到事件自己建任務」改成
**偵測 → 事件 → 規劃器把事件拆成角色 → CBBA 決定哪一台填哪個角色 → 各台的 BT 執行**，讓無人機、機器狗（之後還有其他平台）
依能力分工、同一個事件可以由多台協同處理。

| | `main`（GitHub 停在 11/12 的 `2553ca8`） | `hetero-tasking`（11/14 起） |
|---|---|---|
| 誰建任務 | 載具自己（`new_task`，舊型 TaskType） | 偵測送到地面站的 **event_manager**（`swarm_events`：L2 累積、L3 關聯、L5 事件狀態機、L6 範本展開）→ **閘道**（不出價的 cbba_node，機號 200）`inject_task` 注入；舊型 `new_task` 保留到 M3 |
| 規劃與檢查 | — | **範本展開器**（`event_rules.yaml` → 角色、位置、站位離禁區）＋**九層檢查器**（格式、詞彙、參數、前置條件鏈、區域、機隊可行性、續航、風險、規模；`/gcs/validate`） |
| 可不可以出價 | 載具種類對應任務種類 | **能力過濾**：任務的平台 ∈ {不限, 我的平台} 而且需要的能力 ⊆ 我的能力（`registry/tools.yaml`）；區域、樓層、高度 |
| 一件事要幾台 | 一個任務一台 | **角色組（CB-4）**：同一個 incident 拆成多個角色（`group_id`），各角色分別拍賣；precedence、會合點、all-or-nothing、distinct、optional |
| 出價公式 | 舊公式（空間 × 時間成本、電池加權） | **時間折扣報酬（TDR）**：Σ 成功率 × 價值 × 2^(−到達時間 / half_life) − w_E × 耗電 / 可用電量；w_E 25、half_life P0～P3 60/120/300/600 s |
| 失效處理 | 失聯接手、失敗交回 | ＋連鎖撤銷、FallbackRequest（降級範本）、失聯接手做法 A、釋放原因與到場保留（TASK_RELEASE） |
| 協定 | 版本 4 的前半（64 位元 task_id、TaskSpec） | **版本 5**：TASK_PROGRESS、INCIDENT_UPDATE、DETECTION、TASK_REPORT、TASK_RELEASE、TASK_ANNOUNCE 128 B（區域）、簽章（HMAC PoC） |
| 介面 | swarm_interfaces 2.0 以前 | **swarm_interfaces 2.16.0**：`teammates`、`task_progress`、`incident_update`、`detection`、`InjectTask`、`ExpandIncident`、`ValidateTaskSpec`、`FallbackRequest`…；**`ExecuteStep.action`**（BT → adapter） |
| 註冊表 | — | `registry/`（actions、objects、tools、platforms、fleet、event_types、task_types）＋`site-config/yard`（區域、設備、觀察點、起降點、事件範本） |
| 執行端 | 各平台的 BT 自己接 Nav2、PX4 | **BT 只呼叫 `/<ns>/execute_step`，平台的事在 adapter**：無人機 `uav_adapter`（PX4：自動起飛、避碰、降落、平台狀態機）；狗目前是伯宇的 BT 加我們的 patch（直接接 Nav2），狗的 adapter 待對齊 |

**和 main 的關係**：還沒合進 main（伯宇 `git pull` main 不會拿到）；約好全隊一起換時再合。協定與訊息和 main 不相容：
用這個分支時，**全隊（含狗的 cbba_node、狗的 BT）都要用同一版重新編譯**（uav 容器編 7 個套件；狗的 BT `dog_bt.sh build`）。

**用法**

```bash
git checkout hetero-tasking
# uav 容器：重新編譯（切換分支、swarm_interfaces 改版後一定要）
colcon build --symlink-install --packages-select swarm_interfaces cbba_core swarm_cbba swarm_events px4_waypoint_node uav_px4_bt apriltag_fire_detector
# host：團隊 CBBA 的整合測試（閘道＋event_manager＋3 架無人機＋3 隻狗、假身體，不用 PX4），產生 report.md、group.mp4
python3 docker/itest/itest.py group --dogs 3 --kill-existing
# host：M1 展示的三個情境（PX4 SITL＋真 BT＋uav_adapter＋狗用真 Nav2）：無人機執行端、火警、入侵
bash docker/itest/run_m1_demo.sh
```

**目前狀態（2026-12-04）**

| 項目 | 狀態 |
|---|---|
| 2-1b M0：能力過濾、P0～P3、協定版本 4、TaskSpec、閘道、改版、過期、搶占、optional 關閉、DETECTION、介面 v2、註冊表 | ✅ 11/14 |
| 出價改成 TDR＋參數實驗（w_E 50 → 25） | ✅ `docs/tdr_experiment_plan.md` |
| CB-4 團隊協同（三批）＋失聯接手做法 A | ✅ |
| 任務欄位補齊（〈2-1〉第二節 13 列）：協定版本 5、區域註冊表、TaskSpec 檢查、核准、回報、證據、簽章、時間合約、協同出價 | ✅ 11/18；`docs/planner_task_definition_plan.md` |
| **事件流水線 L2～L6**（`swarm_events`）：累積、關聯、VLM 介面、事件狀態機（DISPATCHED → ON_SITE → EXECUTING → AWAITING_REVIEW → RESOLVED）、範本展開、降級、告警風暴、到場保留 | ✅ itest group 31／31（11/25）；`docs/l5_l6_plan.md` |
| **M1：uav_adapter**（go_to、inspect、wait、return_to_dock、patrol、track；可取消、有回饋）、BT 改走 `ExecuteStep`、例行巡邏與巡邏點預約 | ✅ 單元、SITL（`uav_bt_sitl.sh`、`uav_m1_sitl.sh`）、itest uav／demo `patrol_events`（11/29）；`docs/uav_adapter_plan.md` |
| M1 展示三情境（`run_m1_demo.sh`）、狗的禁區（Nav2 keepout）、站位離禁區邊線 0.8 m | ✅ 11/30 |
| 狗的 B 模式：真 Nav2＋運動學身體（`--dog nav2`） | ✅ 11/29；`docs/dog_nav2_b_mode.md` |
| **M2：九層檢查器**（`/gcs/validate`、`validate_task_spec`）；展開器也做前置條件鏈、禁區、安全距離、天花板 | ✅ 12/01；`registry/api.md` 2.1 |
| 伯宇的狗 BT 對接（參數名、standoff、直接發 task_progress、改版時重讀 spec） | 我們的 patch 好了（`docker/dog/task_manager_1120.patch`）；等他換協定 5、停用 event_bridge；`docs/event_pipeline_unification.md` |
| **M3 無人機部分**（12/02～04）：track 跟機上相機看到的會動目標、鎖定期間回報（incident_update）、追蹤交接（等後一棒 `depends_on_me` 的角色看到目標才結束；swarm_interfaces 2.18.0）、監視器 → 無人機的接手（對上監視器位置才跟、分不出先等、改版沿用追蹤狀態）、UAV 缺席降級（optional 空中角色略過，狗照樣做完） | ✅ itest `m1_s3_intrusion`、`m3_two_persons`、`m3_uav_absent`、`m3_uav_fails`；`docs/uav_adapter_plan.md` 第 5 節 |
| 狗看得到彼此（B 模式的模擬光達＋Nav2 `others_layer`）、狗的前方相機看人（V60 的 86°、10 m）、走動目標的事件關聯（`track_source`、`associate.speed_mps`） | ✅ 12/04 itest `m3_dog_spots_intruder`；`docs/dog_nav2_b_mode.md` |
| 照 2-1b 定的：track 上限 30 s；無人機在機上直接跑 cbba_node（經 Node-RED 橋接時才要地面站代理，M4 再看） | ✅ 12/04 |
| **M3 剩下的**（12/31）：狗跑共用 BT（`ExecuteStep`、看 gate）＋dog_adapter，才驗得到交接時機、狗靠 `skip_satisfies` 放行 | ⏳ 等伯宇的 dog_adapter（BT 共用、adapter 分平台） |
| M4：實機無人機（Node-RED 的 `/MAV1/api/*`，Oliver 的 drone_nodered）、真的 V60 | ⏳ |

設計文件：`ros2_ws/src/cbba_core/doc/cbba_m0_contract.md`（合約）、`cb4_design.md`（團隊協同、協同出價）、`formula/tdr_design.md`（出價公式）、
`protocol.md`（第八節簽章、第九節時間合約）、`parameters.md`（參數）、`docs/planner_task_definition_plan.md`（任務欄位補齊）、
`docs/l5_l6_plan.md`（事件流水線）、`docs/uav_adapter_plan.md`（無人機執行端）、`registry/api.md`（註冊表、/validate、TaskSpec、ExecuteStep 的對外格式）；
測試與報告：`docker/itest/README.md`、`docs/cbba_test_report_20261116.md`。

## 架構

```
sim ─┬─ sim_uav1_net（線）─ uav1 ─┐
     ├─ sim_uav2_net（線）─ uav2 ─┼─ mesh_net（無線電，可加 tc 丟包）─ gcs
     ├─ ...                       │
     └─ sim_dog_net（線）─ dog1～3 ┘
```

| 容器 | 代表 | 主要內容 |
|---|---|---|
| sim | 真實世界＋所有飛控 | Gazebo、每台無人機一個 PX4 SITL、相機橋接、狗的身體（方塊或 B 模式的 Nav2）、固定監視器的模擬 |
| uav1、uav2… | 每台無人機的機上電腦 | XRCE Agent、px4_state_bridge、cbba_node、BT（`uav_task_manager_node`）、`uav_adapter`、AprilTag 偵測 |
| dog1～3 | 每隻狗的機上電腦 | cbba_node（機號 50～52）、伯宇的 BT（task_manager＋我們的 patch） |
| gcs | 地面站 | **閘道**（不出價的 cbba_node，機號 200：`inject_task`、`assignments`）、**event_manager**（`/gcs/detections` → 事件 → 展開 → 注入；`/gcs/validate`、`/gcs/expand_incident`、`/gcs/incidents`） |

- 控制路徑（節點 → XRCE Agent → PX4）走每台自己的線，**不經過 mesh**；**DDS 只在機內**。
- 機間只有兩條 UDP multicast：
  - **CBBA 協定版本 5**（`cbba_node`，port 14600）：見 `ros2_ws/src/cbba_core/doc/protocol.md`（版本 3 的補發 `protocol_v3_sync.md`、
    版本 4 的合約 `cbba_m0_contract.md`、版本 5 的簽章與時間合約在第八、九節）。各版本互相拒收，全隊（含狗）要用同一版編譯。
  - **飛行層位置廣播**（無人機的 `flight_beacon`，port 14601，10 Hz；版本 3）：給避碰用的鄰機位置、速度、打算的速度，以及巡邏點預約。
- 用 `docker/scripts/mesh_tc.sh` 模擬丟包與延遲。

每台載具（無人機、機器狗）跑**同一個 `swarm_cbba/cbba_node`**（`agent_type: UAV／UGV`），它不依賴 PX4、BT、Nav2，
只透過固定格式的話題（`swarm_interfaces`）和機上的 BT 溝通；BT 再透過 `ExecuteStep` 交給平台的 adapter：

```
            ┌──────────────────────── 每台載具的機上電腦 ────────────────────────┐
 其他載具 ◄═UDP═► cbba_node ◄─ robot_state ── 狀態轉接（無人機：px4_state_bridge，mode 照 BT 的 bt_mode）
 閘道     （協定版本 5） │  ▲
            current_task │  │ task_result、task_progress、incident_update、detection
            teammates    ▼  │
                         BT ──/<ns>/execute_step（ExecuteStep.action）──► adapter ──► PX4／Nav2
                              ◄── platform_state ──────────────────────    （無人機：uav_adapter）
            └────────────────────────────────────────────────────────────────────┘
```

話題與規則見 `ros2_ws/src/swarm_cbba/README.md`、`swarm_interfaces/README.md`。
**機器狗端的使用說明**：`ros2_ws/src/swarm_cbba/README_v60.md`。

### 無人機的 BT 與 adapter（`uav_px4_bt`）

| 執行檔 | 說明 |
|---|---|
| `uav_task_manager_node`（BT） | 照機器狗端（伯宇）的 task_manager 骨架：急停 → 哨兵 → 佇列。**不碰 PX4**：`current_task.spec` 的 steps 逐步交給 adapter（葉節點 `ExecuteStep`），看 `teammates` 的 gate、發 `task_progress`、track 鎖定後發 `incident_update`；mode 依 adapter 的 `platform_state`（停在地上也出價）；人工指派、急停、例行巡邏（巡邏點預約）也在這裡 |
| `uav_adapter` | 接管 PX4，對外只有 `/<ns>/execute_step`：go_to、inspect、wait、return_to_dock、patrol、track；沒起飛自動起飛、平台狀態機（LANDED／AIRBORNE／EMERGENCY）、避碰、待命回起降點上空、低電量返航、被接管；看到火送 `detection`（交給事件流程，不自己建任務）。`cbba_uav.sh` 預設兩個都起；`EXECUTOR=adapter` 只起 adapter（手動測） |

- 移動：名目速度（剎車曲線）→ **避碰**（`avoidance.hpp`）→ 運動平滑層 → PX4 位置＋速度 setpoint。
  避碰：用鄰機「打算的速度」預測會不會碰（CPA）→ 會碰時依路權（一台動一台停 → 動的讓；都在動 → 機號大的讓；都停 → 只靠 CBF）
  → 讓的那台用 VO 轉向繞過（不停下來等）→ **二階 CBF**（剎車距離）保底 → 快撞上時才緊急退讓。
  公式與參數：`ros2_ws/src/uav_px4_bt/doc/parameters.md` 第五節；值在 `uav_px4_bt/config/uav_bt.yaml`；
  報告 `docs/reports/cbf_nonlinear_control_20261025.pdf`。
- **人工指派**（模擬平板）：`/<ns>/manual_override`（`ManualOverride.srv`）→ 交還手上的 CBBA 任務
  （`PREEMPTED_BY_MANUAL`）→ mode MANUAL、去指定點 → 做完回到 AUTO。
- **被接管、失效保護**：adapter 的平台狀態變成 EMERGENCY → BT 交還手上的任務（被人接管 `PREEMPTED_BY_MANUAL`、
  PX4 失效保護 `E_SAFETY_STOP`、低電量 `E_LOW_BATTERY`）、mode MANUAL、不出價；恢復後自動接著巡邏。
- 2026-11-26 起刪掉備用 BT（`uav_bt_node`）、舊的代理執行者（`task_executor`）：它們只會舊型任務。

## 目錄

```
registry/                     2-1b 註冊表（actions、objects、tools、platforms、fleet、event_types、task_types）→ registry/README.md；
                              對外格式（/registry、/validate、TaskSpec、ExecuteStep）→ registry/api.md
site-config/yard/             場域的位置標準（區域、設備、觀察點、起降點）、事件範本（event_rules.yaml）
docs/                         跨套件的文件 → docs/README.md：模擬測試的開啟方式（sim_launch_guide.md）、
                              插入任務點的使用方法（task_insertion_guide.md）、事件流水線（l5_l6_plan.md）、
                              無人機執行端（uav_adapter_plan.md）、狗的 B 模式（dog_nav2_b_mode.md）、和伯宇的對接
                              （event_pipeline_unification.md）
docker/                       模擬環境（Dockerfile、啟動腳本、Fast DDS、mesh tc）→ docker/README.md
├── gz/                       Gazebo 場景（fire_site、patrol_site、demo_site、yard）、模型（AprilTag、火點方塊、藍色任務平台）、
│                             視窗設定；demo_site、patrol_site、yard 由 gen_patrol_site.py 從 *_points.csv 產生
│                             （yard＝伯宇的變電所 100 × 80 m，障礙物在 yard_env.sdf.inc）
├── itest/                    自動整合測試（comm、uav、loss、demo、group）、情境檔（scenarios/）、M1 展示（run_m1_demo.sh）、
│                             固定監視器（fixed_camera.py）、手動插入（insert.py）、出價表、影片 → docker/itest/README.md
├── dog/                      狗的 BT 的 patch（task_manager_*.patch）、狗的 Nav2（nav2_dog.launch.py、參數範本）
└── scripts/                  cbba_uav.sh、px4_sitl.sh、gz_bridge.sh、cbba_task.sh、patrol_scenario.sh、fake_dog.py、mesh_tc.sh…
ros2_ws/src/
├── swarm_interfaces/         ROS 訊息（Task、RobotState、TaskResult…）→ swarm_interfaces/README.md
├── cbba_core/                CBBA 核心、機間封包、協定層、指派流程、離線模擬、單元測試（不依賴 ROS）→ cbba_core/README.md
│   └── doc/                  協定（protocol.md）、參數（parameters.md）、SITL 手動測試（sitl_test.md）、機器狗、外部規格書
├── swarm_cbba/               統一版 cbba_node（無人機、狗、閘道同一支）、註冊表載入、TaskSpec 檢查器、假 adapter、launch、yaml
│                             → swarm_cbba/README.md
├── swarm_events/             地面站的事件流水線（event_manager：L2～L6、範本展開、/gcs/validate）→ docs/l5_l6_plan.md
├── px4_waypoint_node/        takeoff_hover、px4_state_bridge（PX4 → RobotState）
├── uav_px4_bt/               無人機的 BT、uav_adapter、避碰（路權＋VO＋二階 CBF）、運動平滑層、位置廣播
│                             → uav_px4_bt/doc/parameters.md；tools/avoidance_compare（新舊避碰的離線對照）
└── apriltag_fire_detector/   下視相機的 AprilTag 偵測 → /uavN/fire_detection
```

`px4_msgs` 不在 repo 裡，由 `docker/scripts/setup_px4_msgs.sh` 依 PX4 版本（v1.17.0）下載。
隊友的 handoff 資料（`docs/handoff_uav_*` 等）不進 repo（`.gitignore`）。

## 快速開始

**1. 建置並啟動容器**（host）

```bash
cd docker
./build.sh          # 第一次，或 Dockerfile 有改時
./start.sh          # 依 .env（UAV_COUNT 等）產生 docker-compose.yaml 並啟動
./enter.sh uav1     # 進入容器：sim | uav1 | uav2 | ... | gcs
```

**2. 編譯 ROS 2 工作區**（在 uav1 執行一次，所有容器共用編譯結果）

```bash
setup_px4_msgs.sh                     # 第一次：下載 px4_msgs
cd ~/CBBA_BT/ros2_ws
colcon build --symlink-install --packages-select \
  swarm_interfaces cbba_core swarm_cbba swarm_events px4_waypoint_node uav_px4_bt apriltag_fire_detector
source install/setup.bash
```

切換分支後要重新編譯；不要在兩個容器同時編譯（共用同一個 build/、install/）。
只改 yaml、Python、shell、場景 SDF 不用重新編譯。

**3. 自動整合測試**（host，最快看到整條流程）

```bash
python3 docker/itest/itest.py uav                          # UAV 整串 U1～U6（閘道注入＋event_manager＋uav_adapter）
# 主要展示：yard、例行巡邏、巡檢需求、火警、入侵、人工指派（M1 驗收）；狗：fake（方塊）、bt（伯宇的 BT＋假 Nav2）、nav2（B 模式）
python3 docker/itest/itest.py demo --world yard --scenario patrol_events --seed 7 --dog nav2 --kill-existing
bash docker/itest/run_m1_demo.sh                           # M1 展示三情境：m1_s1_uav、m1_s2_fire、m1_s3_intrusion
# M3（12/02～04）：同一行換 --scenario；m3_two_persons（旁邊有路人，T1 接手對不對）、m3_dog_spots_intruder（監視器看不到的禁區、
# 入侵者一直走，E3 每個入侵者一個事件）、m3_uav_absent（沒有無人機）、m3_uav_fails（追到一半電量耗盡），F1 不卡住、Z2 狗之間不重疊
python3 docker/itest/itest.py demo --world yard --scenario m3_uav_fails --seed 7 --dog nav2 --kill-existing
python3 docker/itest/itest.py group --dogs 3 --kill-existing         # 團隊 CBBA＋事件流水線（31 項）、group.mp4
```

跑 `--dog bt`、`--dog nav2` 之前先在 uav1 跑 `dog_bt.sh build`（swarm_interfaces 改版後也要）；`--dog nav2` 要 sim 映像有 Nav2
（`./build.sh sim`）。

demo 的輸出在 `docker/itest/out/<時間>_demo/`：報告、Gazebo 俯視錄影（`gazebo.mp4`；加標籤的 `gazebo_labeled.mp4`：載具、
G／M／T／F 任務、誰在做哪個任務、事件字幕）、2D 動畫、下視相機錄影（`demo_cameras.mp4`）、
出價表（`bids.md`、`bids.svg`、`bids.csv`）。

**手動插入任務點**（兩個 terminal，說明見 `docs/task_insertion_guide.md`）：

```bash
# terminal 1：開環境（G1～G3 自動建立）
python3 docker/itest/itest.py demo --interactive --area -15 15 -12 8
# terminal 2：輸入 t（範圍內隨機任務點）、t x y、tf（任務點＋起火）、f（只起火）、l、q
python3 docker/itest/insert.py
```

**弱網量測（第 5 週，不開 PX4、BT）**：

```bash
python3 docker/itest/itest.py loss                          # 掉包 0／10／30／50／70%、延遲 50±30 ms，每個掉包率 20 次、每次 9 個任務
python3 docker/itest/itest.py loss --levels 30,50,70 --node-param completion_retry=0.5   # 換 cbba_node 參數比較
python3 docker/itest/itest.py comm --only C9                # 100% 斷網：各自做完手上的、恢復後一致
# 畫圖（sim 容器有 matplotlib）：多個目錄一起給時，參數不同的各畫一條線
docker exec -w /home/ncrl/CBBA_BT/docker/itest cbba_sim python3 plot_loss.py  /home/ncrl/CBBA_BT/docker/itest/out/<目錄>…  # loss_sweep.png（＋loss_params.png）
docker exec -w /home/ncrl/CBBA_BT/docker/itest cbba_sim python3 plot_tasks.py /home/ncrl/CBBA_BT/docker/itest/out/<目錄>…  # loss_tasks.png（每台分到幾個）
```

**4. 手動開 PX4 SITL**

| Terminal | 容器 | 指令 |
|---|---|---|
| 1、2、3 | uav1、uav2、uav3 | `cbba_uav.sh`（XRCE Agent＋BT＋uav_adapter＋AprilTag 偵測＋px4_state_bridge＋cbba_node；`EXECUTOR=adapter` 只起 adapter） |
| 4 | sim | `CBBA_WORLD=demo_site px4_sitl.sh 1`，再 `px4_sitl.sh 2`、`px4_sitl.sh 3`（第 1 台開 Gazebo） |
| 5 | sim | `gz_bridge.sh`（相機、`/clock`；要偵測火警時開） |
| 6 | gcs | 閘道＋event_manager，用 `/gcs/inject_task` 注入新型任務（步驟見 `docs/uav_adapter_plan.md` 的 SITL 測法） |

新型任務（帶 steps）由閘道注入，得標的 BT 逐步交給 adapter 執行、回報完成。各種測試的開啟方式整理在 **`docs/sim_launch_guide.md`**。

**5. 單元測試與離線模擬**（uav 容器）

```bash
cd ~/CBBA_BT/ros2_ws
colcon test --packages-select cbba_core uav_px4_bt && colcon test-result --verbose
bash src/swarm_cbba/test/g2_e2e.sh                # cbba_node 回歸測試（機器狗端的 T1～T10 等，不用 PX4）

SCN=src/cbba_core/scenarios
ros2 run cbba_core cbba_sim run $SCN/fire_3uav.csv --loss 0 --out /tmp/fire_3uav
ros2 run cbba_core cbba_sim insert ~/CBBA_BT/docker/gz/worlds/patrol_site_points.csv --out /tmp/insert
```

## 目前進度

2-1b（`hetero-tasking`）的最新狀態見上面「分支 `hetero-tasking`」一節的「目前狀態」。以下是 11/13 的 M0 紀錄與之前的進度（歷史，不再更新）。

**2-1b M0（11/20）的 CBBA 部分，11/13 的紀錄**（合約 `ros2_ws/src/cbba_core/doc/cbba_m0_contract.md`）：

| 項目 | 狀態 |
|---|---|
| 能力過濾（平台＋能力標籤）、優先級 P0～P3 | ✅ 單元、itest |
| 協定版本 4：64 位元 task_id（建立者｜世代｜流水號）、27 B 紀錄、24 B 摘要、任務定義 A 層；機內 task_id uint64 | ✅ itest comm --dogs 3、uav |
| 世代存檔、同機號偵測（`agent_conflict`） | ✅ |
| TaskSpec（TASK_SPEC 分段、快取、缺口請求、WAITING_SPEC） | ✅ |
| 閘道：非競標的協定節點（平台 0、能力 0）、`inject_task`（冪等、角色組 group_id）、`assignments` | ✅ 單元、手動（閘道＋狗） |
| 改版（revision）：只改位置／時間／價值保留指派、改平台／能力／優先級重新競標、落後的節點補新版 | ✅ 手動；**狗 BT 收到同 task_id 新 revision 還是照舊版做（要和伯宇對）** |
| 狗 BT 照 `current_task.spec` 建 tasks（`docker/dog/task_manager_spec.patch`） | ✅ 單元、端到端（閘道 → CBBA → 狗 BT） |
| 過期、失聯接手依優先級、commit_radius、optional 角色關閉、DETECTION | ✅ 11/13～14（之後的進度見「分支 `hetero-tasking`」） |

**之前（第 1～5 週）**：

| 項目 | 狀態 |
|---|---|
| PX4 SITL＋XRCE-DDS 模擬環境（多台）、mesh＋tc 弱網 | ✅ |
| CBBA 核心（17 條消解規則、連鎖退標、電池計分）＋單元測試 | ✅ |
| 機間通訊協定版本 2、協定層、UDP（擴散、完成確認、失敗交回、失聯接手、重開機、鎖定、指派版本） | ✅ itest comm |
| **協定版本 3**（10/28）：補發改成壓縮摘要 → 缺口請求 → 限速分批，弱網流量不再隨已結束的任務數增加 | ✅ 單元測試、itest loss；**和版本 2 互相拒收，全隊（含狗）要一起重新編譯** |
| **第 5 週弱網量測**（11/03～04，3 台、每次 9 個任務、每個掉包率 20 次） | ✅ 30% 掉包 5 s 內收斂 100%（目標 ≥ 95%）；0～70% 任務都有人接、全部做完，重複認領只有 70% 一次（40 ms 內自己讓掉）；每台平均 3 個，掉包越高越不平均（70% 時 1～5 個）；完成 → 全隊確認 30% 1.3 s、70% 11 s（約 `completion_retry` × 10 次，改 0.5 s 時減半）；mesh 4～14 kB/s／台。70% 沒有通過標準，是壓力測試 |
| **100% 斷網**（itest comm C9） | ✅ 斷網中手上的任務照樣拿著、做完本機確認、自己建的自己接；恢復後 0.1 s 全隊一致、沒有重複 |
| 統一版 cbba_node（無人機、機器狗共用，照機器狗端介面） | ✅ `g2_e2e.sh`；全隊火點去重複（`task_announced`，只有無人機發） |
| 無人機 BT（照機器狗端骨架）：起飛、巡檢、火警懸停監控、路過發現轉向、回起飛點、低電量返航 | ✅ itest uav 6／6、demo 全過 |
| 避碰：CPF → CBF（10/14）→ **預測衝突＋路權＋VO＋二階 CBF**（10/24 定案） | ✅ SITL yard 3 m/s：航線經過懸停的無人機時 VO 繞過、最近 2.25 m、不停頓；`test_avoidance` 15 項 |
| AprilTag 火情偵測、Gazebo 場景（fire_site、patrol_site、demo_site、yard）、俯視錄影、下視相機錄影 | ✅ |
| 人工指派（模擬平板 `manual_override`）、`manual_fire`／`assign_random` 情境、出價表 | ✅ itest demo 全過（10/21、10/24） |
| 動態重新分配（執行超時交還、PX4 斷線接手） | ✅ itest U6、`--scenario cbba_overrun` |
| 展示與測試工具：情境檔、兩個 terminal 手動／隨機插入、俯視動畫（電量長條）、D7 CBF 距離 | ✅ |
| 無人機被人工接管（切出 offboard）時停止出價、交還任務 | ✅ 單元測試、SITL（10/17：分得出人接管和 PX4 失效保護，切回後重新得標完成） |
| 機器狗 | 假狗（`fake_dog.py`）✅；伯宇的 BT 在模擬裡跑協定版本 4（套 `docker/dog/` 的兩個 patch，11/13）；真的 V60 ⏳ 等伯宇換成 main（協定版本 4＋兩個 patch），說明在 `swarm_cbba/README_v60.md` |
| GCS ↔ 載具 | 10/21 做過 Zenoh 白名單，11/04 拔掉（用不到；要再用從 commit `ec23b01` 拿回）；GCS 的插任務、監控、全體急停 ⏳ |
| Nav2 接入模擬（伯宇的 task_manager＋Nav2 取代假狗） | ⏳ 規劃見 `docs/nav2_integration_plan.md` |
| 能量模型校正（實機 ulog）、Jetson、實機 mesh | ⏳ |

缺失清單與週進度對照：`docs/progress.md`。

## 授權

MIT

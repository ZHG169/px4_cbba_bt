# 狗端（伯宇）怎麼接上這一套：使用說明（2026-12-01）

給伯宇：把你的狗、相機、警戒台接到 `hetero-tasking` 的 CBBA＋事件流水線（`swarm_events`）。
**為什麼這樣分工**見 `docs/event_pipeline_unification.md`；這份只講**怎麼做**。
地面站那一套的完整說明在 `ros2_ws/src/swarm_events/README.md`，狗的 cbba_node 的細節在 `ros2_ws/src/swarm_cbba/README_v60.md`。

## 0. 一句話

**你的狗的 BT、Nav2、狗的底層、雲台、相機偵測、警戒台畫面都照用；事件判斷、派遣、任務規劃改由我們的 `event_manager` 做，
你的 `event_bridge` 停用。** 兩邊只靠四個接點：

```
你的相機 intruder_watch ─(轉換器)─ Detection ─► /gcs/detections ─► event_manager ─► 閘道 ─► CBBA（UDP）
                                                                      │                      │
你的警戒台 ◄── /gcs/incidents、/gcs/operator_notices ◄────────────────┘                      ▼
           ──► /gcs/resolve_incident（判真、誤報、結案）                    每隻狗的 cbba_node（協定 5）
                                                                                              │ current_task（spec 的 steps）、teammates
你的狗的 BT（task_manager＋我們的 patch）◄────────────────────────────────────────────────────┘
           ──► task_result、task_progress ──► cbba_node
           ──► Nav2（/robotN/navigate_to_pose；禁區用 keepout 遮罩）、雲台
```

| # | 接點 | 你那邊要做的 |
|---|---|---|
| ① | 狗的 BT ↔ cbba_node（機內） | BT 套我們的 patch（第 2 節），cbba_node 換成新版 |
| ② | 相機 → event_manager（地面站） | 起轉換器 `watch_to_detection.py`（你的程式不用改） |
| ③ | 警戒台 ↔ event_manager（地面站） | 改讀 `/gcs/incidents`、按鈕改呼叫 `/gcs/resolve_incident` |
| ④ | 禁區 | Nav2 加 keepout 遮罩（`zones_to_keepout.py` 產生） |

## 1. 版本：全隊要一致

| 項目 | 版本 |
|---|---|
| 分支 | `px4_cbba_bt` 的 `hetero-tasking`（12/01 的 `114b04f` 以後） |
| 機間協定 | **版本 5**（你現在的是 11/14 的版本 4：兩邊**互相拒收**，任務收不到、也不會報錯得很明顯） |
| `swarm_interfaces` | **2.16.0**（你現在的是 2.0.0） |

所以要**同一天換**：所有狗的 cbba_node、你的 BT、地面站都用同一版重新編譯。

## 2. 換版（一次性）

### 2.1 取得程式

```bash
cd ~/px4_cbba_bt && git fetch origin && git checkout hetero-tasking && git pull
```

要放進你的工作區的（照你 `docs/bt_cbba/UPSTREAM.md` 的方式覆蓋）：

| 從 `px4_cbba_bt` | 用途 | 放在哪台 |
|---|---|---|
| `ros2_ws/src/swarm_interfaces` | 訊息、服務、Action | 全部（狗、地面站） |
| `ros2_ws/src/cbba_core`、`ros2_ws/src/swarm_cbba` | cbba_node（狗、閘道同一支） | 全部 |
| `ros2_ws/src/swarm_events` | event_manager、轉換器、禁區遮罩 | 地面站 |
| `registry/`、`site-config/yard/` | 註冊表、場域（區域、觀察點、範本） | 地面站（狗的 cbba_node 給 `registry_dir` 時也要） |
| `docker/dog/task_manager_1120.patch` | 你的 BT 的 patch | 狗 |

### 2.2 你的 BT 套 patch

patch 是照你 11/20 的 bt_ws（`6273c0a`）做的，內容是對接清單的第 1～3 項：

1. step 參數名稱照 2-1b：`go_to.standoff_m`、`inspect.duration_s`、`track.duration_s`、`wait.duration_s`、`alert_operator.severity`
   （舊名稱 `distance`、`duration`、`level` 當別名，照收）
2. 第一步 `go_to` 有 location **又有** `standoff_m`：location 是目標，從狗目前的位置往目標退 `standoff_m` 再站、面向目標
3. **BT 直接發 `/<ns>/task_progress`**（走路中、到場 arrived、開始 started、拍完 has_observation）；改版時重讀 `current_task.spec`

```bash
cd <你的 bt_ws>/src            # task_manager/ 所在的目錄
patch -p1 --dry-run < ~/px4_cbba_bt/docker/dog/task_manager_1120.patch   # 先試；11/20 之後你改過的檔案可能要手動合
patch -p1 < ~/px4_cbba_bt/docker/dog/task_manager_1120.patch
```

### 2.3 編譯

```bash
cd <你的 bt_ws>
colcon build --packages-select swarm_interfaces cbba_core swarm_cbba task_manager_interfaces task_manager
# 地面站另外加 swarm_events
```

`swarm_interfaces` 換版後，**所有用到它的套件都要重編**（包括你的 task_manager），不然執行時型別對不上。

## 3. 啟動

### 3.1 地面站（三個 terminal）

```bash
REPO=~/px4_cbba_bt
CFG=$(ros2 pkg prefix swarm_cbba)/share/swarm_cbba/config

# 1 閘道（機號 200，不出價）
ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/gcs -r __node:=gcs_cbba_node --params-file $CFG/cbba_gateway.yaml \
  -p registry_dir:=$REPO/registry -p site_dir:=$REPO/site-config/yard

# 2 事件管理：照你的規則（每個事件 1 隻狗、站開 2.5 m、做完等值班看照片）
ros2 run swarm_events event_manager --ros-args -r __ns:=/gcs \
  -p registry_dir:=$REPO/registry -p site_dir:=$REPO/site-config/yard \
  -p rules_file:=$REPO/site-config/yard/event_rules_boyu.yaml -p state_dir:=$HOME/.event_manager

# 3 你的相機 → Detection（你的 intruder_watch 照常開）
ros2 run swarm_events watch_to_detection.py
```

**不要再開 `event_bridge`**：兩個同時跑，同一個事件會注入兩組任務。

### 3.2 每隻狗（兩個 terminal；機號 50、51、52 對應 namespace `/v60`、`/v60_1`、`/v60_2`）

```bash
# 1 狗的 cbba_node（agent_id 要和你的 BT、fleet.yaml 一致）
ros2 launch swarm_cbba cbba.launch.py namespace:=v60
#   或：ros2 run swarm_cbba cbba_node --ros-args -r __ns:=/v60 -r __node:=v60_cbba_node \
#         --params-file $CFG/cbba_v60.yaml -p agent_id:=50 -p registry_dir:=$REPO/registry

# 2 你的 BT（用你平常的 launch；下面是要對的參數）
ros2 run task_manager task_manager_node --ros-args -r __ns:=/v60 -p agent_id:=50 \
  -p nav_action:=/robot1/navigate_to_pose -p ptz_action:=/v60/ptz_inspect -p base_frame:=robot1/base
```

- BT 和 cbba_node 之間的話題（都在 `/v60` 底下）：`current_task`、`teammates`（cbba_node → BT）；`task_result`、`task_progress`、
  `robot_state`（BT → cbba_node）。和你 handoff 的介面一樣，只多了 `task_progress`、`teammates`。
- 機間只走 CBBA 的 UDP multicast（`239.255.42.99:14600`），**不受 `ROS_DOMAIN_ID` 隔離**：同一個網段開兩套會互相看到。
  DDS 只在機內。
- 各機要對時（chrony）：協定的時間欄位是絕對時刻，差超過 0.5 s 會告警。

### 3.3 Nav2 的禁區（接點 ④）

你的 Nav2 目前不看 `zones.geojson` 的 `no_entry`，狗的站位我們會算在禁區外，但**路上**要 Nav2 自己繞開：

```bash
python3 $(ros2 pkg prefix swarm_events)/lib/swarm_events/zones_to_keepout.py \
  $REPO/site-config/yard/zones.geojson --out keepout_yard --platform quadruped
# 產生 keepout_yard.pgm、keepout_yard.yaml（給 filter_mask_server）、keepout_yard_nav2.yaml（加進 nav2_params 的片段）
```

我們模擬裡怎麼掛的可以照抄：`docker/dog/nav2_dog_params.yaml`、`docker/dog/nav2_dog.launch.py`（禁區放在膨脹層前的 StaticLayer，
路徑會和禁區留機身的距離；遮罩話題要用**絕對名稱**，否則 KeepoutFilter 收不到）。說明在 `docs/dog_nav2_b_mode.md`。

## 4. 你的警戒台要改的（接點 ③）

| 原本（event_bridge） | 改成 |
|---|---|
| 讀 event_bridge 的事件 | 訂 `/gcs/incidents`（`swarm_interfaces/EventIncident`，內容變了才發、transient_local）：`event_id`、`state`、`position`、`zone`、`roles`／`role_states`、`task_ids`、`confidence` |
| 通知 | 訂 `/gcs/operator_notices`（`std_msgs/String`） |
| 「真的」 | `/gcs/resolve_incident`，`verdict: 2`（到場後 ON_SITE、EXECUTING 才能判） |
| 「誤報／未發現」 | `verdict: 1`（同一處冷卻 5 分鐘） |
| 「確認完成」 | `verdict: 0` |
| 「再派一次」 | `verdict: 3`（事件在 AWAITING_REVIEW 時） |
| 核准（要核准的事件） | 閘道的 `/gcs/approve_task`，狀態看 `/gcs/approvals` |

`operator_name` 必填。事件狀態：CANDIDATE → CONFIRMED（高信心）／NEEDS_CHECK（中信心，派 1 隻確認）→ DISPATCHED → ON_SITE →
EXECUTING → AWAITING_REVIEW（任務都做完，等你看照片）→ RESOLVED；另外 FALSE_ALARM、ESCALATED、MERGED、EXPIRED。

```bash
ros2 service call /gcs/resolve_incident swarm_interfaces/srv/ResolveIncident \
  "{event_id: 'ev123-4', verdict: 0, operator_name: 'boyu', note: '已處理'}"
```

## 5. 驗收（yard，照 `event_pipeline_unification.md` 第 6 節的順序）

| 步 | 做法 | 要看到的 |
|---|---|---|
| 1 單狗 | 地面站 3.1、一隻狗 3.2；相機看到火（或手動連續送偵測，下面） | `/gcs/incidents`：CONFIRMED → DISPATCHED；狗收到 `current_task`（spec 有 go_to、inspect）、Nav2 繞開禁區、停在火前 2.5 m、拍照 → ON_SITE → EXECUTING → AWAITING_REVIEW；按結案 → RESOLVED |
| 2 兩隻狗＋一台無人機 | 兩隻狗；無人機用我們的 SITL（我們這邊開） | 入侵：前後兩隻不同的狗、會合；火警：無人機空中監看、狗地面確認 |
| 3 平板接管、急停 | 狗執行中時平板接管、或急停 | 接管：BT 回報 `PREEMPTED_BY_MANUAL`、mode MANUAL，事件在狗 5 m 內、60 s 內維持 ON_SITE；急停：維持 ON_SITE、通知值班 |

沒有相機時手動送偵測（**要連續送**，只送一兩筆會被遺忘）：

```bash
ros2 topic pub -r 2 -t 20 /gcs/detections swarm_interfaces/msg/Detection \
  "{detector: apriltag_fire, label: fire, score: 0.95, source: 'fixed_camera:test', position_valid: true,
    position: {x: 30.0, y: -10.0, z: 0.0}}"
```

聯合測試的環境：你的 `bt_v60` 容器（三隻 V60、三套 Nav2、狗的 BT、狗的 cbba_node）＋我們的容器（PX4 SITL、閘道、event_manager），
兩邊只靠 CBBA 的 UDP 互通、DDS 各自隔開，和實機的網路一樣；yard 世界兩邊是同一份。

## 6. 常見問題

| 現象 | 原因 |
|---|---|
| 狗的 cbba_node 收不到任何任務、閘道看不到狗 | 協定版本不同（版本 4 對 5 互相拒收）；或不在同一個網段、multicast 被擋 |
| 狗收到任務但回 `BAD_SPEC` | BT 沒套 patch（不認得 `standoff_m` 等新名稱），或 steps 裡有你的 BT 不認得的動作、參數（你 11/20 的 BT 認得 go_to、inspect、track、wait、speak、alert_operator、return_to_dock、patrol 八個） |
| 事件一直停在 CANDIDATE、不派 | 偵測不夠連續（要分數 ≥ θ_on 持續 `min_duration_s`）；或 `detector`、`label` 和 `event_types.yaml` 對不上（看 event_manager 的 log） |
| 一個事件派了兩組任務 | `event_bridge` 還開著 |
| 狗停在火點上 | BT 沒套 patch 的第 2 項（有 location 也要套用 `standoff_m`） |
| 事件不會變 ON_SITE、EXECUTING | BT 沒發 `task_progress`（patch 的第 3 項） |
| 啟動時型別錯誤、`undefined symbol` | `swarm_interfaces` 換版後有套件沒重編；刪掉 `build/`、`install/` 裡的 swarm_interfaces 重編 |

## 7. 還沒好的

| 項目 | 狀況 |
|---|---|
| 8F 場域 | 只有 yard；8F 要另外做 `site-config/8f`（你的禁區 `always`／`off_hours` 轉成我們的格式、觀察點、範本），之後做 |
| 狗的 adapter | 照「BT 共用、adapter 分平台」，你的 GoTo、PtzInspect 接 Nav2、雲台的部分之後要搬到 dog_adapter（`/<ns>/execute_step`），BT 換成和無人機同一套。你寫的 `dog_adapter.py` 請給我們對照（M3） |
| 真狗上的平板接管、急停 | 只有單元測試驗過，要一起在真狗上測 |

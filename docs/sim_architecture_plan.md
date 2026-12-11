# 模擬架構調整：每台載具的程式回到自己的容器（2026-12-11 規劃，還沒動手）

起因：`docs/nav2_udp_drop_analysis.md` 的分層 A/B。Nav2「等不到接單」是 sim 容器裡太多 DDS 程式（三套 Nav2 等約 40 個），
加上 sim 白名單 4 張網卡、關掉共享記憶體，同一則訊息在容器內送 4 份，程式開關時的 discovery 爆量塞滿接收緩衝區。
使用者 12/11 決定：**改架構面**——照實機，sim 只當「世界」，載具上的程式搬回各自的容器。

## 1. 問題整理（12/11 的數據）

| 項目 | 結果 |
|---|---|
| sim 丟包的性質 | 分層 92 %、完整系統 99.9 % 是 discovery 的爆量，集中在程式啟動、關閉的那幾秒（單次 20 萬～300 萬包）；平常幾乎 0 |
| 放大的原因 | ① 程式太多擠在 sim（三套 Nav2 約 24 個＋Gazebo 橋接、身體、錄影…）② sim 白名單 4 個 IP、沒有共享記憶體 → 同一則訊息送 4 份 |
| Nav2 等不到接單（完整系統 5 次） | 3 次在開場爆量裡；2 次是 controller_server 的資料 socket 剛好丟了目標請求（4 個 IP 各一份） |
| 影像 | 不是 Nav2 失敗的原因；但三路影像每條 29 MB/s 從 sim 用 DDS 送到 uav，錄影讓 sim 內部 730 MB/s |
| CBBA | 沒有降級（失聯、同機號、時鐘偏差都 0） |
| 另外 | 完整系統錄影時 Gazebo real-time factor 0.05～0.13（還沒查） |

## 2. 目標架構

照實機：**sim 是「現實世界」——Gazebo 與載具的機體（物理、感測器）；載具的「機上電腦」（控制）各自一個容器。**
（使用者 12/11 定：狗的身體模擬 fake_nav_body 是狗的機體，留在 sim，和無人機的機體在 Gazebo 一樣；只搬控制。）

| 容器 | 現在 | 目標 |
|---|---|---|
| `cbba_sim` | Gazebo、PX4 ×3、相機橋接（gz_bridge）、三套 Nav2、三個狗身體、錄影、itest 的 ros_bridge | **Gazebo＋三個狗身體**（機體）＋itest 的觀測（ros_bridge、錄影） |
| `cbba_uavK` | XRCE agent、uav_adapter、BT、fire_detector、px4_state_bridge、cbba_node | 上面全部 ＋ **PX4 SITL**（第 K 台）＋ **相機橋接**（只橋自己的相機） |
| `cbba_dogK` | 狗 BT（task_manager）、dog_adapter、cbba_node | 上面全部 ＋ **Nav2** |
| `cbba_gcs` | 閘道、event_manager、固定監視器模擬 | 不變 |

跨容器的是「機體 ↔ 機上電腦」的資料（和實機的感測器線、馬達線一樣）：狗是 cmd_vel、odom、TF、模擬光達（DDS 小訊息）；
無人機是 PX4 ↔ Gazebo 的感測器與馬達、相機畫面（gz-transport）。其他只有 Detection、任務、狀態、CBBA 的 UDP。

## 3. 各部分要做的事

### 3.1 狗（先做：直接解決這次的丟包）——2026-12-11 完成

**結果**（同一個情境 `patrol_events`、錄影開著、600 s；改前 `20261211_130831_demo` → 改後 `20261211_140302_demo`，都 11／11 通過）：

| | 改前（Nav2 在 sim） | 改後（Nav2 在 dogK） |
|---|---|---|
| sim 丟包 | 1343 萬（20 %） | 3.7 萬（0.33 %） |
| 狗容器丟包 | 1～1.7 萬（約 1 %） | 0.8～1.2 萬（約 0.5 %） |
| Nav2 等不到接單 | 5 次 | **0** |
| 狗 BT 的 NAV_FAILED(0) | 1 | **0** |
| Gazebo real-time factor | 平均 0.13 | **0.96** |
| 主機 CPU 平均／load | 17 %／7.1 | 12 %／3.4 |
| CBBA 降級（失聯、同機號、時鐘） | 0 | 0 |

剩下的丟包：開場 100 s 內的 discovery 爆量（每 5 s 最多約 1.2 萬，改前 340 萬）；資料只有影像（fire_detector 每台約 0.2 包/s、
錄影 record_cameras）。狗的 Nav2 資料 socket 只在開場有 100 包，執行中 0。影像的部分是 3.2。

回歸（`test.sh itest`，6 個情境，不錄影，`test_20261211_143017`）：**63／63 全過**；每一輪 Nav2 等不到接單 0、狗 BT 的 NAV_FAILED(0) 0
（12/10 同樣 6 個情境合計 69 次）；Gazebo RTF 平均 0.91～1.00；sim 丟包 0.5～1.5 %、狗容器 0.3～0.9 %（開場的 discovery）。



| 項目 | 內容 |
|---|---|
| 映像 | `robot.Dockerfile` 最後一層加 Nav2（和 sim.Dockerfile 同一組套件）；要重建 robot 映像、重開容器 |
| Nav2 | itest `--dog nav2` 的 `nav2_up.sh` 改在 `cbba_dogK` 啟動；結束、事前檢查也看狗容器 |
| 身體 | 照舊在 sim（機體）；cmd_vel、odom、TF、模擬光達跨容器（`sim_dog_net`） |
| 地圖、參數 | repo 有掛載，路徑照舊（`docker/itest/out/<run>/nav2/`） |
| 模擬時間 | Nav2 用牆上時間（參數沒有 use_sim_time），不用跨容器收 /clock |
| `tf_throttle` | 照舊在 sim（全系統一個） |
| `layer_ab.sh` | Nav2 與壓測（代替 BT）在狗容器 |
| 驗收 | `test.sh full`：sim、dog 的 RcvbufErrors、Nav2 等不到接單、CBBA 降級都 0；6 個情境回歸 |

### 3.2 無人機的相機（第二：影像不出機上）

| 項目 | 內容 |
|---|---|
| 做法 | `gz_bridge.sh` 拆開：sim 只橋 `/clock`（itest 用）；uavK 容器橋自己的 `/uavK/camera/*`（Gazebo → gz-transport → uavK，DDS 影像只在 uavK 內） |
| QoS | 影像 `BEST_EFFORT + KEEP_LAST(1)`（`ros_gz_bridge` 的 `qos_overrides`、設定檔 `publisher_queue: 1`；`fire_detector_node` 訂閱端同樣） |
| 映像 | uav 容器加 ros_gz_bridge、gz-transport |
| 錄影 | `record_cameras.py` 改直接訂 gz-transport，或只在要做影片時開 |

### 3.3 PX4（第三：更像實機，對丟包影響小）

PX4 在模擬裡不走 DDS（XRCE → uav 容器的 agent），搬出去主要是為了照實機。

| 項目 | 內容 |
|---|---|
| 做法 | `px4_sitl.sh` 拆成兩段：sim「開 Gazebo 世界」（不再由第 1 台 PX4 順便開）；uavK「開 PX4、在 Gazebo 生成自己的機體（遠端呼叫）、跨容器 lockstep」 |
| 映像 | PX4（sim 裡的 `/opt/PX4-Autopilot` 34 GB，只要 build 出來的執行檔與模型）＋ gz 函式庫 |
| 好處 | PX4 ↔ XRCE agent 變機內（localhost），和實機一樣 |
| 風險 | 每一步的感測器、馬達資料改跨容器，可能讓 Gazebo 更慢（現在錄影時已經 0.05～0.13，先查這個） |

### 3.4 共通

- 容器內改用共享記憶體（Fast DDS 設定加 SHM transport，跨容器照樣 UDP）：當初關掉是為了讓機間 DDS 經過 tc，
  現在 DDS 不走 mesh（`DDS_OVER_MESH=0`），理由已經不在。搬完架構後再看需不需要。
- 不加大接收緩衝區（使用者 12/11）。

## 4. 要決定的事

| 項目 | 選項 |
|---|---|
| 映像 | 一個 robot 映像全部裝（Nav2＋gz＋PX4，很大）／分成狗映像、無人機映像 |
| 順序 | 建議：狗 → 相機 → PX4；PX4 之前先查 Gazebo 錄影時的速度 |
| itest 的觀測 | ros_bridge、錄影留在 sim（它們是測試工具、不是系統），還是也搬 |

## 5. 量測工具（已經有）

`docker/itest/udp_sampler.py`（各容器的丟包、丟包的程式、discovery／資料）、`layer_ab.sh`＋`layer_report.py`（分層 A/B）、
itest L1（每輪各容器 RcvbufErrors、丟最多的程式、CBBA 降級）、`test.sh layers`／`full`。

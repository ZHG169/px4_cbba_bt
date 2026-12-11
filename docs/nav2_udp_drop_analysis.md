# Nav2「等不到 controller_server 接單」的根本原因（2026-12-10～11）

## 結論

**sim 容器的 DDS 在 UDP 接收緩衝區爆掉、丟封包。** Nav2 沒有掛掉，也不是 CPU 不夠。

我們的 Fast DDS 設定（`/tmp/cbba_fastdds.xml`）把容器內所有 ROS 通訊都逼成 UDP（關掉共享記憶體、只走容器網卡），
每個 socket 的接收緩衝區是系統預設 212 KB。相機影像、錄影、PX4 橋接等大流量在同一個容器裡用 UDP 傳，
尖峰時緩衝區塞滿、封包被核心丟掉。bt_navigator 送給 controller_server 的目標請求剛好被丟時，DDS 要等重傳，
而且 reliable 傳輸照順序交付，**排在後面的請求也一起卡住** → 「卡 1～2 秒、之後一次處理掉好幾個」→
bt_navigator 等 500 ms 沒回覆就回「失敗、沒有錯誤碼」。

| 容器 | 收到的 UDP 封包 | 緩衝區滿被丟掉（RcvbufErrors） | 比例 |
|---|---|---|---|
| **cbba_sim** | 26.4 億 | **6.01 億** | **約 23 %** |
| cbba_uav1 | 2.3 億 | 278 萬 | 1.2 % |
| cbba_dog1 | 7508 萬 | 75 萬 | 1.0 % |
| cbba_gcs | 3049 萬 | 0 | 0 % |

（2026-12-11 讀 `/proc/net/snmp`，容器開機約兩天以來的累計，含開視窗、錄影的輪次；`rmem_default` 212992、`rmem_max` 4194304）

緩衝區是一直被讀走的（不是「沒清掉」）：丟封包發生在**某一瞬間進來的量 > 緩衝區大小**、接收執行緒還來不及讀的時候。
一張影像幾百 KB，切成幾百個 UDP 封包幾乎同時到，212 KB 很容易塞滿。所以平常正常、只在尖峰的幾毫秒丟，現象是偶發的。

## 現象與影響

Nav2 的 log：

```
[bt_navigator] Timed out while waiting for action server to acknowledge goal request for follow_path
[bt_navigator] Goal failed
```

狗的 BT 收到 `NAV_FAILED(0)`（失敗、沒有錯誤碼）。日常巡邏時只是跳過那個點（大多沒被注意到）；**打到 CBBA 任務時**，
任務交回 CBBA、這隻狗 60 s 不出價，同組角色湊不齊就由閘道降級：

| 執行 | 情境 | 經過 |
|---|---|---|
| `20261210_154852_demo` | m3_dog_spots_intruder | rear（dog52）走到一半等不到接單 → 交還 → 另兩隻在同組（distinct）→ 10 s 恢復期到 → 整組取消、降級 single_dog_verify |
| `20261210_185521_demo` | s4_multi_dog | 氣體外洩只有 dog52 有 gas_sensor，它交還後全隊沒有能做的狗 → ESCALATED（E2、C1 FAIL） |

兩次都在送出後約 6.8 s 發生（走到一半、bt_navigator 重新規劃再送 follow_path 時），超過 patch 第 6 項重送的「4 s 內」條件。

## 調查經過（排除的可能）

### dog52 那一刻（`20261210_185521_demo`）

- controller_server 的**控制迴圈一直在跑**（狗照樣約 1.6 m/s 前進、後來走到終點），只有 269.98～271.82 s 之間沒處理新的目標請求，
  271.817 s 一次 Abort 3 個卡住的 handle
- 同一秒另外兩隻狗的 controller_server 都正常（每秒照常 `Passing new path`）
- 主機 CPU 16～20 %、Gazebo real-time factor 1.0

### 各個假設

| 假設 | 怎麼驗 | 結果 |
|---|---|---|
| 主機 CPU 不夠 | L1：每秒記主機 CPU、load average | **排除**：32 核平均只用 15～27 %；出事那秒 16～20 % |
| 開 Gazebo 視窗的負載 | `test.sh load`：同情境開／不開視窗各一輪 | 關視窗 CPU 平均 26 → 17 %，但「等不到接單」樣本太少、看不出差別 |
| Gazebo 跑太慢 | `gz_rtf.sh` 每 5 s 讀 `/world/yard/stats` | 不錄影時 RTF 0.86～0.99；偶爾一筆接近 0（生成模型時短暫停頓），和出事時間**沒有關聯** |
| 插單（halt 取消失敗）造成 | 統計 12/10 全部輪次 | **排除**：69 次裡只有 2 次前面有 `Failed to get result for follow_path in node halt!`（就是那兩次降級） |
| 容器 CPU 被限制 | `docker inspect` | **排除**：都沒有限制 |
| Nav2 本身／插單換目標／DDS 傳輸設定 | **E1／E2**：sim 容器只開一隻狗的 Nav2＋方塊身體，連續送目標、一半走到一半換掉，udp、shm 各 600 s | **兩種都 0 次**（135 個目標、66 次換目標） |
| 多套 Nav2 互相影響（DDS 探索、`/tf`） | **E5**：三隻狗的 Nav2＋身體同時跑、同時壓測，udp 600 s | **0 次**（197 個目標） |
| UDP 接收緩衝區爆掉 | `/proc/net/snmp` 的 RcvbufErrors | **sim 容器丟了 23 %** ← 根本原因 |

### 和錄影的關係

| 設定 | 「等不到接單」 |
|---|---|
| 開視窗＋錄影（12/10 白天） | 每輪 1～8 次，12/10 合計 69 次 |
| 不開視窗、不錄影（12/10 晚，6 個情境） | 合計 1 次（之後 s4 重跑一輪 3 次） |
| 只開 Nav2（E1、E2、E5） | 0 次 |

錄影時多了俯瞰攝影機、三台下視相機的影像，流量最大、丟得最多；不錄影時大幅減少但沒歸零（相機影像橋接給 AprilTag 偵測一直都在）；
沒有大流量時不會丟。和 UDP 丟封包的解釋一致。另外錄影時 `gazebo.mp4` 只有錄影時間的一半長（推算 RTF 約 0.5），
不錄影時直接量到 RTF 0.86～0.99。

## 改法

| | 做法 | 說明 | 狀態 |
|---|---|---|---|
| **1** | Fast DDS 設定加大 socket 緩衝區（`sendBufferSize`、`receiveBufferSize` 各 4 MB；`rmem_max` 已經是 4 MB） | 改 `fastdds/profile.xml.template` 一處；容器開機時 entrypoint 產生 `/tmp/cbba_fastdds.xml`，要 `./stop.sh && ./start.sh` 才生效 | 待做 |
| 2 | 容器內改用共享記憶體 | 最徹底。當初關掉共享記憶體是為了讓機間 DDS 經過 tc 掉包；DDS 現在不走 mesh（`DDS_OVER_MESH=0`），這個理由不存在了。要確認跨容器（狗的 BT ↔ sim 的 Nav2、無人機 ↔ PX4）照常 | 1 不夠時再做 |
| 3 | L1 加每輪各容器 RcvbufErrors 的增量 | 每輪都看得到有沒有丟封包，改了 1、2 可以直接驗證 | 待做 |

先做 1＋3，重開容器、跑一輪完整回歸，看 RcvbufErrors 增量和「等不到接單」是不是都降到接近 0。

先前討論過、**不是根本解**的補救（Nav2 出狀況之後才處理）：

| | 做法 | 狀態 |
|---|---|---|
| A | bt_navigator 的 `default_server_timeout` 500 → 2000 ms | 不做（使用者 12/10：其他參數先不動） |
| B | dog_adapter 遇到「失敗、沒有錯誤碼」就重送（拿掉 4 s 的條件） | 先不做；1 做完還有再考慮 |
| C | 暫時性失敗（E_TIMEOUT）的排除時間縮短 | 先不做（會動 CBBA 的失敗規則） |

## 分層 A/B（2026-12-11，使用者定：先不加大緩衝區）

先找出「從哪一層開始丟、主要流量是誰」，再決定改法。`bash docker/itest/test.sh layers`（`docker/itest/layer_ab.sh`）：
設定全部照現在，依序加上一層，每層 600 s（累加）：

| 層 | 內容 |
|---|---|
| L1 | 三隻狗的 Nav2＋方塊身體（sim），`nav2_stress.py` 直接對 Nav2 下目標（代替狗 BT 的 GoTo） |
| L2 | 相機 publisher：Gazebo（yard、不開視窗）＋PX4 ×3＋各 uav 的 XRCE agent＋`gz_bridge.sh`（lazy：沒人訂就不送） |
| L3 | 影像辨識 subscriber：各 uav 的 `fire_detector_node`＋`image_probe.py` |
| L4 | 閘道＋event_manager（gcs）＋固定監視器 `fixed_camera.py`＋各台 cbba_node（participate always）＋注入 6 個任務 |
| L4R | 加上 itest 錄影時的影像訂閱（sim 的 `record_cameras.py`） |

之後在全開的狀態逐一停掉一個來源，每個 300 s：A0 全開（對照）、A1 固定監視器、A2～A4 uavK 的影像訂閱、A5 錄影訂閱、
A6～A8 dogK（Nav2＋身體）。完整系統用 `test.sh full`（itest demo `patrol_events`，錄影開著、`--soak 600`），L1 印各容器的
RcvbufErrors 增量、丟最多的程式、CBBA 降級的 log 次數（`udp_report.md`）。

每個時段記（`report.md` 的總表）：各容器 RcvbufErrors 增量與比例、網卡流量（lo＝容器內的 DDS 繞回自己）、**丟包的 socket 屬於哪個程式**
（`ss -uamnpe` 的 skmem d，從 /proc/<pid>/cmdline 取節點名稱）、影像的 Hz／MB/s／延遲 p95／最長間隔、Nav2 接單延遲
（`nav2_stress.py` 新加的 `ack_s`）、bt_navigator 等不到接單的次數、CBBA 降級的 log（鄰居不參與、持有者失聯、同機號衝突、時鐘偏差、
鄰居數下降）。取樣在主機用 `docker exec` 讀 /proc，不加訂閱者。

**要先知道的**：模擬裡**固定監視器和狗都沒有影像**——`fixed_camera.py` 依位置直接發 `Detection`，狗的前方相機
（`fake_nav_body.py --persons`）也是。真的影像只有三台無人機的下視相機（Gazebo → sim 的 `gz_bridge.sh` → uavK 容器的
`fire_detector_node`；`ros_gz_bridge` 預設 reliable、深度 10，訂閱端 SensorDataQoS）和錄影（sim 的 `record_cameras.py` 訂三路）。
A1、A6～A8 照樣停，用來確認它們不是主因。12/11 讀的累計值已經有線索：sim 往 uav1～3 的線各送出約 1.95 TB（三條幾乎一樣，
是三路影像），sim 的 lo 收送 6.2 TB（容器內的 DDS 與 Gazebo 的 gz-transport）。

### 結果（2026-12-11：`out/layers_20261211_111954`、完整系統 `out/20261211_130831_demo`）

domain 42 的 port：17900＋10＋2k 是 **discovery（metatraffic）**，17911＋2k 是**資料**。依丟包的 socket 分開看：

| | sim 丟包 | discovery | 資料 | 爆量（5 s 內 > 2 萬）佔全部 |
|---|---|---|---|---|
| 分層（全程） | 2842 萬 | 絕大部分 | 只有錄影的 record_cameras 約 1200 包/s | **92 %** |
| 完整系統 600 s | 1343 萬（20 %） | 1328 萬 | 15 萬（v60_2 bt_navigator 10 萬、record_cameras 2.3 萬） | **99.9 %**（13 次，全在開場 220 s 內） |

1. **丟包幾乎都是 discovery 的爆量，發生在程式啟動、關閉的那幾秒**：L1 只有 Nav2 時，42 萬個丟包全在三支 `nav2_stress.py` 啟動的那 5 秒，
   之後幾乎是 0；每個時段開頭、結尾（壓測程式加入、離開）都各有一次 20 萬～280 萬包。sim 裡約 40 個 DDS 參與者（三套 Nav2 各約 8 個節點、
   身體、橋接…），**每個參與者有 4 個單播位址（sim 白名單 4 張網卡），Fast DDS 對每個位址各送一份**——同一個封包在 lo 上送 4 次，
   丟包也平均分在 4 個 IP 上。
2. **Nav2 等不到接單 5 次**：3 次在開場那次 300 萬包的爆量裡（13:10:55～57）；另外 2 次（13:16:56、13:18:04）正好是
   `/v60_1/controller_server` 的**資料 socket** 在那 10 秒內丟了 5 個封包（4 個 IP 各一份）——follow_path 的目標請求被丟。
3. **影像不是 Nav2 出問題的原因**：影像只從 sim 送到 uavK（完整系統每條線 29 MB/s），uav 容器丟的是影像本身（fire_detector 每秒約 10 包，
   best effort，丟了只是少一張）；錄影的 record_cameras 讓 sim 的 lo 從 66 MB/s 變成 730 MB/s、自己每秒丟約 1200 包影像。
   固定監視器、狗沒有影像，停掉沒有差別（A1）。
4. **CBBA 沒有降級**：持有者失聯、同機號衝突、時鐘偏差都是 0；「鄰居不參與」44 次是各節點第一次看到鄰居（閘道、起飛前、人工指派）。
5. 另外：完整系統錄影時 **Gazebo real-time factor 平均 0.13、後半段 0.05～0.06**（12/10 量到不錄影 0.86～0.99、錄影約 0.5），要另外查。
6. 逐一停掉（A2～A8）有腳本錯誤：`window` 的迴圈變數蓋掉呼叫端的 `i`，重開錯了對象（A3 起 uav1 沒重開、狗那幾段重開了 v60_2）。
   已修；A2～A8 的數字不能直接比。A0、A1、L1～L4R 不受影響。

### 改法（依數據）

| 順序 | 做法 | 解決 |
|---|---|---|
| 1 | **容器內改用共享記憶體**（Fast DDS 設定加 SHM transport，跨容器照樣 UDP） | 容器內的資料與 discovery 不再走 lo、不再一份送 4 次 → 開場爆量、controller_server 的資料丟包 |
| 2 | 影像 `BEST_EFFORT + KEEP_LAST(1)`、相機橋接搬到 uavK 容器、錄影改 gz-transport 或預設關 | uav 的影像丟包、錄影的 730 MB/s |
| 3 | 查 Gazebo 錄影時的 real-time factor | 和丟包分開的問題 |

### 原本規劃的改法（跑之前寫的）

| | 做法 | 說明 |
|---|---|---|
| QoS | 影像改 `BEST_EFFORT + KEEP_LAST(1)` | `ros_gz_bridge` 支援 `qos_overrides`（`-p qos_overrides./uavN/camera/image_raw.publisher.reliability:=best_effort`、`history:=keep_last`、`depth:=1`；設定檔 `publisher_queue: 1`）；`fire_detector_node`、`record_cameras.py` 訂閱端 KEEP_LAST(1) |
| 影像不出感知容器 | 建議：uavK 的相機橋接改在 **uavK 容器**跑（Gazebo → 用 gz-transport〔TCP〕直接到 uavK，DDS 影像只在 uavK 容器內） | 對應實機：相機與辨識在機上，跨機只傳 `Detection`。另一個做法（辨識搬到 sim）會讓影像在 sim 的 lo 上繞，反而加重 sim |
| 錄影 | `record_cameras.py` 改成直接訂 gz-transport，或只在要做影片時開 | 錄影是測試用，不該和系統搶 DDS |

改完照樣用 `test.sh full` 跑 600 s，目標：各容器 RcvbufErrors、Nav2 等不到接單、CBBA 降級的 log 都是 0。

## 這次加的工具

| 工具 | 用途 |
|---|---|
| itest `--headless` | demo 不開 Gazebo 視窗；錄影照常（伺服器的俯瞰攝影機） |
| itest `--no-video` | 跑完不做影片（2D 動畫約 8.5 分鐘、加標籤、放大、相機合成）；動畫資料照寫，D6 列補做的指令 |
| itest L1（`load.csv`、`gz_rtf.log`） | 每輪主機 CPU、load average、記憶體、Nav2 等不到接單次數、狗 BT 的 `NAV_FAILED(0)` 次數、Gazebo RTF |
| `docker/itest/gz_rtf.sh` | sim 容器每 5 s 讀 Gazebo 的 real-time factor |
| `docker/itest/nav2exp.sh`＋`nav2_stress.py` | Nav2 單獨壓測（`DOGS` 幾隻狗、`MODES` udp／shm、`DURATION`），`test.sh nav2exp` |
| `test.sh` 的 `load`、`nav2exp` | 開／不開視窗的負載比較；Nav2 實驗 |
| `docker/itest/udp_sampler.py`（12/11） | 主機端讀各容器的 UDP 計數、網卡流量、每個 socket 的丟包（`record`／`report`）；itest 的 L1 也用它 |
| `docker/itest/image_probe.py`（12/11） | uav 容器的影像訂閱量測（Hz、MB/s、延遲、最長間隔） |
| `docker/itest/layer_ab.sh`＋`layer_report.py`（12/11） | 分層 A/B，`test.sh layers` |
| itest `--soak N`（12/11） | 情境做完後照常跑到滿 N 秒才檢查，`test.sh full` |
| `test.sh itest` 預設 `--headless --no-record --no-video` | 回歸只要結果：一輪約 6 分鐘（做影片約 15 分鐘） |

## 順便發現、已修的

| 問題 | 影響 | 修法 |
|---|---|---|
| `fake_nav_body.py`：假的 `navigate_to_pose` 的 `else` 接在 `if args.persons` 底下（12/03 起） | B 模式沒給 `--persons` 時身體也開了 `navigate_to_pose`、和真 Nav2 搶同一個名字；反過來 `--dog bt` 模式給了 `--persons`（itest 一定給）時身體沒開，狗走不動。itest 一直用 `--dog nav2` 所以沒發現 | 改成 `if not args.nav2` |
| `nav2exp.sh` 的 `pkill -f` 比對到執行它的 `bash -c`、把自己殺掉 | 清理沒做，留下 4 個身體 | 比對樣式用 `[.]`、`[_]` |
| `nav2exp.sh` 速度代入整數 `3` | controller_server 拒絕啟動（`desired_linear_vel` 要小數） | 改 `3.0`（itest 的 `{float(speed):g}` 遇到整數速度也會踩到，狗目前是 1.5 所以沒事） |

## 和伯宇的設定對照

- 伯宇的 Nav2 用 **Cyclone DDS**；我們用 Fast DDS（純 UDP）。Nav2 社群常見「Timed out while waiting for action server to acknowledge goal request」配 Fast DDS。
- TF 降頻：伯宇 12/09 有 `tf_throttle`（`/tf` 每對座標留最新、50 Hz 發到 `/tf_slow`），因為三隻狗的**關節** TF 約 1 kHz、
  Python 的 TF 監聽各吃掉一個核心。2026-12-11 itest 照他的做法加上（sim 容器開一個 `tf_throttle`，`dog_adapter.py` 聽 `/tf_slow`，
  `dog_bt.sh` 的 `DOG_TF_TOPIC`）。我們的方塊身體三隻合計約 60 Hz，在模擬裡效果有限；接 gr_sim（真實步態）時才用得上。

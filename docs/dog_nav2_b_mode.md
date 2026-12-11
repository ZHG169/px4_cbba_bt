# 狗的 B 模式：真 Nav2＋運動學身體（2026-11-29）

## 為什麼

demo 的狗原本是「方塊身體」（`docker/scripts/fake_nav_body.py`）：自己提供假的 `navigate_to_pose`，沿直線（繞禁區）走到目標。
它驗得到 BT、CBBA、事件流程，**驗不到 Nav2**：規劃失敗（204、208）、keepout 擋不擋得住、繞障、真實的到達時間。
伯宇的完整腿式模擬（V60 URDF＋步態控制器＋Nav2，C 模式）要他的映像與 `legged_stack_ws`、`legged_nav`、`maps`（不在 git），
等 M1、B 模式收尾後再跟他拿（`docs/uav_adapter_plan.md` 的對話紀錄、使用者 11/29 的規劃）。

B 模式介於兩者之間：**Nav2 是真的，身體是運動學的**（積分 cmd_vel、沒有腿、沒有物理）。伯宇的 BT 只認三個介面——
`/<ns>/navigate_to_pose`、`/<ns>/ptz_inspect`、TF `map → <ns>/base_link`——所以 BT、CBBA、itest 的流程都不用改。

## 組成

| 部分 | 檔案 | 做什麼 |
|---|---|---|
| 地圖 | `docker/scripts/gen_nav2_map.py` | 從 `docker/gz/worlds/<場景>_env.sdf.inc` 把**底部低於 1 m、頂部高於 0.15 m** 的設備畫成占用格，`--obstacle` 指定的一律畫。yard 照伯宇 `v60_sim` 的 `yard_layout.yaml`／`make_yard.py`（config 的 `worlds.yard.nav2_map`）：0.05 m、圍牆內 100 × 80 m 外加 2 m（原點 (−52, −42)）、起降板畫成障礙——2026-11-29 用他的規則逐點比對（0.05 m、320 萬點）**完全一樣**（他的直立 tag 102 除外：我們的世界 10/24 拿掉了固定的 tag） |
| 禁區 | `ros2_ws/src/swarm_events/scripts/zones_to_keepout.py`（11/23 就有） | `no_entry` 含 quadruped 的區域 → KeepoutFilter 的遮罩（往外 0.3 m），和地圖同一個網格 |
| 啟動與監看 | `docker/dog/nav2_up.sh <ns> <參數檔>`（2026-12-07，從 itest 搬出來） | 啟動 → 等「Managed nodes are active」→ 「Aborting bringup」或 45 s 沒好就停掉重開（最多 3 次）；好了之後每 2 s 看 launch 和 8 個 Nav2 節點還在不在，少了就整套重開（最多 5 次，印「=== nav2 重開（執行中…）===」）。itest、手動都用它（config 的 `dog.nav2_start`）；itest 的 `nav2_bringup` 只等它的「Nav2 好了」 |
| Nav2 | `docker/dog/nav2_dog.launch.py`、`docker/dog/nav2_dog_params.yaml`（範本） | 每隻狗一套、在 `/<ns>` 底下：map_server、filter_mask_server＋costmap_filter_info_server（keepout）、planner（NavFn A*）、controller（Regulated Pure Pursuit，可原地轉）、behavior_server（spin、backup、wait）、bt_navigator、lifecycle_manager（autostart）。沒有 AMCL、沒有感測器（障礙都在靜態地圖；別隻狗不當障礙，和方塊一樣）。TF 用全域 `/tf`，frame 帶 `<ns>/` 前綴 |
| 身體 | `docker/scripts/fake_nav_body.py --nav2` | 不提供 `navigate_to_pose`；訂 `/<ns>/cmd_vel`（base 座標 vx、vy、wz）積分，速度上限 `--speed`、0.5 s 沒指令就停；發 `/<ns>/odom`、TF `map → <ns>/odom`（恆等）`→ <ns>/base_link`；照舊移動 Gazebo 方塊、假雲台 |
| 映像 | `docker/sim.Dockerfile` | 加裝 Nav2 要用的套件（不裝 navigation2 全套）。**要重建 sim 映像** |
| itest | `docker/itest/itest.py --dog nav2`、`config.json` 的 `dog.nav2_*` | 每次在輸出目錄的 `nav2/` 產生地圖、遮罩、每隻狗的參數檔；sim 容器起每隻的 Nav2（`nav2_<ns>.log`）與 `--nav2` 的身體 |

Nav2 跑在狗自己的容器（`cbba_dogK`，2026-12-11 起，和狗的 BT 同一處；原本在 sim 容器，見 `docs/sim_architecture_plan.md`）；身體照舊在 sim，cmd_vel、odom、TF、模擬光達經 `sim_dog_net` 的 DDS 跨容器。

## 怎麼跑

```bash
# 1. 重建 sim 映像（加了 Nav2），之後重開容器（容器裡在跑的東西會中斷）
cd ~/CBBA_BT/docker && ./build.sh sim && ./stop.sh && ./start.sh
# 2. 狗的 BT 照舊（dog_bt.sh build 已做過就不用）
# 3. demo
python3 docker/itest/itest.py demo --world yard --scenario patrol_events --seed 7 --dog nav2 --kill-existing
```

## 要看的

- `nav2_<ns>.log`：lifecycle 都 active（`Managed nodes are active`）、沒有 `Failed to create`、參數錯誤。
- `dog_bt_<ns>.log`：`navigate_to_pose` 的結果——成功、或 Nav2 的錯誤碼（到不了 → `NAV_FAILED(...)` → `E_UNREACHABLE`）。
- 狗不再走進禁狗區（之前方塊身體是自己繞，現在是 Nav2 的 KeepoutFilter 擋）；站位（規劃器算的 `go_to.location`）在禁區外，應該都到得了。
- 到達時間：RPP 會在轉彎、接近目標時減速，比方塊慢一些。

## 已知限制

- **沒有用到伯宇模擬端的狗的系統**（V60 URDF、腿式步態控制、狗自己的里程計與定位、他們的 Nav2 參數與地圖流程）：
  B 模式只有伯宇的 BT 和 Nav2 是真的，身體是我們的 Python 替身。所以這裡踩到的 TF 延遲（下面「第一次跑踩過的」第三列）
  是替身自己的問題，不代表他們的系統會有或不會有；狗本身的表現要 C 模式才測得到。
- 身體沒有腿、沒有物理：步態、轉彎半徑、站不站得穩，要 C 模式（伯宇的腿式模擬）才驗得到。
- ~~別隻狗不當障礙~~（2026-12-03 補上）：身體依別隻狗的 `/<ns>/odom` 發模擬光達 `/<ns>/others_scan`（LaserScan、720 束、8 m，
  別隻狗是半徑 0.45 m 的圓，`fake_nav_body.py --others`），local／global costmap 加 `others_layer`（ObstacleLayer，inf 的那束沿路清掉
  舊位置）。照伯宇 `v60_sim/scripts/others_cloud.py` 的想法（他用 STVL＋環形點雲；我們的 Nav2 沒有 STVL）。起因：
  `20261203_130045_demo` dog1 巡邏回 A1 時開進站在同一點（入侵範本的 front 觀察點）的 dog2，最近 0.15 m。itest 加 Z2（狗之間機身不重疊）。
- 狗的前方相機看人（2026-12-03）：`fake_nav_body.py --persons <world_now.json>`，身體朝向 ±43°、10 m（V60 的 camera.xacro：
  水平 1.50 rad、640 px）內的人 → `/<ns>/detection`（source `robot_camera:<ns>/front_cam`、track_id 2000＋人的編號），
  狗的 cbba_node 轉閘道。只看角度、距離，不算遮蔽。伯宇的 bt_ws 沒有狗相機的人員偵測（他的 `intruder_watch.py` 只用固定監視器，
  還把狗本身過濾掉）。
- 參數是第一版（速度照 `dog.speed`、inflation 0.7 m、robot_radius 0.45 m），跑過再調。

## 第一次跑踩過的（2026-11-29，最後 `docker/itest/out/20261129_154917_demo` 全過、三隻狗各約 30 次導航 0 失敗）

| 症狀 | 原因 | 修正 |
|---|---|---|
| 三台 PX4 都「Timed out waiting for Gazebo world」 | 重建 sim 映像後系統的 gz-transport 13.7.0、ROS 內附的 13.6.0；source ROS 時系統的 `gz service` 載到舊版（undefined symbol），世界其實有起來 | `docker/scripts/gz_system_env.sh`（拿掉 ROS 的 gz 路徑），`px4_sitl.sh`、`patrol_scenario.sh` 用它；`px4_sitl.sh` 改成等 scene/info（最多 `GZ_WAIT` 180 s），沒好就停 |
| 一隻狗的 Nav2 沒起來（lifecycle「Aborting bringup」，bt_navigator get_state 逾時） | 三套同時啟動 | itest `nav2_bringup`：先起身體再等 `Managed nodes are active`（45 s），沒好只重開這一隻（最多 3 次），BT 最後才起 |
| 巡邏點全部 `NAV_FAILED(102)`（Nav2「Transform data too old」map → <ns>/odom） | 身體發 TF 的計時器和積分的計時器同一個互斥 callback group，積分那邊同步呼叫 Gazebo set_pose，Gazebo 忙時 TF 停 1 s | TF 自己一個 callback group；map → <ns>/odom 改發 /tf_static；set_pose 搬到另一個執行緒（5 Hz、只送最新的） |

# 8F 室內情境：1 台無人機＋3 隻狗（2026-12-13 規劃；12/14 進度）

使用者 12/13 定：換成 8F 室內場（伯宇 09-15 現場掃的 Nav2 地圖，`live_map_8f_new.pgm`，0.05 m／格），**1 台無人機、3 隻狗**
（照 2-1b：室內無人機數量是待確認項目，M3 是「2 狗＋1 UAV」，狗多一隻照伯宇 8F 的三區分工）。無人機**外觀縮小**、走廊也要能飛；
起降點先用 (3, 15)（大廳中間偏西）。yard 照舊，兩個場景並存。

**現況（12/14）**：世界、PX4、無人機室內繞行、監視器、事件、規劃器都通了。狗的導航換成伯宇的 MPPI＋Smac 後（套件暫時裝在狗容器裡，見第 4 節）**兩個情境都通過**（火警 `20261214_113645`、入侵 `20261214_114219`）：範本照伯宇的規則（每個事件派最近的一隻狗）＋optional 的無人機角色，入侵者照他的路線停留。12/14 重建 robot 映像（MPPI、Smac 進映像）後再跑一次，兩個照樣通過（`20261214_124649`、`125424`）。

## 1. 來源

| 檔案（`docs/reference/` 底下） | 用到的 |
|---|---|
| `bt_ws_src_2026-12-09_d3db09a_wip /bt_ws/src/v60_sim/config/8f_map/live_map_8f_new.{pgm,yaml}` | 原始掃描地圖 |
| 同上 `config/8f_layout.yaml` | 牆的清理參數（高 3.2 m、去雜點、加厚、`clear_rects` 挖開的門）、三隻狗的出生點與巡邏線、6 台固定監視器（位置、朝向、90°）、火點、入侵者路線 |
| 同上 `scripts/make_pgm_world.py` | PGM → 牆的 mesh＋Nav2 地圖（我們照它重寫成只用 numpy：容器裡沒有 scipy） |
| 伯宇的 cam_coverage 圖（使用者 12/14 貼的） | 管制區 `elevator_lobby`（off_hours）、`west_corridor`（always）、監視器地面 2.4～25 m、牆會擋、入侵者路線 |
| `nav2_config_8f/`（使用者 12/14 放的） | `nav2_params_robot1_8f_effective.yaml`（8F 實際生效：MPPI Omni、SmacPlannerHybrid、機身、膨脹）、`nav2_params_base_legged_nav2.yaml`（legged_nav2 的基礎參數）、`nav2_robot.launch.py`（他的覆寫：速度上限、局部 costmap 加牆、到點誤差） |

狗：robot1 `/v60`（50）大廳南半、robot2 `/v60_1`（51）大廳北半、robot3 `/v60_2`（52）電梯走廊＋西門外走道。
伯宇的註記：西走廊 (−19, 0.8)、南走廊 (−8, −3.5) 只有 1.0～1.2 m 寬，狗的 Nav2 過不去，交給 cam5、cam3 看。
`legged_stack`（`docs/reference/legged_stack`）是 V60 的步態控制（OCS2 NMPC → WBC → ros2_control），不含 Nav2。

## 2. 步驟

| # | 項目 | 做法 | 狀態 |
|---|---|---|---|
| 1 | 世界 | `docker/gz/gen_pgm_world.py`（numpy）＋`docker/gz/8f_layout.yaml` → `docker/gz/worlds/8f.sdf`（照 yard 的格式：物理 4 ms、俯瞰錄影攝影機、起降點標記）、`models/8f_walls`（2846 個矩形，伯宇的是 2876）、清理過的地圖 `site-config/8f/map.{pgm,yaml}`；`docker/gz/worlds/8f_points.csv`（itest 開場要讀） | ✅ |
| 2 | 只用部分機隊 | itest 的 `worlds.8f`：`uav_ids: [1]`、2 m 高、1 m/s、`uav_visual_scale` 0.4（12/15 改 0.5，碰撞也縮）；狗照 3 隻；其他無人機容器不起 PX4。`--speed` 沒給時用場景的 `speed`；地面站指令的 `site-config/yard` 照場景換（`Env.site`） | ✅ |
| 3 | 場域 `site-config/8f/` | zones（照伯宇：`Z_ELEV_LOBBY` 電梯廳 off_hours、`Z_WEST_CORR` 西走廊 always；全層室內、天花板 3.2 m；`floor_id` 照 fleet.yaml 的 1）、pois（量過走得到）、docks（DOCK_1～3＝狗出生點、PAD_1 (3, 15)；PAD_2、PAD_3 只是閘道啟動時要檢查 fleet.yaml，8F 不用）、event_rules（從 yard 複製）、devices（空的） | ✅ |
| 4 | 狗的導航 | Nav2 地圖用 `site-config/8f/map.yaml`（itest 的 `prepare_nav2`）；參數 `docker/dog/nav2_dog_params_8f.yaml`（itest 在 8F 自動用，yard 照舊）。演變見第 3 節 | ✅ 照伯宇的 MPPI＋Smac（12/14 已進 robot 映像） |
| 5 | 無人機在室內 | 高度 2 m；**牆用格子地圖的 A* 繞行**（`uav_px4_bt` 的 `GridRouter`：和狗同一張地圖、牆加寬 0.5 m、看得到的最遠點；`test_grid_router` 7 項），adapter 參數 `occupancy_map`（預設 `CBBA_SITE_DIR/map.yaml`，yard 沒有這個檔＝不用）、`grid_clearance` 0.5（8F 12/15 起 0.35）；外觀縮小（`docker/gz/scale_model_visuals.py`、`px4_sitl.sh` 的 `UAV_VISUAL_SCALE`：只縮 visual，飛行模型照舊 x500） | ✅ 巡完 H1～H4（繞牆） |
| 6 | 固定監視器 | 照伯宇 6 台；地面 2.4～25 m 看得到（`min_range`、`radius`），牆會擋（`fixed_camera.py --map`，純 Python 讀 pgm：地面站容器沒有 PIL） | ✅ |
| 7 | 規劃器知道牆 | `swarm_cbba` 的 `Site::walls`（場域目錄有 `map.yaml` 就讀）；展開器的站位、錨點要離牆 0.8 m，站開點到目標之間不能隔著牆（不然會挑到隔壁房間）；`test_expander` +1（`StandPointAvoidsWalls`） | ✅ |
| 8 | 情境＋範本 | ① `8f_elev_intrusion`：照伯宇 11-09 的 demo 路線與停留（出電梯 → 門口站 50 s → 往南站 30 s → 走進西走廊到底），無人機穿過西門飛進走廊追蹤 ② `8f_fire`：伯宇的 fire1 (−15.3, 1.3)。範本 `site-config/8f/event_rules.yaml`：狗照伯宇的規則（每個事件派最近的一隻狗），入侵、火警各加一個 optional 的無人機角色；他的規則沒有的事件從 yard 補。12/13 的大廳入侵拿掉（大廳不是管制區） | ✅ 兩個都通過 |

測試：`bash docker/itest/test.sh sim8f`（unit → shared → 兩個情境，不錄影）；只跑情境：`SIM8F_STEPS=itest bash docker/itest/test.sh sim8f`；要影片：`SIM8F_STEPS=itest SIM8F_ARGS="--headless" bash docker/itest/test.sh sim8f`。

## 3. 測試紀錄（12/14）

| 輪次 | 改了什麼 | 結果 |
|---|---|---|
| `20261214_012541`、`013027` | 第一次 | 世界、PX4、無人機巡邏、狗 Nav2 起得來；**沒有事件**：地面站容器沒有 PIL，監視器模擬讀地圖時當掉 → 改純 Python；`test_grid_router` 的 `ClampGoalOutOfWall` 失敗（BFS 步數不是歐氏距離）→ 改一圈圈找 |
| `20261214_014323` | ↑ | 事件成立（cam4）；**閘道啟動時當掉**：fleet.yaml 的 PAD_2、PAD_3 不在 8F 的 docks.csv → 補上 |
| `20261214_014823`、`015308` | ↑ | 入侵：cam4＋cam5＋dog3 前方相機併成同一件；火警 6.7 s 派出角色。**狗走不到站位**（E_TIMEOUT 兩次 → UNREACHABLE 升級）；火警的狗站開點落在牆後 → 規劃器加牆（第 2 節第 7 項） |
| `20261214_021137`、`021624` | 8F 自己的 Nav2 參數（局部 costmap 0.05 m、padding 0、膨脹 0.6 m）＋規劃器加牆 | 照樣：RPP「detected collision ahead」2409 次、Controller patience exceeded，連巡邏都走不到 |
| `20261214_022937`、`023423` | RPP 前瞻 1.2 → 0.6 m、碰撞預看 1.0 → 0.5 s | 碰撞警告 2409 → 100 次，但 **dog1 卡在大廳柱子 (9.2, 5.2) 西邊 (7.9, 5.2)、dog3 卡在電梯走廊北端的窄口 (−10.3, 15.6)（1.58 m 寬）**；dog2（路上沒柱子）正常 |
| `20261214_024723`、`025208` | 機身改長方形 1.0 × 0.7 m | 一樣卡（碰撞警告回到 2606 次）→ **判斷是 RPP 本身的限制**（只追一條線，在柱子旁、窄口切轉角就停），不靠挪巡邏線繞過 |
| `20261214_103759`（火警）、`103200`（入侵） | 使用者放進伯宇的 Nav2 參數 → MPPI（Omni）＋SmacPlannerHybrid＋他的機身、膨脹 0.8／cost_scaling 10、進度與到點檢查（套件 `nav2_mppi_controller`、`nav2_smac_planner` 暫時用 apt 裝在 3 個狗容器） | **火警全部通過**：7.7 s 派出角色，dog3 走到站位確認、無人機從大廳繞牆飛進電梯走廊盯火，兩個角色都 DONE，無人機回巡邏。dog3 這次穿得過電梯走廊北端的窄口（RPP 卡住的地方）。**入侵**：事件關聯對（cam4＋cam5＋dog3 前方相機一件，E3 PASS），但從大廳派去電梯廳的 dog1（rear）、dog2（observer）都停在大廳西牆內側 (−0.9, 4～6)，Failed to make progress → 兩次 E_TIMEOUT → 升級。地圖量：大廳西牆在 x ≈ −1.4～−2.1，規劃器挑了南邊那條路（西南辦公區的門 → 辦公區 → 1.0～1.2 m 的南、西走廊），窄到推不動。伯宇的註記也說辦公區、西南走廊狗過不去（他的 demo 大廳的兩隻狗只留在大廳，電梯廳給 dog3） |
| `20261214_112756`、`112803` | 8F 的範本改成伯宇的規則（`site-config/yard/event_rules_boyu.yaml`：每個事件只派一隻狗，CBBA 挑最近的；使用者 12/14「它那邊怎麼做我們就照做」）＋入侵、火警各加一個 optional 的無人機空中角色 | event_manager 拒絕啟動：他的規則是 11/25 的，之後加的 7 種事件沒有範本 → 從 yard 補 |
| `20261214_113645`（火警）、`112842`（入侵） | ↑ | 火警全部通過；入侵的無人機角色 DONE（A1），但狗跟人時人很快走進西走廊底（狗過不去）→ 兩次 E_TIMEOUT。伯宇的路線中途有停留（電梯門口 50 s、往南後 30 s）→ itest 的入侵者路線點可以寫 [x, y, 站幾秒]（itest.py 的 intruder_at、intruder_actor.py） |
| **`20261214_114219`（入侵）** | 入侵者照伯宇的停留 | **全部通過**：cam4 4.9 s 看到，cam5、dog3 前方相機併成同一件；dog3 到場跟人、喊話 DONE；無人機飛進電梯走廊追蹤 DONE；回巡邏。T1「沒有無人機接手」：無人機跟的是監視器的位置，機上相機沒有鎖定到人（跟滿 30 s 結束），待查 |
| **`20261214_124649`（入侵）、`125425`（火警）** | **重建 robot 映像**（`robot.Dockerfile` 加 `ros-jazzy-nav2-mppi-controller`、`ros-jazzy-nav2-smac-planner`；`./build.sh uav`、`./stop.sh && ./start.sh`），MPPI、Smac 改由映像提供 | **兩個都全部通過**，結果和暫時安裝時一樣：入侵 cam4 5.0 s 看到、三個來源併成一件，dog3 跟人喊話、無人機追蹤 DONE；火警 7.6 s 派出角色，dog3 確認、無人機盯火 DONE。T1 照樣「沒有無人機接手」 |
| **`20261214_164003`（入侵）、`170112`（火警）——有影片** | 錄影＋後製（`SIM8F_ARGS="--headless"`）；`label_gazebo.py` 沒有內建鏡頭資料的場景改從世界檔讀 overview_camera（原本只認 yard 等舊場景，8F 的標籤版、放大版做不出來，入侵那輪補做）。火警第一次 `165551` 是 PX4 和 XRCE 偶發沒接上、無人機沒起飛，重跑就好 | 兩個都全部通過；每輪五支：`gazebo_labeled.mp4`（標籤）、`gazebo_zoom_labeled.mp4`（放大電梯廳、西走廊）、`demo.mp4`（2D 動畫）、`demo_cameras.mp4`、`gazebo.mp4` |

另外看到、還沒處理：dog1 開場時 Nav2 晚 1 秒接單（`server_timeout` 1 s），伯宇的 BT 碰到 NAV_NO_ACK 就把整個巡邏中止（11/30 也遇過），之後只接 CBBA 任務。和 8F 無關。

## 4. 狗的 Nav2：照伯宇的設定（12/14）

`docker/dog/nav2_dog_params_8f.yaml`：

| 項目 | 照伯宇 | 沒照（原因） |
|---|---|---|
| 規劃器 | SmacPlannerHybrid（Reeds-Shepp、轉彎半徑 0.35 m、smoother） | — |
| 控制器 | MPPI Omni（可以橫移；`fake_nav_body.py` 本來就吃 vx、vy、wz），評分項、速度（vx 上限照 itest 的狗速度 1.5）、加速度上限 | — |
| 機身、膨脹 | 長方形前 0.45、後 0.70、左右 0.35；膨脹 0.8 m、cost_scaling 10 | — |
| 檢查 | 進度（5 s 要移動 0.5 m）、到點（0.2 m、0.3 rad） | — |
| 別隻狗 | — | 用我們的 `others_layer`（他的是 STVL 體素層，要另外的套件；作用一樣） |
| bt_navigator | — | 用內建的流程（他的 `nav_to_pose.xml` 在 legged_nav2 套件裡，沒給） |
| 座標框、禁區遮罩 | — | 照我們的（`{ns}/base_link`、`{ns}/odom`、KeepoutFilter） |

**robot 映像（12/14 已重建）**：`docker/robot.Dockerfile` 加了 `ros-jazzy-nav2-mppi-controller ros-jazzy-nav2-smac-planner`，`./build.sh uav` 重建、`./stop.sh && ./start.sh` 重開，三個狗容器都有這兩個套件。yard 照舊用 RPP＋NavFn（共用的 `nav2_dog_params.yaml`），**換映像後的 yard 回歸還沒跑**。

## 5. 決定與限制

- **只縮外觀不會讓走廊變得能飛**：能不能進走廊看繞行離牆多遠（clearance）。8F 用 0.5 m。實測地圖：電梯走廊約 3 m 寬，中間留 2 m；
  大廳西門 1.5 m 留 0.5 m；格子地圖加寬後窄的地方自然過不去，不另畫禁飛區。實機的室內定位誤差比模擬大，clearance 之後要照實機調。
- 飛行模型照舊是 x500（約 2 kg、對角 0.77 m）：真的縮成小飛機要改質量、慣量、馬達、PX4 參數，不划算。
- 只有 1 台無人機：機間避碰用不到，只剩牆。
- 還沒做：狗的前方相機、無人機的下視相機模擬不會被牆擋（只有固定監視器會）；樓層編號照 yard 用 1（名稱寫 8F）；
  itest 的 Z3（設備）在 8F 讀不到障礙（沒有 `8f_env.sdf.inc`，只是 INFO）。
- 伯宇的狗身體是 gr_sim 的步態模擬，我們是運動學方塊身體（`fake_nav_body.py`），步態造成的差異看不到。
- **無人機在室內沒有真的鎖到人**（每一輪的 T1「沒有無人機接手」）：它跟著監視器給的位置飛滿 30 s 上限，機上相機（`onboard_person_sim.py`）沒確認是那個人，待查（可能是 2 m 高的下視範圍、或人在走廊裡看不到）。
- 範本的狗部分照伯宇的規則：入侵只派一隻狗（沒有 front／rear 包夾、不等無人機定位），所以 8F 驗不到「全部鎖定才交接」；那一塊在 yard 驗（`m3_two_persons` 等）。

## 6. 待辦

1. yard 回歸（換映像後）：`bash docker/itest/test.sh itest`
2. 查無人機在室內沒鎖到人（T1）：**12/15 查到原因是根本沒飛到現場**（`gazebo_video_style_plan.md` 第 7 節）。原因：8F 沒有禁飛區，
   是室內繞行的格子地圖——① 清理過的地圖只有牆（0）和空地（254），建築外面也是空地；② 大廳往西的門（`8f_layout.yaml` 的
   `clear_rects` `[0.5, 16.8, 1.4, 17.8]`，挖開約 0.9～1 m，牆加厚後可用約 0.75 m）在離牆 0.5 m 時關死。A* 只好從建築外面繞（約 100 m，
   直線 30 m），40～57 s 後空中角色被收掉時還沒到。重算：離牆 ≤ 0.35 m 時建築裡有 36 m 的直路，≥ 0.38 m 就只剩外面那條。
   **12/15 使用者：室內改用 250 級的無人機**（整機約 0.38 m），不換模型：
   - 第一次（`test_20261215_140053`：`20261215_140055`、`141743`）：`grid_clearance` 0.3、外觀 0.4 → 0.5，碰撞沒縮。報告全部 PASS，
     但**兩輪無人機都在約 40 s 撞到大廳柱子 (9.2, 5.2) 翻機**（巡完 H1 (8, 5) 往東出發，空中離牆最近 0.21 m；PX4 一直報
     Attitude failure (roll)，之後 go_to 全逾時，入侵那輪高度還跳到 −8 m）。x500 的螺旋槳也有碰撞（外緣離中心約 0.39 m），
     我之前說「只有機身 0.35 m 方塊」是錯的。入侵那輪撞之前曾走建築裡往西（最近離目標 11.6 m），37 s 後被收掉
   - 第二次（待跑）：`scale_model_visuals.py` 碰撞也縮 0.5、拿掉螺旋槳的碰撞（掛在會轉的 rotor link 上，挪位置會繞馬達軸轉），
     碰撞剩機身方塊半對角約 0.125 m；`grid_clearance` 0.35（建築裡的路最多只能留到這麼寬）
   - 第二次（`test_20261215_143914`：`143915`、`145555`）：**沒有翻機**（高度 1.96～2.04 m），無人機穿過大廳西門到場（入侵 +36.8 s、火警 +42.8 s，
     火警那輪下視相機 2.3 s 後看到火、誤差 0.1 m）。空中離牆最近 0.25 m（大廳方柱旁，碰撞半對角 0.125 m，只剩 0.12 m）→ 巡邏點 H1 (8, 5) → (7, 3.5)、
     H2 (24, 5) → (24, 3.5)（原本在兩根方柱那一排上，H1 → H2 的直線穿過柱子；挪後直線離牆 1.24 m），待重跑
   - 入侵那輪的順序和 2-1b 的「空中先到定位 → 交接給狗」相反：dog3 +27.4 s 到、開始 track（10 s 後 TARGET_LOST）→ 喊話 → +39.0 s 做完；
     uav1 +36.8 s 才到，+39.1 s 被收掉（沒確認任何東西）。使用者 12/15：**這不是錯**——8F 範本沒規定順序、狗確實先看到，不加 precedence；itest A1 在沒規定順序的範本只記錄（INFO），不判 PASS／FAIL
   - 8F 的範本：狗（front、ground_fire_verify）必要、無人機（aerial_overwatch）optional、沒有 coupling——狗不等無人機，狗先做完空中角色就被收掉（O3 甲）。四輪都是 cam4 最先看到；狗離目標 11～17 m、1.5 m/s，無人機 28～38 m、1 m/s 還要繞牆，所以無人機都沒到。這是範本允許的，不是錯；itest A1 的說明改照實寫（不再寫「交接後回報成功」）
   - adapter、itest 都沒發現翻機（平台狀態一直 AIRBORNE、報告 PASS）：要加墜機偵測（高度掉到巡檢高度一半以下、姿態失效）
   還沒做（使用者先只縮小）：建築外框（外框外不能飛，不然門一窄又會從外面繞）、itest 檢查空中角色結束前真的到過目標附近
3. dog1 開場 Nav2 晚接單、伯宇的 BT 把巡邏整個中止（和 8F 無關，11/30 也遇過）
4. Gazebo 標籤影片的新樣式（使用者 12/15 的範例圖）：12/15 做好，等使用者看影片（`docs/gazebo_video_style_plan.md` 第 6 節）
5. 狗的 track 只跟 10 s 就回報 TARGET_LOST（人站著不動時；使用者 12/15：先照原本），見 `docs/gazebo_video_style_plan.md` 第 5 節
6. commit（8F 全部、12/13 的報告與積木編輯器構想等文件都還沒 commit）

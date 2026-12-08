# gr_sim（V60 真實步態模擬）的現況與整合（2026-12-08 分析）

## gr_sim 是什麼

- `docker/gr_sim/`（`github.com/yuhsiKao/gr_sim`，Apache-2.0；`third_party/GhostSDK_1.0.1` 是**私有子模組、唯讀**）：
  Ghost Robotics 官方的 V60 控制器（GhostSDK 1.0.1）接上可替換的物理引擎——MuJoCo（預設）、Bullet（Ghost 自己的世界）、
  Gazebo Harmonic、`remote`（物理在另一個程序 `gsim_server`，一個世界可以多隻狗）。也就是**真的四足步態控制**，
  比我們 B 模式（`docs/dog_nav2_b_mode.md`：真 Nav2＋運動學身體）真實，對應之前說的 C 模式。
- 兩種跑法：
  - 單機：一個容器 `gr-sim`（`docker/compose.yaml`，host 網路），一個 `ghost_sim` 同時跑控制器和物理。
  - 多機：`scripts/multi.sh start` 依 `config/multi_robots.yaml` 開 `gr-physics`（`gsim_server`，世界）＋每隻狗一個 `gr-robot-<i>`
    （`ghost_sim`，各自的網路，因為 MBLink 的 UDP 埠固定）。
- 對外介面：**只有 ROS 2 topic，沒有 service**。第 i 隻狗在 DDS domain `124 + i`，topic 名稱每隻都一樣；
  指令 `/mcu/command/manual_twist`（Twist）、`/command/setControlMode`（UInt32，例如 140），狀態 `/state/*`（`/state/heartbeat`…）；
  另外有 Ghost 的 MBLink（UDP，`scripts/mavgui.sh` 用）。介面套件在 `ros2/ghost_interfaces`（ghost_manager_interfaces、
  robot_control_msgs、draper_msgs），編好的在 `docker/gr_ros2_ws/`。
- 映像 `gr-sim:dev`（6.8 GB，`osrf/ros:jazzy-desktop` ＋ gz-harmonic ＋ mavgui 的 Python 3.10），要 NVIDIA GPU。

## 現況的問題（12/08）

| # | 問題 | 影響 |
|---|---|---|
| 1 | 放在我們 repo 的 `docker/gr_sim/`，它的 compose 把 `../..`（＝`CBBA_BT/docker/`）掛成容器的 `/root` | 容器以 root 把家目錄寫進我們的 repo：`docker/.bash_history`、`.bashrc`、`.cache`、`.config`、`.gz`、`.ros`、`.rviz2`、`.sdformat`、`logs/`、`gr_ros2_ws/`（root 擁有、未追蹤）。它的 README 預期放在獨立的 `~/docker_ws/gr_sim` |
| 2 | 單機、多機兩套同時開著：`gr-sim`＋`gr-physics`＋`gr-robot-0～2`（12/08 已經 8 天；CPU 0%，控制器沒在跑） | README 寫一次只跑一套：單機的 domain 124 和多機的 robot 0 一樣，topic 會混 |
| 3 | 和我們的環境沒有連接 | 我們 domain 42、mesh 網路、sim 容器的 Gazebo（yard）；它 domain 124～126、自己的網路、自己的物理世界。狗不會出現在我們的世界，Nav2 也開不動它 |
| 4 | 啟停、設定各一套 | 我們：`docker/.env`＋`gen_compose.py`＋`start.sh`／`stop.sh`＋itest；它：`compose.yaml`、`multi.sh`、`config/multi_robots.yaml`。狗的數量、出生點要設兩次 |

另外：`cbba-bt-jazzy:latest`（14.2 GB）是另一個映像，和 gr_sim 無關，沒查。

## 建議的整合（三步，由簡到難；都還沒做）

1. **整理位置與啟停（純管理）**
   - gr_sim 搬出我們的 repo，放到它預期的獨立資料夾（例如 `~/docker_ws/gr_sim`）；清掉 `docker/` 底下 root 擁有的那些檔案
     （刪之前先列清單給使用者確認）。
   - 統一入口：`docker/start.sh`／`stop.sh` 加選項（例如 `--dog gr`）一起開關 gr_sim 的多機模式；加 `status.sh` 列出兩邊的容器。
   - 統一設定：狗的數量、出生點只寫在我們的 `.env`／itest `config.json`（yard 的 DOCK_1～3），由腳本產生 gr_sim 的 `multi_robots.yaml`。
   - 平常只留一套，不用時關掉；不要單機、多機同時開。
2. **Nav2 開得動 gr_sim 的狗（轉接節點）**：取代 B 模式的運動學身體——訂 domain 42 的 `/<ns>/cmd_vel` → 發 domain 124+i 的
   `/mcu/command/manual_twist`；gr_sim 的狀態、里程計 → `/<ns>/odom`、TF `map → <ns>/base_link`。兩個 domain 用一個節點同時加入
   （或 `domain_bridge`）；網路上讓 sim 容器和 `gr-robot-<i>` 互通（接到同一個 docker 網路）。狗的 BT、Nav2、CBBA、itest 不用改，
   `--dog` 多一種身體。
3. **畫面與世界**：兩邊是不同的物理世界——先照現在把 gr_sim 狗的位置同步到我們 Gazebo 的替身方塊（fake_nav_body 的做法）；
   要狗真的在 yard 裡走（撞設備、上坡）要把 yard 給 gr_sim 的 Gazebo 後端用，最後再做。

要先確認：`/state/*` 有沒有里程計（位置、速度）；gr_sim 由 yuhsiKao 維護，搬位置、在它的資料夾產生設定要不要先知會；
私有的 GhostSDK 子模組在這台以外能不能取得。

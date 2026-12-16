# docs：跨套件的文件

給團隊看的文件：怎麼開模擬、目前進度、測試情境、對外的通知。各套件的技術細節在套件自己的 `doc/`
（CBBA 的協定、參數、狗端的測試在 `ros2_ws/src/cbba_core/doc/`，目錄見那裡的 `README.md`）。

| 文件 | 給誰 | 內容 | 狀態 |
|---|---|---|---|
| [`sim_launch_guide.md`](sim_launch_guide.md) | 自己、隊友 | **模擬測試的開啟方式**：基本分配、火情偵測、巡檢＋隨機插入、弱網、離線模擬、自動整合測試 | 有效 |
| [`report_20261213.md`](report_20261213.md) | 報告（老師、隊友） | **進度報告**：系統流程、里程碑 M0～M5、已完成的功能、12/11～13 測試結果、主要決定、限制、下一步 | 2026-12-13 |
| [`editor_integration_plan.md`](editor_integration_plan.md) | 羅凡（2-1c） | **積木編輯器怎麼接上**：編輯器要的功能、地面站的 HTTP 轉接節點、分階段、單台試跑的做法、要對的事 | 2026-12-13 草案 |
| [`sim_8f_plan.md`](sim_8f_plan.md) | 模擬環境 | **8F 室內情境**（1 台無人機＋3 隻狗）：來源、步驟、測試紀錄、狗的 Nav2 照伯宇（MPPI＋Smac）、限制、待辦 | 2026-12-14 |
| [`gazebo_video_style_plan.md`](gazebo_video_style_plan.md) | 影片 | **Gazebo 標籤影片的新樣式**（使用者的範例圖）：只畫偵測中的監視器、任務路徑、事件卡、流程列；要先定的事；狗 track 只跟 10 s 的觀察 | 2026-12-15 分析 |
| [`progress.md`](progress.md) | 自己、隊友、老師 | 週進度對照、缺失清單（第 1～3 週的格式） | **舊（停在 10/17）**，現況看 `report_20261213.md`、`cbba_validation_20261213.md` |
| [`cbba_comm_status_20261012.md`](cbba_comm_status_20261012.md) | 簡報、隊友 | **CBBA 機間通訊進度**：架構、協定版本 2、已完成功能、測試結果、量測數據、介面對齊、修掉的問題、還沒做的 | 2026-10-12 快照 |
| [`sim_scenario_plan.md`](sim_scenario_plan.md) | 自己 | 巡檢＋隨機插入、電池權重測試：當初的分析、使用者的決定、實作與第一次結果 | 已實作 |
| [`tdr_experiment_plan.md`](tdr_experiment_plan.md) | 自己 | TDR 參數實驗（w_E、預設 half_life）：情境 S1～S6、指標、入選順序、`cbba_sim tdr`、`tdr_report.py` | 11/16 跑完、w_E 定 25 |
| [`cbba_test_report_20261116.md`](cbba_test_report_20261116.md) | 自己 | 11/16 報告：CB-4 itest、失聯接手做法 A、TDR 參數實驗結果（w_E 50 → 25）、各測試指令的項目與指標、重跑方式 | 報告 |
| [`planner_task_definition_plan.md`](planner_task_definition_plan.md) | 自己 | 〈2-1〉第二節任務定義的關聯性：載具適合性（F1～F9）、航行限制（N1～N5）、前後順序與協同（P1～P8）的現況與補齊做法；初步規劃器（PL-1～5） | 規劃 |
| [`protocol_v2_notice.md`](protocol_v2_notice.md) | 狗端（伯宇）、規格作者 | 機間通訊協定版本 2 的變更通知（不相容於規格書） | 有效，還沒送給規格作者 |
| [`nav2_udp_drop_analysis.md`](nav2_udp_drop_analysis.md) | 狗端模擬 | **Nav2「等不到 controller_server 接單」的根本原因**：sim 容器的 discovery 爆量（程式開關時，容器內一則送 4 份）；排除的假設、分層 A/B 的結果、改法 | 2026-12-11 |
| [`cbba_validation_20261213.md`](cbba_validation_20261213.md) | CBBA | **CBBA 的範圍與驗證現況**：流程分工、CBBA 外／內各考慮什麼與測過沒、12/11～13 補測的結果（弱網、分區、斷網、搶占、故障能力）、決定、還沒測的 | 2026-12-13 |
| [`cbba_scope_single_vs_team.md`](cbba_scope_single_vs_team.md) | CBBA | **範圍分界**：CB-4 團隊協作（11/16）之前的定義與測試都是「一個任務一台 agent」；之前定的規則在團隊情境下的狀態、哪些測試是團隊流程、還沒在團隊情境下看過的 | 2026-12-16 |
| [`scenario_design_cbba_gaps.md`](scenario_design_cbba_gaps.md) | itest | 補測情境：搶占（m3_preempt）、協同出價（設計）、回報故障能力（m3_hw_fault）的設計與實作 | 2026-12-13 |
| [`sim_architecture_plan.md`](sim_architecture_plan.md) | 模擬環境 | **模擬架構調整**：sim 只當世界，狗的 Nav2＋身體搬到 dogK、相機橋接與 PX4 搬到 uavK；問題整理、目標架構、各部分要做的事、要決定的事 | 2026-12-11 |
| [`nav2_integration_plan.md`](nav2_integration_plan.md) | 自己、狗端（伯宇） | 模擬裡導入 Nav2：伯宇的 task_manager＋Nav2 取代假狗（dog 容器、Gazebo V60、座標、假雲台、itest） | 草案，還沒實作 |
| [`task_insertion_guide.md`](task_insertion_guide.md) | 自己 | **插入任務點的使用方法**：itest demo 的 `--interactive`（terminal 手動、隨機插入）、`--scenario`（情境檔）、手動 SITL 的腳本 | 2026-10-14 |
| [`cbba_cbf_formulas.html`](cbba_cbf_formulas.html) → `reports/cbba_cbf_formulas_20261019.pdf` | 自己、隊友、老師 | **CBBA 出價與 CBF 避碰公式**：符號、出價（耗能、可行、時空成本、電池加權、邊際分數、失敗成功率）、共識、CBF（名目速度、障礙函數、分攤、往右繞、推導量）、參數 | 2026-10-19；改 HTML 後用 Chrome 重新轉 PDF |
| [`failure_takeover_tests.md`](failure_takeover_tests.md) | 自己 | **任務失敗、平板接管、地面端的手動測試**：地面端（gcs，兩隻假狗）A1～A7、無人機端（itest demo）B1～B5，附結果紀錄表 | 2026-10-19 |
| [`gazebo_view_guide.md`](gazebo_view_guide.md) | 自己 | **Gazebo 視角調整**：錄影鏡頭（`gen_patrol_site.py`）和視窗鏡頭（`px4_sitl.sh`）、pose 怎麼算、從視窗讀出鏡頭位置、錄一段確認 | 2026-10-19 |
| [`cbf_nonlinear_report.html`](cbf_nonlinear_report.html) → `reports/cbf_nonlinear_control_20261025.pdf` | 自己、老師 | **無人機避碰（非線性控制觀點）**：系統模型、安全集合與 CBF、二階 CBF（剎車距離）、責任分配 ρ、CBF-QP、延遲餘量、路權＋VO 的監督式名目控制、參數、單元測試與 SITL 結果、限制；文獻依記憶整理，引用前要核對 | 2026-10-25；改 HTML 後用 Chrome 重新轉 PDF |
| [`event_pipeline_unification.md`](event_pipeline_unification.md) | 狗端（伯宇） | **事件流水線統一**：event_bridge → swarm_events；保留伯宇的 BT、相機 L1、底層、Nav2、警戒台；他要改的（A 接上、B 換版、C BT 協同、D 實機安全）、我們要先做的 R1～R8、要一起決定的 Q1～Q5 | 2026-11-23 提案 |
| [`uav_adapter_plan.md`](uav_adapter_plan.md) | 無人機端 | **uav_adapter 與 BT 改走 Action**（2-1b M1 第二步，做法 A）：第一步 adapter 的介面、動作、平台狀態、SITL 測法；第二步 BT 的改法、要決定的事、對 itest 的影響；第三步 patrol、track；**第 5 節 M3**（跟會動的目標、追蹤交接、監視器 → 無人機接手、UAV 缺席降級、狗看得到彼此、Nav2 監看、任務點太近） | 2026-12-08 |
| [`dog_nav2_b_mode.md`](dog_nav2_b_mode.md) | 狗端 | **狗的 B 模式**：真 Nav2（地圖、keepout、RPP）＋運動學身體，取代方塊的假 Nav2；`--dog nav2`；Nav2 啟動與監看 `nav2_up.sh`、狗看得到彼此、前方相機看人 | 2026-12-08 |
| [`gr_sim_integration.md`](gr_sim_integration.md) | 狗端 | **gr_sim（V60 真實步態模擬）**：是什麼、現況的問題（放在我們 repo、兩套同時開、和我們的環境沒連接）、建議的三步整合 | 2026-12-08 |
| [`dog_side_guide.md`](dog_side_guide.md) | 狗端（伯宇） | **狗端怎麼接上這一套**：四個接點、換版（協定 5、介面 2.16.0、BT 的 patch）、地面站與每隻狗的啟動、Nav2 禁區、警戒台要改的、驗收步驟、常見問題 | 2026-12-01 |
| [`l5_l6_plan.md`](l5_l6_plan.md) | 自己 | **事件流水線 L2～L6**的規劃、決定與實作細節；使用方法在 `ros2_ws/src/swarm_events/README.md` | 已實作 |
| [`reports/`](reports/) | 對外 | 某一天的進度快照（PDF），不再修改 | 快照 |
| [`archive/`](archive/) | 查歷史 | 已經做完或被取代的規劃 | 封存 |

封存的文件：

| 文件 | 為什麼封存 |
|---|---|
| `archive/generic_cbba_node_plan.md` | 通用 cbba_node 的規劃，2026-10-09 已實作 |
| `archive/week4_6_status.md` | 2026-10-10 的第 4～6 週差異，被 `progress.md` 取代 |
| `archive/cpf_20261014/` | 無人機避碰 CPF（人工位勢場）的原始碼、測試與當時的 uav_bt.yaml；2026-10-14 換成 CBF |

其他入口：專案總覽 `../README.md`、模擬環境 `../docker/README.md`、自動整合測試 `../docker/itest/README.md`。

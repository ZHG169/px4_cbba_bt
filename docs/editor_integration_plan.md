# 積木編輯器（羅凡，2-1c）怎麼接上：構想（2026-12-13，草案，還沒和羅凡對）

2-1b 的分工：積木編輯器（Node-RED）是羅凡的；它要用的 `/registry`、`/validate` 是我們的（REG-1、PLN-2），`/test_run` 原本列給伯宇（BT-3）。
格式草案早就寫在 `registry/api.md`（11/16），但**到現在都只有 ROS 2 服務或指令列工具，沒有 HTTP**，也還沒和羅凡對過。

## 1. 編輯器會需要什麼

| 用途 | 編輯器做的事 | 我們這邊已經有的 | 缺的 |
|---|---|---|---|
| A. 積木清單 | 列出能用的動作、參數（型別、範圍、預設）、物件類別、地點（區域、觀察點、設備、起降點）、能力、平台 | `registry/*.yaml`、`site-config/yard/`；Python／C++ 載入器 | HTTP 的 `GET /registry`（照 api.md 第 1 節） |
| B. 檢查 | 組好的任務先跑九層檢查，錯誤標在出錯的積木上（`path`） | `/gcs/validate`（ROS 服務，回 api.md 第 2 節的 JSON）、`validate_task_spec` 指令 | HTTP 的 `POST /validate` |
| C. 送出任務 | 值班用積木組一件事（例如「派兩隻狗到 TB3 前後看」）送出去，由 CBBA 決定誰做 | 閘道的 `inject_task`（每個角色一個）、event_manager 的事件與範本展開 | 「一份 TaskSpec → 一個事件 → 注入角色組」的入口；HTTP |
| D. 看狀態 | 這件事派給誰、做到哪、結果與照片 | `/gcs/incidents`、`/gcs/assignments`、`task_reports`、`incident_evidence`（ROS 話題） | HTTP 查詢或推送（SSE／WebSocket） |
| E. 單台試跑 | 把幾個步驟直接交給某一台跑，看每一步的回饋（調參數用，不經 CBBA） | 每台的 ExecuteStep Action（`/<ns>/execute_step`）、假的 adapter | 地面站摸不到機上的 DDS（機間只走 CBBA 的 UDP）→ 要另外設計，見第 4 節 |
| F. 存成範本 | 把組好的一套存成 `event_rules.yaml` 的範本，之後事件自動套用 | event_manager 讀 `rules_file` | 寫回檔案、版本、重新載入；要不要開放給編輯器 |

## 2. 建議的架構

```
Node-RED（羅凡的積木編輯器）
   │ HTTP＋JSON（api.md 已經定的傳輸）
   ▼
editor_bridge（新節點，地面站 cbba_gcs；Python：rclpy＋標準函式庫的 HTTP 伺服器，不加相依）
   ├─ GET  /registry            ← 讀 registry/*.yaml、site-config/<site>/（revision = git commit＋內容雜湊）
   ├─ POST /validate            → /gcs/validate（ROS 服務，原樣轉）
   ├─ POST /tasks               → event_manager：建一個「值班自訂」事件 → 九層檢查 → 核准（照 approval_policy）→ 注入角色組
   ├─ GET  /tasks/<id>、/events ← /gcs/incidents、/gcs/assignments、task_reports（輪詢或 SSE）
   └─ POST /test_run            → 見第 4 節
```

- **為什麼用 HTTP，不讓 Node-RED 直接接 ROS 2**：api.md 已經定 HTTP＋JSON；Node-RED 的 ROS 2 外掛要裝 rclnodejs、跟著 ROS 版本走，
  羅凡那邊的環境不一定有。轉接節點放在地面站，編輯器不用知道 ROS。
- **為什麼送出任務走 event_manager、不直接打閘道的 inject_task**：走事件才有狀態（派遣 → 到場 → 執行 → 結案）、核准、降級、
  回報與證據；直接 inject 只是一顆 CBBA 任務，編輯器得自己追。手動測試、腳本照舊可以直接 inject。
- 現有的格式不動：`/validate` 的請求與回應、TaskSpec（`registry/schema/task_spec.schema.json`）照 api.md。

## 3. 分階段

| 階段 | 內容 | 我們要做的 | 羅凡要做的 |
|---|---|---|---|
| P1 唯讀 | `GET /registry`、`POST /validate` | editor_bridge 的兩個端點；`curl` 的測試腳本 | 用 `/registry` 產生積木、呼叫 `/validate` 標錯 |
| P2 送出與狀態 | `POST /tasks`、`GET /tasks/<id>` | event_manager 加「值班自訂」事件（TaskSpec 直接當展開結果，不套範本）；狀態查詢 | 送出、顯示派給誰、進度、結果 |
| P3 單台試跑 | `/test_run` | 見第 4 節 | 試跑面板 |
| P4 範本 | 存成 `event_rules.yaml` 的範本 | 寫回、版本、event_manager 重新載入 | 範本管理 |

P1 不動任何現有程式，只加新節點，風險最低，建議先做。

## 4. 單台試跑（/test_run）要先決定的

地面站和載具之間只有 CBBA 的 UDP，地面站的 ROS 看不到機上的 `/<ns>/execute_step`。可以的做法：

| 做法 | 說明 | 缺點 |
|---|---|---|
| a. 經 CBBA「指定執行者」 | 注入一個只准某一台出價的任務（例如加一個 `assignee` 限制），照正式流程跑 | 要改 CBBA（新欄位、出價限制）；會佔用那台的任務 |
| b. 機上的 HTTP 端點 | 每台載具也跑一個小的轉接節點，編輯器直接打那台 | 每台都要開對外的埠；實機網路要通 |
| c. 只在模擬裡做 | 模擬時地面站和載具在同一台主機，可以開 DDS 直通 | 實機不能用 |

2-1b 的規定：機器人正在做 CBBA 任務時要拒絕試跑（避免和正式流程互搶）。這一項原本是伯宇的（BT-3），要三個人一起定。

## 5. 要和羅凡對的

1. 編輯器實際要的功能是第 1 節哪幾項？（A、B 一定要；C～F 看 2-1c 的範圍）
2. 傳輸：HTTP＋JSON 可以嗎？要不要推送（SSE、WebSocket），還是輪詢就好？
3. `/registry` 的內容夠不夠做積木：參數的型別、範圍、預設值、說明文字、地點清單（觀察點、設備、區域）
4. `/validate` 回應的 `path` 格式（`roles[1].steps[1].params.duration_s`）能不能對到他的積木
5. 送出的任務是「一件事」（可以多角色、多台）還是「一台的一串步驟」？前者走 P2，後者比較像 P3 的試跑
6. 編輯器在哪台機器上跑、怎麼連到地面站（埠、驗證）
7. Node-RED 也是實機無人機的控制介面（`/MAV1/api/*`）——那是另一件事（M4，uav_adapter 的後端），不要混在一起

## 6. 相關文件

- `registry/api.md`：`/registry`、`/validate`、`/test_run`、TaskSpec、ExecuteStep 的格式草案
- `registry/README.md`：註冊表各檔案的內容、怎麼新增動作、事件、偵測器
- `docs/l5_l6_plan.md`：event_manager（事件狀態機、範本展開、自動派遣）

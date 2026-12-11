# 註冊表的對外格式：`/registry`、`/validate`、`/test_run`、TaskSpec、ExecuteStep（2-1b M0，2026-11-16 草案；ExecuteStep 11/19 放進 swarm_interfaces）

2-1b 第九節的 M0（11/20）：「六份註冊表 schema v1.0 凍結；通用 Action 定義與 8 個失敗碼定版；`/registry`、`/validate`、
`/test_run` 格式與羅凡確認」。分工：`/registry`、`/validate` 是勝翔（REG-1、PLN-2），`/test_run`、Action 介面是伯宇（BT-3、REG-2）。
**這份是草案**：`/registry`、`/validate` 照這裡做；`/test_run`、ExecuteStep 是給伯宇的提案，對過才定。

- 傳輸：HTTP＋JSON（羅凡的 Node-RED 積木編輯器直接呼叫），由地面站（閘道那台）提供；之後需要時再加同內容的 ROS 2 service。
- 所有回應都帶 `schema_version`（註冊表的版本，目前 `"1.0"`）；版本不同的客戶端要拒絕。
- 錯誤：HTTP 4xx／5xx 時 body 是 `{"error": {"code": "...", "message": "..."}}`。

## 1. `GET /registry`

回傳整份註冊表＋場域設定（規劃器、檢查器、VLM 詞彙、積木編輯器的唯一來源）。內容就是 `registry/*.yaml` 與
`site-config/<site>/` 轉成 JSON，鍵名不改。

```json
{
  "schema_version": "1.0",
  "revision": "beb06c1+3f2a",
  "site": "yard",
  "tools":       [{"name": "rgb_camera", "bit": 4, "description": "可見光相機"}],
  "platforms":   [{"name": "uav", "code": 1, "cruise_speed": 0.5, "endurance_s": 900, "max_bundle": 2}],
  "fleet":       {"robots": [{"id": 1, "name": "uav1", "platform": "uav", "ns": "/uav1",
                              "capabilities": ["mobility_air", "rgb_camera"],
                              "limits": {"max_altitude_m": 10.0, "max_flight_s": 900, "landing_pads": ["PAD_1"]}}],
                  "gateways": [{"id": 200, "name": "gcs", "ns": "/gcs"}]},
  "actions":     {"conditions": [{"name": "at_location"}], "common_failure_codes": ["E_PRECONDITION"],
                  "actions": {"inspect": {"class": "plannable", "params": {"mode": {"type": "enum"}}}}},
  "objects":     {"classes": {"person": {"allowed_actions": ["inspect", "track", "speak"]}}},
  "event_types": {"detectors": {}, "event_types": {}},
  "location":    {"zones": {"type": "FeatureCollection", "features": []},
                  "devices": [{"id": "machine:TA1", "class": "machine", "x": -30.0, "y": 15.0, "z": 1.5}],
                  "pois": [], "docks": []},
  "vocabulary":  {"actions": ["go_to", "patrol", "inspect", "track", "speak", "wait", "return_to_dock", "alert_operator"],
                  "objects": ["person", "bag", "machine", "gauge", "door", "smoke_region", "puddle", "fire"],
                  "capabilities": ["mobility_ground", "mobility_air", "..."]}
}
```

- `revision`：註冊表內容的版本（git commit＋內容雜湊前 4 碼），客戶端用來判斷要不要重抓。
- `vocabulary`：給 VLM 提示詞與積木編輯器的詞彙，由註冊表自動產生：只列 `class: plannable` 而且 `status: open` 的動作
  （2-1b 第六節：「只列可規劃且已開放的動作」）；物件是類別名稱。
- 查詢參數：`?part=actions`（只回一部分，值是上面的鍵）、`?site=yard`。

## 2. `POST /validate`（PLN-2 九層檢查器）

輸入一份 TaskSpec（第 4 節），回傳每一層的結果。範本展開與 VLM 提案都要通過；積木編輯器組好任務也先呼叫這個。

請求：

```json
{
  "task_spec": { "...": "第 4 節" },
  "fleet_state": [{"id": 1, "available_capabilities": ["mobility_air", "rgb_camera"], "battery": 0.82, "airborne": false}],
  "options": {"layers": ["format", "vocabulary", "params", "preconditions", "zones", "fleet", "endurance", "risk", "scale"]}
}
```

- `fleet_state` 可省略：省略時用 `fleet.yaml` 宣告的能力、電量當滿電（「機隊可行性」「續航」兩層只能做靜態檢查）。
- `options.layers` 可省略（= 全部）。

回應：

```json
{
  "schema_version": "1.0",
  "ok": false,
  "requires_approval": false,
  "use_fallback": false,
  "layers": [
    {"layer": "format",        "ok": true},
    {"layer": "vocabulary",    "ok": true},
    {"layer": "params",        "ok": false},
    {"layer": "preconditions", "ok": true},
    {"layer": "zones",         "ok": true},
    {"layer": "fleet",         "ok": true},
    {"layer": "endurance",     "ok": true},
    {"layer": "risk",          "ok": true},
    {"layer": "scale",         "ok": true}
  ],
  "errors": [
    {"layer": "params", "code": "PARAM_OUT_OF_RANGE", "path": "roles[1].steps[1].params.duration_s",
     "message": "inspect 的 duration_s 是 90，範圍 2～60"}
  ],
  "warnings": [
    {"layer": "fleet", "code": "OPTIONAL_ROLE_NO_ROBOT", "path": "roles[0]",
     "message": "aerial_overwatch 目前沒有可用的無人機（optional，會略過）"}
  ]
}
```

| 層 | 檢查內容（2-1b 第六節） | 錯誤碼 |
|---|---|---|
| `format` | 符合 TaskSpec JSON Schema（`registry/schema/task_spec.schema.json`） | `SCHEMA` |
| `vocabulary` | action 在可規劃且已開放清單中；object 的類別在該 action 的 objects；location 存在（zone、poi、asset、dock、pose） | `UNKNOWN_ACTION`、`ACTION_NOT_OPEN`、`OBJECT_NOT_ALLOWED`、`UNKNOWN_LOCATION` |
| `params` | 型別與範圍；安全距離（standoff_m）不小於物件要求；UAV 高度不超過區域天花板與 `max_altitude_m` | `PARAM_TYPE`、`PARAM_OUT_OF_RANGE`、`PARAM_MISSING`、`BELOW_SAFETY_DISTANCE`、`ABOVE_CEILING` |
| `preconditions` | 用各動作的 preconditions／effects 模擬整串步驟（例如 inspect 前要有 at_location）；UAV 的任務結束必須回到 landed | `PRECONDITION_UNMET`、`UAV_NOT_LANDED_AT_END` |
| `zones` | 狗不進禁入區；UAV 不進禁飛區、不從人員上方飛過；位置可達 | `NO_ENTRY_ZONE`、`NO_FLY_ZONE`、`OVERFLY_PERSON`、`UNREACHABLE` |
| `fleet` | 至少一台可用機器人具備每個角色的能力；非 optional 角色無人可用 → `use_fallback: true`（改用 fallback_template） | `ROLE_NO_ROBOT`（錯誤）、`OPTIONAL_ROLE_NO_ROBOT`（警告） |
| `endurance` | UAV 角色的預估飛行時間＋返航時間不超過剩餘飛行時間 | `ENDURANCE_EXCEEDED` |
| `risk` | 含 risk: high 的動作，或實作的 autonomy 未到 field_verified → `requires_approval: true`（警告，不是錯誤） | `HIGH_RISK`、`AUTONOMY_NOT_VERIFIED` |
| `scale` | 步驟數、角色數不超過上限（暫定每角色 20 步、每組 8 個角色） | `TOO_MANY_STEPS`、`TOO_MANY_ROLES` |

- `ok` = 沒有錯誤（警告不影響）；`requires_approval`、`use_fallback` 給規劃器決定下一步。
- `path` 是 JSON Pointer 風格的點路徑，積木編輯器用來標在出錯的積木上。

### 2.1 實作（M2，2026-12-01：九層都做了）

| 怎麼呼叫 | 說明 |
|---|---|
| ROS 服務 `/gcs/validate`（`swarm_interfaces/srv/ValidateTaskSpec`，2.16.0） | swarm_events 的 event_manager 提供；`request` 是上面的請求 JSON，回 `ok`＋`response`（上面的回應 JSON）。Node-RED 經 ROS 2 節點呼叫；HTTP 包裝要不要做、怎麼做和羅凡對 |
| 指令 `ros2 run swarm_cbba validate_task_spec --registry <repo>/registry --site <repo>/site-config/yard [檔案]` | 不用起 ROS；沒給檔案讀 stdin；結束碼 0 通過、1 有錯、2 用法或註冊表錯誤。`--uav-must-land`：UAV 沒降落是錯誤 |
| 程式 | `swarm_cbba/task_spec_validator.hpp`（整組：format、vocabulary、fleet、endurance、risk、scale）＋`spec_validator.hpp`（每個角色的 steps：format、vocabulary、params、preconditions、zones） |

和上表的差異、補充：

- 請求可以直接是一份 TaskSpec（沒有 `task_spec` 外層）。請求本身不對（不是 JSON、`fleet_state` 的機號不在 fleet.yaml 又沒給 `platform`、
  不認得的層）→ `ok: false`、format 層的 `BAD_REQUEST`。`fleet_state` 有給就**只看給的**（沒列的載具 = 現在不能用）；
  沒給的欄位用 fleet.yaml（能力、滿電、在起點）。另外可以給 `position: {x, y}`（續航從那裡算）。
- `options.uav_must_land_at_end`（預設 false）：2-1b 規定 UAV 的任務要結束在 landed；模擬裡無人機做完接回例行巡邏、不降落，
  所以預設只警告 `UAV_NOT_LANDED_AT_END`，室內實機（M4）再打開。
- **形狀**：TaskSpec 照 `task_spec.schema.json`，但不認得的欄位只警告 `SCHEMA_UNKNOWN_KEY`（展開器 `plan_json` 多的 `event_id`、
  角色的 `spec`、`position`… 照收；角色的 steps 可以寫在 `role.steps` 或 `role.spec.steps`）。`coupling.precedence` 的角色要在
  roles → 否則 `BAD_COUPLING`。角色名稱重複是 `SCHEMA`。
- **詞彙**：多了 `UNKNOWN_PLATFORM`（角色的 platform）、`UNKNOWN_CAPABILITY`（required_capabilities）。平台實作還沒做（not_started）
  的動作**只警告** `PLATFORM_NOT_SUPPORTED`（和閘道同一個政策：能不能做由各台出價決定）。
- **前置條件鏈**：照 actions.yaml 的 `preconditions`、`effects`、**`clears`**（我們加的：做完之後不再成立的，例如 patrol、track 會離開
  原本的位置 → `at_location`）與平台實作的 `extra_*` 一步一步推。UAV 從 landed 開始，要 airborne 時 adapter 自動起飛（不算缺）；
  airborne／landed 互斥。平台不限（any）時每個有實作的平台各推一次：全部不行才是錯誤，部分不行只警告。
- **區域**：只看「要移動到的地方」：go_to 的 location、patrol 的 waypoints、area。inspect、track 的 location 是要看的目標（狗站在禁區外看
  高壓區裡的設備），不檢查。`OVERFLY_PERSON`、`UNREACHABLE` 還沒做（要人員位置、路徑規劃；可達性由 Nav2 判斷，CBBA 不估路徑）。
- **參數**的安全距離：inspect 的 `standoff_m`、track 的 `distance_m` 和物件的 `safety_distance_m`（設備用 devices.csv）比；
  沒寫、用預設值時只警告（例如 UAV 追人預設 2 m、person 要 3 m）。高度：`altitude_m` 和區域的 `ceiling_m`、機隊 UAV 的 `max_altitude_m` 比。
- **續航**：載具的起點是 `fleet_state.position`，沒有就用 fleet.yaml 的起降板、充電樁；需要 =（起點 → 角色位置 → 起降板）÷
  `cruise_speed` ＋ steps 的 `duration_s` 加總；可用 = `endurance_s` × 電量。角色位置：`observe_pose`、`position`、第一個有 location 的 step
  （區域用頂點平均）。optional 角色只警告。
- 範本展開器（`/gcs/expand_incident`、事件自動派遣）的每個角色也打開了前置條件鏈、區域、安全距離、天花板（錯誤 → `SPEC_INVALID`）；
  **閘道的 `inject_task` 照舊不做這幾層**（手動注入、測試腳本的單步 inspect 要照收）。

## 3. `POST /test_run`（BT-3，伯宇；提案）

讓積木編輯器把一組 steps 直接交給一台機器人試跑（不經 CBBA），看每一步的回饋與結果。

```json
POST /test_run
{"robot": "dog1", "mode": "sim", "steps": [{"action": "go_to", "location": "OBS_HV_B_FRONT"},
                                           {"action": "inspect", "object": "machine:TB3", "params": {"mode": "rgb"}}],
 "validate": true}
→ {"run_id": "tr_0007", "status": "accepted"}            # validate 失敗時 400，body 同 /validate 的回應

GET /test_run/tr_0007
→ {"run_id": "tr_0007", "robot": "dog1", "status": "running",   # accepted／running／succeeded／failed／canceled
   "current_step": 1,
   "steps": [{"step_id": 0, "action": "go_to", "status": "succeeded", "started": "...", "finished": "..."},
             {"step_id": 1, "action": "inspect", "status": "running", "progress": 0.4, "phase": "aiming"}],
   "failure_code": "", "findings": []}

POST /test_run/tr_0007/cancel → {"status": "canceling"}
```

- 機器人正在執行 CBBA 的任務時拒絕（409），避免和正式流程互搶（同 2-1b 的「手動接管」鎖）。
- `mode`：sim（Gazebo）／real。

## 4. TaskSpec（規劃器的輸出、`/validate` 的輸入）

2-1b 第六節：一組 TaskSpec（同一 `group_id`），每個角色有平台限制、需要的能力、steps、協同約束。閘道照角色拆成 CBBA 任務
（每個角色一個任務、同一個 group_id；`current_task.spec` 是那個角色的 `{"steps": [...]}`）。JSON Schema：
`registry/schema/task_spec.schema.json`。

```json
{
  "schema_version": "1.0",
  "group_id": "",
  "incident": {"event_id": "ev_0042", "event_type": "perimeter_intrusion", "revision": 1,
               "location": {"frame": "map", "floor": "1F", "x": -10.0, "y": 15.0, "z": 0.0, "radius_m": 3.0, "zone": "Z_HV_A"},
               "track_id": "trk_88"},
  "rule": "perimeter_intrusion",
  "priority": "P0",
  "expires_s": 600,
  "requires_approval": false,
  "roles": [
    {"role": "aerial_overwatch", "platform": "uav", "required_capabilities": ["mobility_air", "rgb_camera"], "optional": true,
     "steps": [{"action": "go_to", "location": {"zone": "Z_HV_A"}, "params": {"altitude_m": 3.0}},
               {"action": "track", "object": "person:trk_88", "params": {"distance_m": 2.0, "duration_s": 30}},
               {"action": "return_to_dock"}]},
    {"role": "front", "platform": "quadruped", "required_capabilities": ["mobility_ground", "rgb_camera", "speaker"],
     "steps": [{"action": "go_to", "location": {"poi": "OBS_HV_A_FRONT"}},
               {"action": "inspect", "object": "person", "params": {"mode": "rgb", "duration_s": 5}},
               {"action": "speak", "params": {"template": "intrusion_warning"}}]},
    {"role": "rear", "platform": "quadruped", "required_capabilities": ["mobility_ground", "rgb_camera"],
     "steps": [{"action": "go_to", "location": {"poi": "OBS_HV_A_REAR"}},
               {"action": "inspect", "object": "person"}]}
  ],
  "coupling": {"precedence": [["aerial_overwatch", "front"]], "sync_window_s": 15},
  "fallback_template": "single_dog_verify"
}
```

- `group_id`：空字串 = 閘道注入時產生（64 位元 task_id 同格式，見 `cbba_core/doc/cbba_m0_contract.md`）。
- `platform`：`any`（狗和 UAV 都可以競標）或 `platforms.yaml` 的 name。
- `location`（第五節的位置標準），五選一：`{"zone": id}`、`{"poi": id}`、`{"asset": "machine:TA1"}`、`{"dock": id}`、
  `{"frame": "map", "floor": "1F", "x": .., "y": .., "z": ..}`。範本裡的 `{incident.zone}`、`{incident.observe_front}` 由展開器代換成這些。
  閘道交給 CBBA 前會把 zone／poi／asset／dock 換成座標（CBBA 的任務位置），原本的參照留在 spec 裡給 BT。
- `object`：類別（`person`）或「類別:實例」（`machine:TB3`、`person:trk_88`）。
- `coupling.precedence`：`[[A, B], ...]` = A 先、B 後。2-1b 第八節：**執行端同步**（B 可以先出發，A 更新 incident 位置
  revision + 1 後 B 的目標自動更新；A 是 optional 時沒有也不阻塞）。原文範例寫成一維 `[aerial_overwatch, front]`，
  這裡統一成二維，兩種都收（一維當成一組）。

### 4.1 角色 TaskSpec（`current_task.spec`）的最上層（任務欄位補齊第一批，2026-11-17）

閘道把每個角色拆成一個 CBBA 任務時，把**識別、語意、空間**寫在那個角色的 spec 最上層（`cbba_core/task_meta.hpp`；
規劃器經 `InjectTask` 的欄位給，不要自己寫進 spec——寫了會被拒絕，`role`、`schema_version` 一樣的話例外）。
這些不進 TASK_ANNOUNCE（TaskCore 只放出價、可行性、協同要的）；規劃器的 spec 是空的時不產生（只留在閘道，`assignments` 看得到）。

```json
{"schema_version": "1.1", "incident_id": "ev_0042", "source": "VMS", "source_id": 4,
 "event_type": "perimeter_intrusion", "event_type_id": 1, "task_type": "confirm_intrusion", "task_type_id": 4,
 "role": "front", "role_id": 2, "description": "入侵：前方確認",
 "observe_pose": {"frame": "map", "floor_id": 1, "x": 12.0, "y": 0.0, "z": 0.0},
 "target_kind": "moving", "target": {"frame": "map", "floor_id": 1, "x": 17.0, "y": 0.0, "z": 0.0},
 "track_id": "trk_88", "uncertainty_m": 2.0, "standoff_m": 5.0,
 "steps": [{"action": "go_to"}, {"action": "inspect", "object": "person:trk_88"}]}
```

| 欄位 | 說明 |
|---|---|
| `schema_version` | 角色 spec 的版本；BT 看主版本（1），不認得的主版本不執行。1.0 = 只有 steps |
| `incident_id` | 事件識別（＝閘道的冪等鍵；閘道重開後同一個 (incident_id, role) 沿用原 task_id） |
| `source`／`source_id` | 固定列舉：0 UNKNOWN、1 ALARM、2 UAV、3 QUADRUPED、4 VMS、5 OPERATOR、6 SENSOR（只增不改） |
| `event_type`、`task_type`、`role`（＋`_id`） | 名稱給人看、編號給程式比（`event_types.yaml` 的 id、`task_types.yaml`）；執行照 steps，`bt_subtree` 不採用 |
| `observe_pose` | 這個角色真正要到的位置 ＝ TASK_ANNOUNCE 的 x、y、z（出價、TDR 都算到這裡）。`floor_id` 是 A 層的樓層編號 |
| `target_kind`、`target` | 事件本身：point（固定）、area（`uncertainty_m` 是半徑）、moving（要 `track_id`）；沒有另外的目標時不寫 |
| `standoff_m` | 觀察點至少離目標多遠（area 從邊緣算）；閘道注入時檢查，不夠就拒絕（觀察點由規劃器往外推，閘道不推） |

- **移動目標**：規劃器改版（revision + 1）只動了位置、觀察點位移 < `retarget_threshold_m`（3 m，全隊一樣）→ CBBA 換成新內容但
  **不重新評估**（得標者照舊，BT 收到新的 revision 更新導航）；≥ 3 m 或同時改了別的欄位 → 照一般改版重新評估。
  規劃器改版時相對時間（deadline_sec 等）和上一版一樣 → 閘道沿用原本的絕對時刻（期限不會因改版往後推）。

### 4.2 執行規格與核准（任務欄位補齊第三批，2026-11-18）

角色 spec 最上層另外可以寫（規劃器給，閘道注入前檢查，`swarm_cbba/spec_validator.*`）：

```json
{"steps": [...],
 "success_criteria": [{"effect": "has_observation"}],
 "abort_conditions": [{"failure_code": "E_TARGET_LOST"}, {"battery_below_pct": 25}, {"elapsed_s": 300}, {"zone_entered": "Z_HV_A"}],
 "timeout_s": 300,
 "safety_notes": ["只在安全距離外觀察"]}
```

- `success_criteria`：結構化，每條 `{"effect": 名稱}`（`actions.yaml` 的 conditions），要有某一步的動作會產生它；BT 全部成立才回報成功
  （BT 端還沒做）。`abort_conditions`：每條剛好一個鍵（failure_code 8 個 E_* 之一、battery_below_pct 0～100、elapsed_s、zone_entered）。
- `timeout_s`：任務層級的逾時。**執行端的 cbba_node 會強制**：執行中（停在 gate、會合點的時間不算）超過就當成 BT 回報
  `E_TIMEOUT` 失敗（TRANSIENT、釋放、current_task 換掉）。
- `safety_notes`：只給人看；真正的限制要轉成區域（zone_policy_id）、standoff、能力、中止條件。
- 閘道（有 `registry_dir` 時）檢查 `/validate` 的 format、vocabulary、params，加上平台支援與 wait_for；錯誤碼同第 2 節，
  再加 `LOCATION_MISSING`、`OBJECT_MISSING`、`UNKNOWN_OBJECT`、`PARAM_UNKNOWN`（警告）、`PLATFORM_NOT_SUPPORTED`、`BAD_WAIT_FOR`、
  `BAD_CONDITION`、`BAD_TIMEOUT`。有錯就不注入（`InjectTask` 回拒絕原因），警告放在回應的 `warnings`。前置條件鏈、續航、機隊層還沒做。

**8 個可規劃動作的支援表**（`actions.yaml` 的 implementations；`not_started` 視為不支援，注入時 `PLATFORM_NOT_SUPPORTED`）：

| 動作 | quadruped | uav |
|---|---|---|
| go_to | sim_verified | in_development |
| patrol | not_started | not_started |
| inspect | sim_verified | in_development |
| track | not_started | not_started |
| speak | not_started | （沒有） |
| wait | not_started | in_development |
| return_to_dock | not_started | in_development |
| alert_operator | not_started（經閘道） | not_started（經閘道） |

**核准**（任務欄位補齊 12）：`InjectTask.requires_approval`、事件類型的 `requires_approval`、風險 high 的動作（閘道參數
`approval_policy`：none／risk〔預設〕／strict〔再加實作還沒 field_verified 的〕）→ 回 `waiting_approval`、`approval_id`，**不建 CBBA 任務**。
值班用 `/<ns>/approve_task`（`ApproveTask.srv`：單號，或 incident_id 整個事件一起；`operator_name` 必填）核准或拒絕；
狀態 PROPOSED → WAITING_APPROVAL → APPROVED → INJECTED／REJECTED（或等的時候過期 EXPIRED）發在 `/<ns>/approvals`
（`ApprovalState.msg`），稽核紀錄附加在 `<state_dir>/gateway_<id>_approvals.log`（tab 分隔：時刻、單號、狀態、事件、角色、revision、
操作者、任務、原因、備註）。等核准的時間從期限、release 扣掉；在等的單子閘道重開會遺失（規劃器重送即可，冪等）。

### 4.3 回報與證據（任務欄位補齊第四批，2026-11-18）

**回報要求**（角色 spec 的 `report_policy`，閘道注入前檢查）：

```json
"report_policy": {"stream": false, "snapshot_period_s": 5, "channels": ["gcs", "vms"], "required_findings": ["image"]}
```

- `stream`、`snapshot_period_s` 給 BT／adapter 控制相機（串流、定期截圖；BT 端還沒做）。`channels`：回寫頻道 gcs、vms、operator。
  `required_findings`：`objects.yaml` 的 findings 詞彙（image、detection、reading…）。
- 結果：BT 的 `task_result` 多了 `completed_steps`、`attachments`（URI，最多 8 個）、`final_position`。執行者的 cbba_node 把被接受的結果
  （成功、失敗都算）經 **TASK_REPORT**（協定版本 5 的種類 14，閘道回 TASK_REPORT_ACK 15）送閘道；**閘道斷線時暫存在執行者**，
  恢復後由舊到新補送（標 `buffered`）。閘道發 `/<ns>/task_reports`（`TaskReport.msg`：結果、findings、附件、最後位置、channels、
  `missing_findings`），附加在 `<state_dir>/gateway_<id>_reports.log`。VMS／GCS 的回寫照 channels 從這個話題接。

**證據**（`InjectTask` 的 evidence_uri、evidence_confidence、camera_ids、snapshot_uri、clip_uri、vlm_result_uri）：

- URI 規則：`evidence://<incident_id>/<種類>/<檔名>`（控制中心的證據庫；種類 snapshot、clip、vlm、findings），也收 https、http、s3、file；
  ≤ 512 B、不能有空白。保存期限、讀取權限、刪除由控制中心決定（不在 CBBA）。
- 角色 TaskSpec 只帶 `"evidence": {"uri", "confidence"}`；整筆（攝影機、截圖、影片、VLM 結果）留在閘道：`/<ns>/incident_evidence`
  （`IncidentEvidence.msg`，內容變了才發）、`<state_dir>/gateway_<id>_evidence.log`。GCS 從任務回查：`assignments` 的 incident_id → 證據。
- CBBA 封包只帶 incident 的參照（TaskSpec 裡的 URI 字串），證據多大都不影響 mesh；證據伺服器離線時任務照常執行（CBBA 不去讀它）。

## 5. ExecuteStep（REG-2 的通用 Action；2026-11-19 草案已放進 swarm_interfaces，**欄位還要和伯宇、羅凡對**）

使用者 11/15 定：**一個通用的 `ExecuteStep.action`**（狗和無人機共用；BT 的 `ExecuteSteps` 逐步呼叫 `/<ns>/execute_step`），
欄位照 2-1b 第二節的「通用介面」。11/19 先放進 `swarm_interfaces/action/ExecuteStep.action`（swarm_interfaces 2.8.0），
加一個假的 adapter 讓大家對欄位、測流程；和伯宇對好之後再定案（差異只在欄位，adapter 的邏輯不變）。

```
# Goal
uint64 task_id                 # CBBA 任務（64 位元 task_id）；0 = 不是 CBBA 任務（/test_run、手動測試）
uint16 revision                # 任務的 revision（同 task_id 新 revision 時，BT 重送這一步）
uint32 step_id                 # 第幾步（0 起，spec 的 steps 索引）
string action                  # actions.yaml 的名稱（系統動作 emergency_stop、emergency_land、report_state 也收）
string object                  # 類別或「類別:實例」（machine:TR-01、person:trk_88）；空 = 沒有
string location_json           # 第 4 節的 location（JSON）；空 = 沒有
string params_json             # 參數（JSON 物件，名稱照 actions.yaml）；空 = 全部用預設
builtin_interfaces/Time deadline   # 0 = 用 actions.yaml 的 timeout_s（0 的動作依距離、duration_s 估）
---
# Result
uint8 SUCCEEDED=0
uint8 FAILED=1
uint8 CANCELED=2
uint8 TIMEOUT=3
uint8 status
string failure_code            # 8 個 E_*；成功、取消時空字串；TIMEOUT 時 E_TIMEOUT
string failed_capability       # E_HW 時哪個能力壞了
string findings_json           # 結果（JSON 陣列）：截圖 URI、讀值、偵測結果；沒有時 "[]"
string detail                  # 說明（只記 log）——提案時沒有，11/19 加（和 TaskResult.detail 一樣）
string[] attachments           # 2.19.0（伯宇 11/23 加）：這一步存下的所有影像；失敗、被取消也要填；不拍照的 adapter 留空
---
# Feedback
string state                   # running、blocked
float32 progress               # 0～1
string phase                   # 子階段（takeoff、climbing、moving、aiming、capturing、tracking、waiting、landing…）
string platform_state          # 平台狀態機：UAV 的 LANDED、AIRBORNE、EMERGENCY；狗是 READY、EMERGENCY——11/19 加
geometry_msgs/PoseStamped pose # 目前位姿（map）
string attachment              # 2.19.0（伯宇 11/23 加）：每存一張影像送一次（取消時 BT 靠它收已拍的）；其他回饋留空
bool target_valid              # ↓ 2.17.0（2026-12-02，M3）：track 正在跟的目標（adapter 自己的感測看得到才有）
geometry_msgs/Point target     # map ENU
uint32 target_track_id         # adapter 自己的追蹤編號（機上偵測器的）；0 = 沒有
bool target_locked             # 已經跟上（到跟隨位置）
```

- track 的目標（2.17.0）：BT 的 `ExecuteStep` 看到 `target_locked` 回報里程碑 `target_locked`（一次），之後目標移動 ≥ 3 m（最短 1 s）
  送 `incident_update`（事件位置改版，後一棒的目標跟著換）。**狗、無人機的 adapter 都照這個填**；目標的來源是 adapter 自己的感測
  （無人機：機上相機的 `Detection`，見 `docs/uav_adapter_plan.md` 5.1）。
- 必須可取消（對應 BT 的 `halt()` 與搶占）。取消後 Result 的 status = CANCELED。執行中又收到新的 goal：舊的結束（CANCELED、
  detail「被新的 goal 取代」，ROS 的 goal 狀態是 ABORTED，因為沒有要求取消），做新的。
- 平台內部步驟（UAV 的 takeoff、set_altitude、land）由 adapter 依平台狀態機自動補，不出現在 steps 裡；進度回饋照常送（phase）。
- 內容不合法（和閘道注入前的 TaskSpec 檢查同一套，第 4.2 節的錯誤碼）→ FAILED、E_PRECONDITION，detail 寫錯誤碼。
- 失敗碼到 CBBA 的 reason：見 `cbba_core/failure_codes.hpp`（`task_result.failure_code`）。

### 5.1 假的 adapter（`swarm_cbba` 的 `fake_adapter`，2026-11-19）

不接真的載具，照 `actions.yaml` 檢查、用簡單的運動模型模擬：給對欄位、BT 的 ExecuteSteps 在沒有載具時測流程、uav_adapter 的參考行為。

```bash
ros2 run swarm_cbba fake_adapter --ros-args -r __ns:=/v60 -p platform:=quadruped \
  -p registry_dir:=$HOME/CBBA_BT/registry -p site_dir:=$HOME/CBBA_BT/site-config/yard
ros2 action send_goal --feedback /v60/execute_step swarm_interfaces/action/ExecuteStep \
  '{task_id: 1, action: go_to, location_json: "{\"poi\": \"OBS_HV_A_FRONT\"}"}'
ros2 param set /v60/fake_adapter faults "['inspect=E_HW:thermal_camera@0.3']"   # 故障注入：action=E_CODE[:capability][@進度]
```

| 項目 | 模擬 |
|---|---|
| go_to | 移到 location（zone 的中心、poi、asset 的觀察姿態、dock、座標），`standoff_m` 停在前面；UAV 用 `altitude_m` → 區域的 `cruise_altitude_m` → `cruise_altitude` |
| patrol | `waypoints` 或 `area`（區域的頂點），繞 `loops` 圈 |
| inspect、track、wait | 不移動：inspect 瞄準 1 s＋拍 `duration_s`（findings 一張截圖，帶 mode）；track 跟 `duration_s`；wait 等 `duration_s` |
| speak、alert_operator、report_state | 2 s、0.5 s、立即（findings 帶 template、severity、平台狀態） |
| return_to_dock | 移到 `dock`（沒給回起點）；UAV 降落 → LANDED |
| 平台狀態機 | UAV：LANDED 時需要在空中的動作先 takeoff（1.5 m）→ climbing → AIRBORNE；emergency_land → EMERGENCY → 降落 → LANDED。狗：READY；emergency_stop 之後 EMERGENCY，下一個 goal 恢復 |
| 逾時 | goal 的 deadline；沒有時 actions.yaml 的 timeout_s；0 的動作「估計時間 × 1.5 + 10 s」。`slowdown` < 1 讓實際速度變慢 |
| 能做的動作 | `supported_actions` 參數宣告（空 = 這個平台在 actions.yaml 有列實作的都模擬，not_started 的也算、附警告）；不在清單上 → UNSUPPORTED_ACTION。閘道對還沒實作的動作只警告，由各台的 supported_actions 決定能不能出價（`docs/execution_backend_plan.md`） |

測試：`swarm_cbba/test/test_fake_executor.cpp`（11 項）、`swarm_cbba/test/exec_step_iface.sh`（A1～A7：回饋、自動起飛與降落、
不合法的一步、取消、故障注入、逾時、新的 goal 取代舊的）。

## 6. 統一的 Event（事件狀態機的輸出，2-1b 第七節）

```json
{"schema_version": "1.0", "event_id": "ev_0042", "event_type": "perimeter_intrusion", "category": "template",
 "sources": [{"kind": "fixed_camera", "id": "CAM-07"}, {"kind": "robot_camera", "id": "uav1/down_cam"}],
 "location": {"frame": "map", "floor": "1F", "x": -10.0, "y": 15.0, "z": 0.0, "radius_m": 3.0, "zone": "Z_HV_A"},
 "confidence": 0.93, "evidence": ["file:///.../frame_0001.jpg"], "vlm_result": {"verdict": "intrusion", "reason": "..."},
 "vendor_raw": {}, "revision": 1}
```

- `Detection.msg` 的 `source` 是字串：寫成 `kind:id`（例如 `fixed_camera:CAM-07`、`robot_camera:uav1/down_cam`），
  事件流程拆成原文的 `{kind, id}`。

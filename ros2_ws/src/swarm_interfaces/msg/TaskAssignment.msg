# 一個任務的分配狀態（TaskAssignments 的一筆；2-1b M0 第 4a 步，2026-11-12）
uint8 NONE = 0                     # assign_state：沒有正式指派（或已撤銷）
uint8 PENDING = 1
uint8 RESERVED = 2
uint8 ACTIVE = 3

uint64 task_id
uint16 revision
uint64 group_id                    # 0 = 單獨任務
uint8 role_index
uint8 priority                     # P0～P3
uint16 winner_id                   # CBBA 目前的得標者；0 = 沒有
float32 winner_bid                 # 得標價（同級分數）
uint64 assign_version              # 正式指派：版本、執行者（0 = 沒有）、狀態
uint16 assignee_id
uint8 assign_state
bool spec_ready                    # 這個節點有收齊的 TaskSpec（或任務不需要）
# 任務語意（任務欄位補齊 02，2026-11-17）：只有閘道填（它記得注入的內容）；機器人發的是空的、0
string incident_id
uint8 source                       # InjectTask 的 SOURCE_*
string event_type
uint16 event_type_id
string task_type
uint16 task_type_id
string role
uint16 role_id
# 角色的執行進度（L5＋L6 C 批，2026-11-23 使用者決定：閘道統一發布）：閘道收到的 TASK_PROGRESS 合併後的最新一份。
# progress_assign_version／progress_revision 是這份進度屬於哪一次正式指派、哪一個任務 revision；使用的人（event_manager）
# 只算 progress_assign_version == assign_version、progress_revision == revision、assign_state 是 RESERVED／ACTIVE 的
# （換人、改版之後舊的進度不算）。機器人發的 assignments 也照樣填
uint64 progress_assign_version     # 0 = 還沒有進度
uint16 progress_revision
uint16 progress_executor           # 回報的執行者
uint8 phase                        # TaskProgress 的 PHASE_*
uint8 step_index                   # TaskProgress 的 STEP_UNKNOWN = 255
string[] milestones                # 有效的里程碑（cbba_node 依目前的指派版本、incident revision 判斷過；completed 不會出現：結束的任務不列）
# 最近一次正式指派的結束（2.15.0，2026-11-25，〈CBBA 指派、釋放與事件狀態確認設計〉）：cbba_node 收到的 TASK_RELEASE，
# 或沒收到、看到指派換掉才推定的（release_inferred）。released_assign_version 0 = 這個任務還沒有指派結束過。
# 事件狀態依原因決定要不要保留「已到場」：PREEMPTED、BATTERY_LOW、REVISION_CHANGED、TASK_CANCELLED、EXECUTION_FAILED 清掉；
# MANUAL_TAKEOVER、EMERGENCY_STOP 保留（用 agent_presence 的位置、新鮮度確認）；LOST_COMMUNICATION、UNKNOWN 短暫保留
uint8 RELEASE_UNKNOWN = 0
uint8 RELEASE_PREEMPTED = 1
uint8 RELEASE_MANUAL_TAKEOVER = 2
uint8 RELEASE_EMERGENCY_STOP = 3
uint8 RELEASE_LOST_COMMUNICATION = 4
uint8 RELEASE_BATTERY_LOW = 5
uint8 RELEASE_REVISION_CHANGED = 6
uint8 RELEASE_TASK_CANCELLED = 7
uint8 RELEASE_EXECUTION_FAILED = 8
uint16 released_executor           # 結束的是誰的指派
uint64 released_assign_version     # 結束的那一個版本
uint8 release_reason               # RELEASE_*
bool release_inferred              # true = 推定的（沒收到 TASK_RELEASE）
builtin_interfaces/Time release_stamp   # 發布者記下的時刻（它自己的時鐘）

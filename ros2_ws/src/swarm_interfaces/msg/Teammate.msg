# 同組（group_id）的一個角色（Teammates.roles；CB-4 第一批，2026-11-16）
uint64 task_id
uint8 role_index
bool optional

uint8 STATUS_OPEN = 0            # 還沒有正式指派
uint8 STATUS_ASSIGNED = 1        # 有正式指派（保留、執行中）
uint8 STATUS_DONE = 2
uint8 STATUS_SKIPPED = 3         # optional 被略過（TASK_CLOSE reason 4）
uint8 STATUS_CANCELLED = 4
uint8 STATUS_EXPIRED = 5
uint8 status

# 這個角色在等我（2026-12-02，M3 追蹤交接）：它的 A 層 precedence 有我的 role_index，或它 spec 某一步的 wait_for 指到我。
# 2-1b「前者確認後者已鎖定才釋放」的「後者」：track 跟到這些角色看到目標才結束（BT 的交接只看它們）
bool depends_on_me
uint16 holder                    # 正式指派的執行者；0 = 沒有
bool holder_lost                 # 執行者失聯（s 超過 lost_timeout 沒更新；CBBA 先鎖著，到失聯接手的時限才換人）。2.21.0
uint8 phase                      # TaskProgress 的 PHASE_*
uint8 step_index                 # 255 = 不知道
string[] milestones              # gate 用的里程碑（目前的指派版本、revision；完成 = 全部）
bool position_valid
geometry_msgs/Point position     # 執行者的位置（AGENT_STATE），map ENU
builtin_interfaces/Time updated  # 最後一次進度變化

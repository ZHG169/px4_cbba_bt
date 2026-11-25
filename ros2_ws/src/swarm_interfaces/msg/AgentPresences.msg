# 各載具的位置與新鮮度（/<ns>/agent_presence；2.15.0，2026-11-25）：閘道的 cbba_node 發（每 agent_presence_period 0.5 s），
# event_manager 用它確認「已到場」的載具還在現場（現場半徑、狀態新鮮度；〈CBBA 指派、釋放與事件狀態確認設計〉第 2 節）。
# 只有閘道發（participate: never）；閘道本身不列
builtin_interfaces/Time stamp
uint16 agent_id                    # 發布者的機號
AgentPresence[] agents

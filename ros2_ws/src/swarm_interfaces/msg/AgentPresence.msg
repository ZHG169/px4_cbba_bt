# 一台載具的位置與新鮮度（2.15.0，2026-11-25；AgentPresences 的一筆）：發布者從 AGENT_STATE 看到的
uint16 agent_id
bool participating                 # AGENT_STATE 的參與出價（robot_state 新鮮而且 mode AUTO）
geometry_msgs/Point position       # map ENU
float32 age_s                      # 上一則 AGENT_STATE 到發布時過了多久（發布者的時鐘）

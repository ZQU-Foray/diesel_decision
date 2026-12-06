# 原型 4 通道决策诊断输出；不直接替代底层电控或火控发射授权。
std_msgs/Header header
string skill
string effective_skill
string reason
# 恢复层原因与当前滑动窗口内的有效失败次数；skill 保留原始战术意图。
string dispatch_reason
uint32 skill_failures
string active_skill
string phase
string detail
# 4 通道正交意图：底盘模式、自瞄目标偏好、火控节流建议。
string chassis_mode
string aim_policy
string fire_policy
bool retreat_active
bool weakness_recovery_active
bool tunnel_bypass_active
uint32 patrol_index

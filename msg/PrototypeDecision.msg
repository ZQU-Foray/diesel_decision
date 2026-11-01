# 原型诊断，不是底盘或开火控制指令。
std_msgs/Header header
string skill
string effective_skill
string reason
# 恢复层原因与本会话累计失败次数；skill 保留原始战术意图。
string dispatch_reason
uint32 skill_failures
string active_skill
string phase
string detail
bool retreat_active
uint32 patrol_index

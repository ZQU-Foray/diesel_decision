# 本仓原型接口，正式跨仓契约待 foray_interfaces 对齐。
uint8 MATCH_PHASE_UNKNOWN=0
uint8 MATCH_PHASE_PREPARATION=1
uint8 MATCH_PHASE_RUNNING=2
uint8 MATCH_PHASE_ENDED=3
uint8 ROBOT_LIFE_UNKNOWN=0
uint8 ROBOT_LIFE_ALIVE=1
uint8 ROBOT_LIFE_DEAD=2
uint8 ROBOT_LIFE_WEAK=3
std_msgs/Header header
bool valid
uint8 match_phase
uint8 robot_life_state
float64 hp_ratio
int32 ammo
bool navigation_available
# 由上游提供的己方主控制区占领反馈；到达导航点不代表占领。
bool main_zone_captured
# 中央区持续观测独立于开局占领反馈；进度为赛规 V1.0.0 §3.3.4 的 0～5。
bool central_zone_valid
builtin_interfaces/Time central_zone_stamp
uint8 central_ally_progress
uint8 central_enemy_progress
bool central_ally_activating
bool central_enemy_activating
bool central_zone_controlled_by_ally
bool enemy_visible
bool enemy_confirmed
bool emergency_stop
# 目标位置单位为米，yaw 为弧度，目标具有独立 ROS 时间戳。
bool target_valid
builtin_interfaces/Time target_stamp
string target_frame
float64 target_x
float64 target_y
float64 target_yaw

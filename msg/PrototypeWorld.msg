# 本仓 2027 RMUL 3V3 原型输入消息；正式跨仓契约待 diesel_interfaces 冻结后替换。
uint8 MATCH_PHASE_UNKNOWN=0
uint8 MATCH_PHASE_PREPARATION=1
uint8 MATCH_PHASE_RUNNING=2
uint8 MATCH_PHASE_ENDED=3

uint8 ROBOT_LIFE_UNKNOWN=0
uint8 ROBOT_LIFE_ALIVE=1
uint8 ROBOT_LIFE_DEAD=2
uint8 ROBOT_LIFE_WEAK=3

# 2027 通信协议 0x0101 event_data_2（11 页）2-bit 激活与控制状态常量。
uint8 ZONE_ACTIVATION_NONE=0
uint8 ZONE_ACTIVATION_ALLY=1
uint8 ZONE_ACTIVATION_ENEMY=2
uint8 ZONE_ACTIVATION_BOTH=3

uint8 ZONE_CONTROL_NEUTRAL=0
uint8 ZONE_CONTROL_ALLY=1
uint8 ZONE_CONTROL_ENEMY=2

std_msgs/Header header
bool valid
uint8 match_phase
uint8 robot_life_state
float64 hp_ratio
int32 ammo
bool navigation_available

# 0x0201（10 Hz）：robot_id（7=红哨兵，107=蓝哨兵，0=未知）与供电状态。
uint8 robot_id
bool status_valid
builtin_interfaces/Time status_stamp
uint16 current_hp
uint16 max_hp
bool gimbal_power_on
bool chassis_power_on
bool shooter_power_on

# 0x0001（1 Hz）：当前比赛阶段剩余秒数（3V3 总时长 300 s）。
bool match_time_valid
builtin_interfaces/Time match_time_stamp
uint16 stage_remain_time_s

# 0x0003（3 Hz）：双方控制度（开局各 600）与全队总伤害差。
bool score_valid
builtin_interfaces/Time score_stamp
uint16 ally_control_degree
uint16 enemy_control_degree
int16 damage_difference

# 0x0202（10 Hz）：底盘缓冲能量（上限 60 J）与 17mm 热量（上限 260）。
bool power_heat_valid
builtin_interfaces/Time power_heat_stamp
uint16 buffer_energy_j
uint16 shooter_heat
uint16 shooter_heat_limit

# 0x0204（3 Hz）：增益状态（隧道 1.5x 冷却增益可在此观测）。
bool buff_valid
builtin_interfaces/Time buff_stamp
uint16 cooling_buff
uint8 recovery_buff
uint8 defence_buff

# 0x0209（3 Hz）：场地交互模块 RFID 卡检测状态。
bool rfid_valid
builtin_interfaces/Time rfid_stamp
bool rfid_ally_supply
bool rfid_central_zone
bool rfid_tunnel_buff

# 0x0206（事件）：受击装甲板与扣血信息。
bool hurt_valid
builtin_interfaces/Time hurt_stamp
uint8 hurt_armor_id
uint8 hurt_reason
uint16 hurt_sequence
uint16 hurt_damage_hp

# 由上游提供的己方主控制区占领反馈；到达导航点不代表占领。
bool main_zone_captured
# 0x0101（1 Hz）：中央区持续观测；2027 协议仅下发激活与控制状态，进度由本地估计。
bool central_zone_valid
builtin_interfaces/Time central_zone_stamp
uint8 central_zone_activation
uint8 central_zone_control
uint8 central_ally_progress
uint8 central_enemy_progress
bool central_ally_activating
bool central_enemy_activating
bool central_zone_controlled_by_ally

# 本机 map 坐标系位姿（对接 diesel_localization/LocalizationState）。
bool pose_valid
builtin_interfaces/Time pose_stamp
float64 pose_x
float64 pose_y
float64 pose_yaw

# 视觉/态势敌方目标（需已转换至 map 坐标系且带独立源时间戳）。
bool enemy_visible
bool enemy_confirmed
bool emergency_stop
bool target_valid
builtin_interfaces/Time target_stamp
string target_frame
float64 target_x
float64 target_y
float64 target_yaw
uint8 target_robot_id

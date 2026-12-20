#pragma once

#include "diesel/decision/navigation.hpp"
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace diesel::decision {

// 当前类型面向 2027 RMUL 3V3 哨兵决策重构（M1）；正式跨仓契约由
// diesel_interfaces 冻结后在边界适配。

enum class Skill : std::size_t {
    Hold,
    Patrol,
    Pursue,
    Retreat,
    OpeningCapture,
    DefendCentral,
    RecaptureCentral,
    RecoverWeakness,
    Count
};

/// 将技能枚举转为稳定诊断文本；未知枚举值返回 Invalid。
constexpr const char *skill_name(Skill skill)
{
    switch (skill) {
    case Skill::Hold:
        return "Hold";
    case Skill::Patrol:
        return "Patrol";
    case Skill::Pursue:
        return "Pursue";
    case Skill::Retreat:
        return "Retreat";
    case Skill::OpeningCapture:
        return "OpeningCapture";
    case Skill::DefendCentral:
        return "DefendCentral";
    case Skill::RecaptureCentral:
        return "RecaptureCentral";
    case Skill::RecoverWeakness:
        return "RecoverWeakness";
    case Skill::Count:
        return "Invalid";
    }
    return "Invalid";
}

/// 4 通道正交意图之一：底盘高层运动模式（交由 MCU 结合 100W/60J
/// 功率闭环执行）。
enum class ChassisMode : std::uint8_t {
    Stop = 0,          // 停止：未开赛、阵亡、急停或无导航输出。
    AlignStraight = 1, // 摆正车身禁陀螺：穿 820mm 隧道强制（外接圆 839mm）。
    FastMove = 2,      // 高速直线机动：无敌回补给区、长距赶路。
    SpinVariable = 3,  // 随机变速小陀螺：中央区对枪躲避 42mm 预测击打。
    EcoSave = 4        // 节能降功率：缓冲能量低于阈值时防 60J 耗尽断电 5s。
};

/// 将底盘模式转为稳定诊断文本。
constexpr const char *chassis_mode_name(ChassisMode mode)
{
    switch (mode) {
    case ChassisMode::Stop:
        return "Stop";
    case ChassisMode::AlignStraight:
        return "AlignStraight";
    case ChassisMode::FastMove:
        return "FastMove";
    case ChassisMode::SpinVariable:
        return "SpinVariable";
    case ChassisMode::EcoSave:
        return "EcoSave";
    }
    return "Unknown";
}

/// 4 通道正交意图之一：视觉/自瞄目标选择偏好。
enum class AimPolicy : std::uint8_t {
    None = 0,               // 未开赛、阵亡、急停或虚弱期间不请求锁定。
    Scan360 = 1,            // 全向巡航搜索。
    PreferZoneIntruder = 2, // 优先锁定正在激活或侵入中央控制区的敌车。
    PreferHeavy42mm = 3,    // 优先锁定 1 号重装机器人（单发 200 伤）。
    PreferNearest =
        4, // 常规交战默认：优先近距/易命中敌方目标（3V3 常规链路无敌方血量）。
    TurnToHurtArmor = 5 // 受击且未锁目标时，向受击装甲板方向快转反击。
};

/// 将自瞄策略转为稳定诊断文本。
constexpr const char *aim_policy_name(AimPolicy policy)
{
    switch (policy) {
    case AimPolicy::None:
        return "None";
    case AimPolicy::Scan360:
        return "Scan360";
    case AimPolicy::PreferZoneIntruder:
        return "PreferZoneIntruder";
    case AimPolicy::PreferHeavy42mm:
        return "PreferHeavy42mm";
    case AimPolicy::PreferNearest:
        return "PreferNearest";
    case AimPolicy::TurnToHurtArmor:
        return "TurnToHurtArmor";
    }
    return "Unknown";
}

/// 4 通道正交意图之一：火控节流建议（不单独构成发射授权）。
enum class FirePolicy : std::uint8_t {
    HoldFire = 0, // 停火建议：虚弱、禁射、零弹量或热量接近 260 锁枪红线。
    Conserve = 1, // 节流点射：控制 750 发全场允许发弹量（表 3-5 第 21 页）。
    BurstFull = 2 // 全力输出：持有隧道 1.5x 冷却增益或中央区争夺/残局。
};

/// 将火控节流建议转为稳定诊断文本。
constexpr const char *fire_policy_name(FirePolicy policy)
{
    switch (policy) {
    case FirePolicy::HoldFire:
        return "HoldFire";
    case FirePolicy::Conserve:
        return "Conserve";
    case FirePolicy::BurstFull:
        return "BurstFull";
    }
    return "Unknown";
}

/// 2027 通信协议附录二（79 页）：7 为红方哨兵，107 为蓝方哨兵。
enum class TeamSide : std::uint8_t { Unknown = 0, Red = 1, Blue = 2 };

/// 轴对齐矩形区域（场地坐标系，单位米）。
struct RectZone {
    double min_x = 0.0;
    double min_y = 0.0;
    double max_x = 0.0;
    double max_y = 0.0;

    bool valid() const
    {
        return std::isfinite(min_x) && std::isfinite(min_y) &&
               std::isfinite(max_x) && std::isfinite(max_y) && min_x <= max_x &&
               min_y <= max_y;
    }

    bool contains(double x, double y) const
    {
        return valid() && std::isfinite(x) && std::isfinite(y) && x >= min_x &&
               x <= max_x && y >= min_y && y <= max_y;
    }
};

// 内部原型比赛阶段；正式值由裁判系统 0x0001 映射，未知值必须安全降级。
enum class MatchPhase { Unknown, Preparation, Running, Ended };

// 存活、阵亡与虚弱状态（赛规 V1.0.0 §3.3.2.2 第 35 页）；禁止仅凭单帧血量猜测。
enum class RobotLifeState { Unknown, Alive, Dead, Weak };

/// 2027 通信协议 0x0101 event_data_2（11 页）：控制区 2-bit 激活状态。
enum class ZoneActivation : std::uint8_t {
    None = 0,
    Ally = 1,
    Enemy = 2,
    Both = 3
};

/// 2027 通信协议 0x0101 event_data_2（11 页）：控制区 2-bit 控制状态。
enum class ZoneControl : std::uint8_t { Neutral = 0, Ally = 1, Enemy = 2 };

/// 视觉目标装甲板颜色（0 = Unknown，严格 fail-closed，对齐
/// diesel_interfaces#21）。
enum class TargetArmorColor : std::uint8_t { Unknown = 0, Red = 1, Blue = 2 };

/// 视觉目标机器人兵种（0 = Unknown，覆盖 2027 RMUL 3V3 兵种，对齐
/// diesel_interfaces#21）。
enum class TargetRobotType : std::uint8_t {
    Unknown = 0,
    Sentry = 1,
    Infantry = 2,
    Heavy42mm = 3
};

/// 视觉目标跟踪状态（0 = Lost，仅 Tracking 允许推导为已确认敌方目标）。
enum class TargetTrackState : std::uint8_t {
    Lost = 0,
    Detecting = 1,
    Tracking = 2,
    TempLost = 3
};

constexpr const char *target_armor_color_name(TargetArmorColor color)
{
    switch (color) {
    case TargetArmorColor::Unknown:
        return "Unknown";
    case TargetArmorColor::Red:
        return "Red";
    case TargetArmorColor::Blue:
        return "Blue";
    }
    return "Unknown";
}

constexpr const char *target_robot_type_name(TargetRobotType type)
{
    switch (type) {
    case TargetRobotType::Unknown:
        return "Unknown";
    case TargetRobotType::Sentry:
        return "Sentry";
    case TargetRobotType::Infantry:
        return "Infantry";
    case TargetRobotType::Heavy42mm:
        return "Heavy42mm";
    }
    return "Unknown";
}

constexpr const char *target_track_state_name(TargetTrackState state)
{
    switch (state) {
    case TargetTrackState::Lost:
        return "Lost";
    case TargetTrackState::Detecting:
        return "Detecting";
    case TargetTrackState::Tracking:
        return "Tracking";
    case TargetTrackState::TempLost:
        return "TempLost";
    }
    return "Unknown";
}

struct CentralZoneObservation {
    bool valid = false;
    std::uint64_t timestamp_ms = 0; // 0x0101（1 Hz）换算至本机单调毫秒。
    // 2027 协议 0x0101 不直接下发 0～5 进度；以下两字段由 StateEstimator 按
    // 赛规 V1.0.0 §3.3.4.1（36 页）本地估计并由 control 硬校准。
    std::uint8_t ally_progress = 0;
    std::uint8_t enemy_progress = 0;
    bool ally_activating = false;
    bool enemy_activating = false;
    bool controlled_by_ally = false;
    // 2027 协议 0x0101 bit 24–27 原始语义。
    ZoneActivation activation = ZoneActivation::None;
    ZoneControl control = ZoneControl::Neutral;
};

/// 检查中央区观测字段本身是否存在非法枚举或越界进度（> 5）；
/// 区分“单通道 1 Hz 包丢包超时”与“数据损坏/时钟倒退”。
inline bool central_zone_fields_valid(const CentralZoneObservation &zone)
{
    const bool valid_activation = zone.activation == ZoneActivation::None ||
                                  zone.activation == ZoneActivation::Ally ||
                                  zone.activation == ZoneActivation::Enemy ||
                                  zone.activation == ZoneActivation::Both;
    const bool valid_control = zone.control == ZoneControl::Neutral ||
                               zone.control == ZoneControl::Ally ||
                               zone.control == ZoneControl::Enemy;
    return valid_activation && valid_control && zone.ally_progress <= 5 &&
           zone.enemy_progress <= 5;
}

/// 中央区观测存在字段越界、非法枚举或未来时间戳时判定损坏，必须 fail-closed。
inline bool central_zone_corrupted(const CentralZoneObservation &zone,
                                   std::uint64_t now_ms)
{
    return !central_zone_fields_valid(zone) ||
           (zone.valid && now_ms < zone.timestamp_ms);
}

/// 中央区观测必须独立新鲜；0x0101 原生频率为 1 Hz（协议表 1-5 第 5 页）。
inline bool central_zone_usable(const CentralZoneObservation &zone,
                                std::uint64_t now_ms, std::uint64_t max_age_ms)
{
    return zone.valid && !central_zone_corrupted(zone, now_ms) &&
           now_ms - zone.timestamp_ms <= max_age_ms;
}

/// 2027 裁判系统全局赛况观测（0x0001 1 Hz + 0x0003 3 Hz）。
struct MatchMetricsObservation {
    bool match_time_valid = false;
    std::uint64_t match_time_timestamp_ms = 0; // 0x0001（1 Hz）单调毫秒。
    // RMUL 3V3 单局比赛时长 5 分钟 = 300 s（赛规 §3 第 16 页）。
    std::uint16_t stage_remain_time_s = 300;

    bool score_valid = false;
    std::uint64_t score_timestamp_ms = 0; // 0x0003（3 Hz）单调毫秒。
    // 开局双方初始控制度均为 600（赛规 §3.3.4.2 第 37 页）。
    std::uint16_t ally_control_degree = 600;
    std::uint16_t enemy_control_degree = 600;
    // 己方全队总伤害与对方全队总伤害之差（协议表 1-8 第 9 页）。
    std::int16_t damage_difference = 0;
};

/// 2027 裁判系统本机硬件、功率热量、增益与 RFID 观测。
struct RobotHardwareObservation {
    // 0x0201（10 Hz，协议表 1-12 第 13–14 页）。
    std::uint8_t robot_id = 0; // 7=红哨兵，107=蓝哨兵，0=未知。
    TeamSide team_side = TeamSide::Unknown;
    bool status_valid = false;
    std::uint64_t status_timestamp_ms = 0;
    // 哨兵初始/上限血量 400（赛规表 3-5 第 20 页）。
    std::uint16_t current_hp = 0;
    std::uint16_t max_hp = 400;
    bool gimbal_power_on = true;
    bool chassis_power_on = true;
    bool shooter_power_on = true;

    // 0x0202（10 Hz，协议表 1-13 第 14 页）。
    bool power_heat_valid = false;
    std::uint64_t power_heat_timestamp_ms = 0;
    // 缓冲能量上限 60 J，耗尽底盘断电 5 s（赛规 §3.3.1.4 第 32 页）。
    std::uint16_t buffer_energy_j = 60;
    // 哨兵 17mm 热量上限 260，超 360 整局永锁（赛规表 3-5 & §3.3.1.3）。
    std::uint16_t shooter_heat = 0;
    std::uint16_t shooter_heat_limit = 260;

    // 0x0204（3 Hz，协议表 1-15 第 15 页）。
    bool buff_valid = false;
    std::uint64_t buff_timestamp_ms = 0;
    std::uint16_t cooling_buff = 0; // 隧道 1.5x 冷却增益可在此观测。
    std::uint8_t recovery_buff = 0;
    std::uint8_t defence_buff = 0;

    // 0x0209（3 Hz，协议表 1-19 第 17–19 页）。
    bool rfid_valid = false;
    std::uint64_t rfid_timestamp_ms = 0;
    bool rfid_ally_supply = false;  // bit 0：己方补给区（回血与解虚弱）。
    bool rfid_central_zone = false; // bit 13：中央控制区（仅 RMUL 适用）。
    bool rfid_tunnel_buff = false;  // bit 22–30 / rfid_status_2：隧道增益卡。
};

/// 2027 裁判系统受击事件（0x0206，协议表 1-16 第 15–16 页）。
struct HurtEvent {
    bool valid = false;
    std::uint64_t timestamp_ms = 0;
    std::uint8_t armor_id = 0; // 0–3 装甲模块 ID。
    std::uint8_t deduction_reason =
        0;                          // 0=弹丸，1=装甲离线，2=超电离线，5=撞击。
    std::uint16_t hit_sequence = 0; // 每发递增 1，用于去重。
    std::uint16_t damage_hp = 0;    // 结合血量变化估算的本次扣血量。
};

/// 由 StateEstimator 推导出的战场态势辅助量，供无状态/有状态策略共用。
struct DerivedTacticalInfo {
    double recent_dps = 0.0;       // 近 2 s 弹丸受击速率（HP/s）。
    bool heavy_hit_recent = false; // 近 3 s 内遭受 >=150 HP 单发 42mm 打击。
    bool under_fire = false;       // 近 2 s 内存在弹丸受击。
    std::uint8_t last_hurt_armor_id = 0;
    // 复活无敌总计 30 s（赛规 §3.3.2.2 第 35 页），记录剩余时长。
    std::uint64_t weakness_invincible_remain_ms = 0;
    bool in_tunnel_corridor = false;      // 处于隧道狭窄走廊内，必须禁小陀螺。
    bool has_tunnel_cooling_buff = false; // 0x0204 显示持有冷却增益。
    // 目标位于高台（z >= elevated_target_z_threshold_m
    // 或非有限），哨兵不上台禁追击。
    bool target_on_elevated_platform = false;
    // 已确认目标识别为 2027 RMUL 1 号重装 42mm（兼容 robot_id==1 与
    // Heavy42mm）。
    bool target_is_heavy_42mm = false;
};

struct WorldSnapshot {
    bool valid = false;
    std::uint64_t timestamp_ms = 0; // 10 Hz 主状态单调时钟时间戳（毫秒）。
    MatchPhase match_phase = MatchPhase::Unknown;
    RobotLifeState robot_life_state = RobotLifeState::Unknown;
    double hp_ratio = 0.0; // 剩余血量除以最大血量，取值范围为 [0, 1]。
    int ammo = 0;          // 0x0208 允许发弹量（赛规表 3-5 初始 750）。
    bool navigation_available = false;
    bool enemy_visible = false;
    bool enemy_confirmed = false; // 上游明确给出的敌我识别结果。
    bool emergency_stop = false;
    bool main_zone_captured = false; // 己方主控制区占领反馈；导航到达不能代替。
    CentralZoneObservation central_zone; // 持续控制状态与开局占领锁存独立。
    std::optional<NavigationGoal> target_goal;
    std::uint64_t target_timestamp_ms = 0; // 与本机 now_ms 同域的目标接收时间。
    std::uint8_t target_robot_id = 0;      // 1=重装，3=步兵，7=哨兵，0=未知。

    // 结构化视觉目标语义（对齐 diesel_interfaces#21 VisionTargetArray；
    // 默认 target_structured_valid=false，保持既有原型调用方 100% 向后兼容）。
    bool target_structured_valid = false;
    TargetArmorColor target_armor_color = TargetArmorColor::Unknown;
    TargetRobotType target_robot_type = TargetRobotType::Unknown;
    TargetTrackState target_track_state = TargetTrackState::Lost;
    // 目标在 map 坐标系中的高度 Z（米，默认地面 0.0 m；>= 0.35 m 视为高台）。
    double target_z_m = 0.0;
    // 目标在 map 坐标系中的水平速度（m/s，用于 DefendPointScorer 躲弹提前量）。
    double target_vx_mps = 0.0;
    double target_vy_mps = 0.0;
    // 视觉目标检测/跟踪置信度 [0.0, 1.0]。
    double target_confidence = 0.0;

    // 本机 map 坐标系位姿（由 diesel_localization 提供，pose_valid
    // 为唯一放行条件）。
    std::optional<NavigationGoal> robot_pose;
    std::uint64_t pose_timestamp_ms = 0;
    bool pose_valid = false;

    // 2027 真实裁判分通道观测与态势估计结果。
    MatchMetricsObservation metrics;
    RobotHardwareObservation hardware;
    HurtEvent last_hurt;
    DerivedTacticalInfo derived;
};

/// 通用单通道新鲜度检查（防止时钟倒退导致无符号下溢）。
inline bool channel_fresh(bool valid, std::uint64_t stamp_ms,
                          std::uint64_t now_ms, std::uint64_t max_age_ms)
{
    return valid && now_ms >= stamp_ms && now_ms - stamp_ms <= max_age_ms;
}

/// 检查本机定位位姿是否新鲜且全分量有限（防 NaN/Inf 绕过隧道/区域几何检查）。
inline bool pose_usable(const WorldSnapshot &world, std::uint64_t now_ms,
                        std::uint64_t max_age_ms)
{
    if (!channel_fresh(world.pose_valid && world.robot_pose.has_value(),
                       world.pose_timestamp_ms, now_ms, max_age_ms)) {
        return false;
    }
    const auto &pose = *world.robot_pose;
    return std::isfinite(pose.x) && std::isfinite(pose.y) &&
           std::isfinite(pose.yaw);
}

struct ActionMask {
    std::array<bool, static_cast<std::size_t>(Skill::Count)> allowed{};

    bool allows(Skill skill) const
    {
        const auto index = static_cast<std::size_t>(skill);
        return index < allowed.size() && allowed[index];
    }

    void set(Skill skill, bool value)
    {
        const auto index = static_cast<std::size_t>(skill);
        if (index < allowed.size()) {
            allowed[index] = value;
        }
    }
};

enum class DecisionReason {
    Selected,
    InvalidWorld,
    StaleWorld,
    EmergencyStop,
    MaskedAction,
    DefaultPatrol,
    ConfirmedEnemy,
    LowHp,
    NoPositiveScore,
    RecoveringHp,
    NavigationUnavailable,
    InvalidConfig,
    RecoveryCooldown,
    RecoveryExhausted,
    LifecycleUnknown,
    MatchNotRunning,
    RobotDead,
    RobotWeak,
    OpeningCapturePending,
    CentralZoneUnobserved,
    CentralZoneDefending,
    CentralZoneRecapture,
    RecoverWeakness,
    EndgameHoldCentral,
    HighThreatRetreat,
    ShortPursueActive,
    TunnelBypassed
};

/// 将原因转为稳定诊断文本；未知枚举值返回 Unknown。
constexpr const char *decision_reason_name(DecisionReason reason)
{
    switch (reason) {
    case DecisionReason::Selected:
        return "Selected";
    case DecisionReason::InvalidWorld:
        return "InvalidWorld";
    case DecisionReason::StaleWorld:
        return "StaleWorld";
    case DecisionReason::EmergencyStop:
        return "EmergencyStop";
    case DecisionReason::MaskedAction:
        return "MaskedAction";
    case DecisionReason::DefaultPatrol:
        return "DefaultPatrol";
    case DecisionReason::ConfirmedEnemy:
        return "ConfirmedEnemy";
    case DecisionReason::LowHp:
        return "LowHp";
    case DecisionReason::NoPositiveScore:
        return "NoPositiveScore";
    case DecisionReason::RecoveringHp:
        return "RecoveringHp";
    case DecisionReason::NavigationUnavailable:
        return "NavigationUnavailable";
    case DecisionReason::InvalidConfig:
        return "InvalidConfig";
    case DecisionReason::RecoveryCooldown:
        return "RecoveryCooldown";
    case DecisionReason::RecoveryExhausted:
        return "RecoveryExhausted";
    case DecisionReason::LifecycleUnknown:
        return "LifecycleUnknown";
    case DecisionReason::MatchNotRunning:
        return "MatchNotRunning";
    case DecisionReason::RobotDead:
        return "RobotDead";
    case DecisionReason::RobotWeak:
        return "RobotWeak";
    case DecisionReason::OpeningCapturePending:
        return "OpeningCapturePending";
    case DecisionReason::CentralZoneUnobserved:
        return "CentralZoneUnobserved";
    case DecisionReason::CentralZoneDefending:
        return "CentralZoneDefending";
    case DecisionReason::CentralZoneRecapture:
        return "CentralZoneRecapture";
    case DecisionReason::RecoverWeakness:
        return "RecoverWeakness";
    case DecisionReason::EndgameHoldCentral:
        return "EndgameHoldCentral";
    case DecisionReason::HighThreatRetreat:
        return "HighThreatRetreat";
    case DecisionReason::ShortPursueActive:
        return "ShortPursueActive";
    case DecisionReason::TunnelBypassed:
        return "TunnelBypassed";
    }
    return "Unknown";
}

/// 4 通道正交决策意图；后三通道默认 fail-closed 停机/停火。
struct Decision {
    Skill skill = Skill::Hold;
    DecisionReason reason = DecisionReason::Selected;
    ChassisMode chassis_mode = ChassisMode::Stop;
    AimPolicy aim_policy = AimPolicy::None;
    FirePolicy fire_policy = FirePolicy::HoldFire;
};

struct DecisionConfig {
    // 基础撤退与看门狗参数（后续随实车与回放标定调整）。
    double retreat_hp_ratio = 0.30; // 演示进入阈值 30% = 120 HP。
    // 10 Hz 裁判主通道（0x0201/0202/0208）超时；协议第 4 页常态延迟 130–200
    // ms。
    std::uint64_t max_snapshot_age_ms = 400;
    // 2027 通信协议表 1-5（5–6 页）分级看门狗默认值：
    // 1 Hz 通道（0x0001 / 0x0101）含 200 ms 网络延迟留余量。
    std::uint64_t max_event_age_ms = 2200;
    // 3 Hz 通道（0x0003 / 0x0204 / 0x0209）留余量。
    std::uint64_t max_medium_age_ms = 1000;
    // 10 Hz 通道（0x0201 / 0x0202 / 0x0208）留余量。
    std::uint64_t max_fast_age_ms = 400;
    // 定位与视觉目标新鲜度上限。
    std::uint64_t max_pose_age_ms = 250;

    int patrol_score = 10;
    int pursue_score = 50;
    int retreat_score = 100;
    // 用户拍板（2026-12-06）：补给区回血 25%/s（赛规 §3.3.2.1 第 35 页），
    // 为防范 42mm 单发 200 伤秒杀，默认回满（100%）再出山。
    double retreat_exit_hp_ratio = 1.0;
    bool opening_enabled = false; // 未配置赛场路线时保留通用原型行为。

    // RMUL 2027 3V3 场地与规则参数（来源：赛规 V1.0.0 与导航区域表）。
    double field_length_m = 12.0; // 赛规 §3.2.1（22 页）：战场长 12 m。
    double field_width_m = 8.0;   // 赛规 §3.2.1（22 页）：战场宽 8 m。
    NavigationGoal central_zone_center{"map", 6.0, 4.0, 0.0}; // 场地中心占位。
    double central_zone_radius_m = 1.2; // 中央区驻守半径，待场地实测标定。
    // 红方视角己方上隧道包围盒（来源
    // diesel_navigation/config/rmul_2027.regions.txt）。
    RectZone ally_tunnel_corridor{3.00, 7.05, 4.00, 7.87};
    // 红方视角对方补给禁区硬围栏（赛规 R45 第 59 页；来源
    // RMUL2027_3V3_V1.0.0.stp 红补给区 [0.0, 2.5] x [6.0, 8.0] 的 180°
    // 中心对称镜像）。
    RectZone enemy_supply_forbidden{9.50, 0.00, 12.00, 2.00};

    // 2027 3V3 战术调制与安全红线参数。
    std::uint16_t endgame_time_s = 15; // 300 s 残局最后 15 s 优先拼控区。
    double high_dps_retreat_threshold = 80.0;   // 近 2 s 受击 >=80 HP/s。
    double high_threat_retreat_hp_ratio = 0.55; // 遇 42mm/集火提前撤退线。
    double short_pursue_max_radius_m = 2.5;     // 短距前压最大离中央区半径。
    double short_pursue_min_hp_ratio = 0.50;    // 短距前压最低血量比例。
    int short_pursue_min_ammo = 50;             // 短距前压最低允许发弹量。
    std::uint64_t short_pursue_max_duration_ms = 5000; // 单次短距前压上限。
    // 缓冲能量上限 60 J，低于进入阈值切节能防断电 5 s，回升至退出阈值再释放
    // 滞回（赛规 §3.3.1.4 第 32 页；收窄滞回带避免受压时过久关闭小陀螺）。
    std::uint16_t buffer_energy_eco_j = 25;
    std::uint16_t buffer_energy_eco_exit_j = 32;
    // 热量上限 260，留 40 余量（220 软停火）防锁枪与 360 永锁（§3.3.1.3）。
    std::uint16_t heat_soft_margin = 40;
    // 允许发弹量低于 200 切节流点射（初始 750，赛规表 3-5 第 21 页）。
    int conserve_ammo_threshold = 200;
    // 结构化视觉目标新鲜度上限（毫秒，与定位/视觉 250 ms 看门狗一致）。
    std::uint64_t max_target_age_ms = 250;
    // 高台目标高度阈值（米）：2027 RMUL 高地台阶高度高于 0.35
    // m，本队哨兵不上台，
    // >= 该高度目标禁止底盘 Pursue（云台 AimPolicy / FirePolicy 不受影响）。
    double elevated_target_z_threshold_m = 0.35;
    // 结构化视觉目标确认置信度下限 [0.0, 1.0]（对齐 diesel_interfaces#21）。
    double min_target_confidence = 0.50;
};

/// 统一判断目标是否属于 2027 RMUL 1 号重装 42mm 单位（协议附录二 1 号或
/// Heavy42mm）。
inline bool is_heavy_42mm_target(const WorldSnapshot &world)
{
    constexpr std::uint8_t kHeavyRobotId = 1;
    return world.target_robot_id == kHeavyRobotId ||
           world.target_robot_type == TargetRobotType::Heavy42mm ||
           world.derived.target_is_heavy_42mm;
}

/// 判断目标是否处于哨兵底盘无法攀爬的高台（非有限 z 同样 fail-closed
/// 拦截追击）。
inline bool is_target_elevated(const WorldSnapshot &world,
                               const DecisionConfig &config)
{
    if (world.derived.target_on_elevated_platform) {
        return true;
    }
    if (!std::isfinite(world.target_z_m)) {
        return true;
    }
    return world.target_z_m >= config.elevated_target_z_threshold_m;
}

/// 每台机器人单独持有，由同一调用线程维护；新会话可重新构造以重置。
struct DecisionState {
    bool retreat_active = false;
    bool opening_complete = false; // 占领确认与新鲜中央区控制同时成立才置位。
    bool weakness_recovery_active = false; // 虚弱刷卡解虚弱后持续回满血锁存。
    bool tunnel_bypass_active = false;     // 穿隧道连续受阻后降级绕外路标志。
    bool short_pursue_active = false;
    std::uint64_t short_pursue_started_ms = 0;
    bool eco_save_active =
        false; // 底盘缓冲能量滞回锁存（<25 J 进，>=32 J 出）。
};

} // 命名空间 diesel::decision

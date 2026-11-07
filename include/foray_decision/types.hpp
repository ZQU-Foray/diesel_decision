#pragma once

#include "foray_decision/navigation.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace foray_decision {

// 当前类型仅为内部原型；正式跨仓类型由 foray_interfaces 提供后再替换或适配。
enum class Skill : std::size_t {
    Hold,
    Patrol,
    Pursue,
    Resupply,
    Retreat,
    OpeningCapture,
    Count
};

// 内部原型比赛阶段；正式值由裁判系统适配器映射，未知值必须安全降级。
enum class MatchPhase {
    Unknown,
    Preparation,
    Running,
    Ended
};

// 存活与虚弱是裁判系统状态，不能根据血量自行推断。
enum class RobotLifeState {
    Unknown,
    Alive,
    Dead,
    Weak
};

struct WorldSnapshot {
    bool valid = false;
    std::uint64_t timestamp_ms = 0; // 单调时钟时间戳，单位毫秒。
    MatchPhase match_phase = MatchPhase::Unknown;
    RobotLifeState robot_life_state = RobotLifeState::Unknown;
    double hp_ratio = 0.0; // 剩余血量除以最大血量，取值范围为 [0, 1]。
    int ammo = 0;
    bool navigation_available = false;
    bool supply_available = false;
    bool enemy_visible = false;
    bool enemy_confirmed = false; // 上游明确给出的敌我识别结果。
    bool emergency_stop = false;
    bool supply_complete = false; // 上游明确确认补给完成，不能由到达位置推断。
    bool main_zone_captured = false; // 己方主控制区占领反馈；导航到达不能代替。
    std::optional<NavigationGoal> target_goal;
    std::uint64_t target_timestamp_ms = 0; // 与本机 now_ms 同域的目标接收时间。
};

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
    LowAmmo,
    EmptyAmmo,
    LowHp,
    NoPositiveScore,
    RecoveringHp,
    NavigationUnavailable,
    InvalidConfig,
    AwaitingSupply,
    RecoveryCooldown,
    RecoveryExhausted,
    LifecycleUnknown,
    MatchNotRunning,
    RobotDead,
    RobotWeak,
    OpeningCapturePending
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
    case DecisionReason::LowAmmo:
        return "LowAmmo";
    case DecisionReason::EmptyAmmo:
        return "EmptyAmmo";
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
    case DecisionReason::AwaitingSupply:
        return "AwaitingSupply";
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
    }
    return "Unknown";
}

struct Decision {
    Skill skill = Skill::Hold;
    DecisionReason reason = DecisionReason::Selected;
};

struct DecisionConfig {
    // 以下均为离线演示值，不代表比赛规则或实车标定结果。
    double retreat_hp_ratio = 0.30;
    int low_ammo_count = 5;
    std::uint64_t max_snapshot_age_ms = 250;
    int patrol_score = 10;
    int pursue_score = 50;
    int resupply_low_ammo_score = 40;
    int resupply_empty_score = 70;
    int retreat_score = 100;
    double retreat_exit_hp_ratio = 0.50; // 演示退出阈值，必须高于进入阈值。
    bool opening_enabled = false; // 未配置赛场路线时保留通用原型行为。
};

/// 每台机器人单独持有，由同一调用线程维护；新会话可重新构造以重置。
struct DecisionState {
    bool retreat_active = false;
    bool resupply_active = false; // 补给到达不算完成，保持至确认或补给不可用。
    bool opening_complete = false; // 只由占领反馈置位；新对局显式重置。
};

} // 命名空间 foray_decision

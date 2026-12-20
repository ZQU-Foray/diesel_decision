#include "diesel/decision/decision.hpp"

#include <cmath>

namespace diesel::decision {
namespace {

Decision safe_hold(DecisionReason reason)
{
    return Decision{Skill::Hold, reason, ChassisMode::Stop, AimPolicy::None,
                    FirePolicy::HoldFire};
}

bool valid_chassis_mode(ChassisMode mode)
{
    switch (mode) {
    case ChassisMode::Stop:
    case ChassisMode::FastMove:
    case ChassisMode::SpinVariable:
    case ChassisMode::AlignStraight:
    case ChassisMode::EcoSave:
        return true;
    }
    return false;
}

bool valid_aim_policy(AimPolicy policy)
{
    switch (policy) {
    case AimPolicy::None:
    case AimPolicy::Scan360:
    case AimPolicy::PreferZoneIntruder:
    case AimPolicy::PreferHeavy42mm:
    case AimPolicy::PreferNearest:
    case AimPolicy::TurnToHurtArmor:
        return true;
    }
    return false;
}

bool valid_fire_policy(FirePolicy policy)
{
    switch (policy) {
    case FirePolicy::HoldFire:
    case FirePolicy::Conserve:
    case FirePolicy::BurstFull:
        return true;
    }
    return false;
}

} // 匿名命名空间

Decision enforce_safety(const WorldSnapshot &world, const ActionMask &mask,
                        const Decision &candidate, std::uint64_t now_ms,
                        const DecisionConfig &config)
{
    return enforce_safety(world, DecisionState{}, mask, candidate, now_ms,
                          config);
}

Decision enforce_safety(const WorldSnapshot &world, const DecisionState &state,
                        const ActionMask &mask, const Decision &candidate,
                        std::uint64_t now_ms, const DecisionConfig &config)
{
    if (world.emergency_stop) {
        return safe_hold(DecisionReason::EmergencyStop);
    }
    if (!world.valid || !std::isfinite(world.hp_ratio) ||
        world.hp_ratio < 0.0 || world.hp_ratio > 1.0 || world.ammo < 0) {
        return safe_hold(DecisionReason::InvalidWorld);
    }
    if (now_ms < world.timestamp_ms ||
        now_ms - world.timestamp_ms > config.max_snapshot_age_ms) {
        return safe_hold(DecisionReason::StaleWorld);
    }
    const bool known_match_phase =
        world.match_phase == MatchPhase::Preparation ||
        world.match_phase == MatchPhase::Running ||
        world.match_phase == MatchPhase::Ended;
    const bool known_life_state =
        world.robot_life_state == RobotLifeState::Alive ||
        world.robot_life_state == RobotLifeState::Dead ||
        world.robot_life_state == RobotLifeState::Weak;
    if (!known_match_phase || !known_life_state) {
        return safe_hold(DecisionReason::LifecycleUnknown);
    }
    if (world.match_phase != MatchPhase::Running) {
        return safe_hold(DecisionReason::MatchNotRunning);
    }
    if (world.robot_life_state == RobotLifeState::Dead) {
        return safe_hold(DecisionReason::RobotDead);
    }

    // 赛规 §3.3.2.2（35 页）：虚弱状态仅允许 Hold 或前往己方补给区解虚弱，
    // 且严禁任何自瞄索敌或射击建议。
    if (world.robot_life_state == RobotLifeState::Weak) {
        if (candidate.skill == Skill::RecoverWeakness &&
            mask.allows(Skill::RecoverWeakness) && world.navigation_available) {
            Decision approved = candidate;
            approved.aim_policy = AimPolicy::None;
            approved.fire_policy = FirePolicy::HoldFire;
            if (world.derived.in_tunnel_corridor) {
                approved.chassis_mode = ChassisMode::AlignStraight;
            } else if (!valid_chassis_mode(approved.chassis_mode) ||
                       approved.chassis_mode == ChassisMode::Stop ||
                       approved.chassis_mode == ChassisMode::SpinVariable) {
                approved.chassis_mode = ChassisMode::FastMove;
            }
            if (!world.hardware.chassis_power_on) {
                approved.chassis_mode = ChassisMode::Stop;
            }
            return approved;
        }
        return safe_hold(DecisionReason::RobotWeak);
    }

    if (!mask.allows(candidate.skill)) {
        return safe_hold(DecisionReason::MaskedAction);
    }

    switch (candidate.skill) {
    case Skill::Hold:
        break;
    case Skill::Patrol:
    case Skill::Retreat:
    case Skill::OpeningCapture:
    case Skill::RecoverWeakness:
        if (!world.navigation_available) {
            return safe_hold(DecisionReason::MaskedAction);
        }
        break;
    case Skill::DefendCentral: {
        const bool zone_usable = central_zone_usable(world.central_zone, now_ms,
                                                     config.max_event_age_ms);
        const bool zone_corrupted =
            central_zone_corrupted(world.central_zone, now_ms);
        // 0x0101 损坏或导航不可用一律拦截；单通道丢包仅放行显式降级保圈
        // （CentralZoneUnobserved），仍拦截伪造正常防守意图。
        const bool valid_normal =
            zone_usable && world.central_zone.controlled_by_ally;
        const bool valid_degraded =
            !zone_usable && !zone_corrupted &&
            candidate.reason == DecisionReason::CentralZoneUnobserved;
        if (!world.navigation_available || (!valid_normal && !valid_degraded)) {
            return safe_hold(DecisionReason::MaskedAction);
        }
        break;
    }
    case Skill::RecaptureCentral:
        if (!world.navigation_available ||
            !central_zone_usable(world.central_zone, now_ms,
                                 config.max_event_age_ms) ||
            world.central_zone.controlled_by_ally) {
            return safe_hold(DecisionReason::MaskedAction);
        }
        break;
    case Skill::Pursue: {
        if (!world.navigation_available || !world.enemy_visible ||
            !world.enemy_confirmed || world.ammo <= 0 ||
            world.hp_ratio <= config.retreat_hp_ratio ||
            is_target_elevated(world, config)) {
            return safe_hold(DecisionReason::MaskedAction);
        }
        const bool pursue_expired = state.short_pursue_active &&
                                    (now_ms < state.short_pursue_started_ms ||
                                     now_ms - state.short_pursue_started_ms >=
                                         config.short_pursue_max_duration_ms);
        if (config.opening_enabled &&
            (world.hp_ratio <= config.short_pursue_min_hp_ratio ||
             world.ammo < config.short_pursue_min_ammo ||
             !central_zone_usable(world.central_zone, now_ms,
                                  config.max_event_age_ms) ||
             !world.central_zone.controlled_by_ally ||
             world.central_zone.enemy_activating || pursue_expired ||
             !short_pursue_target_safe(world, now_ms, config))) {
            return safe_hold(DecisionReason::MaskedAction);
        }
        break;
    }
    case Skill::Count:
        return safe_hold(DecisionReason::MaskedAction);
    }

    // 4 通道正交意图硬安全钳位（任何策略或未来 RL 均不可绕过）。
    Decision approved = candidate;
    if (!valid_chassis_mode(approved.chassis_mode)) {
        approved.chassis_mode = ChassisMode::Stop;
    }
    if (!valid_aim_policy(approved.aim_policy)) {
        approved.aim_policy = AimPolicy::None;
    }
    if (!valid_fire_policy(approved.fire_policy)) {
        approved.fire_policy = FirePolicy::HoldFire;
    }
    if (approved.skill == Skill::Hold || !world.hardware.chassis_power_on) {
        approved.chassis_mode = ChassisMode::Stop;
    } else {
        if (world.derived.in_tunnel_corridor) {
            approved.chassis_mode = ChassisMode::AlignStraight;
        }
        const bool power_fresh =
            channel_fresh(world.hardware.power_heat_valid,
                          world.hardware.power_heat_timestamp_ms, now_ms,
                          config.max_fast_age_ms);
        if (power_fresh &&
            (state.eco_save_active ||
             world.hardware.buffer_energy_j < config.buffer_energy_eco_j) &&
            approved.chassis_mode != ChassisMode::AlignStraight) {
            approved.chassis_mode = ChassisMode::EcoSave;
        }
    }

    // L5-c 火控目标性与热量/供电硬安全钳位：无已确认敌方目标、停机、无弹、
    // 发射机构断电或接近 260 热量软红线时强制 HoldFire，任何上游策略不可绕过。
    const bool heat_fresh = channel_fresh(
        world.hardware.power_heat_valid, world.hardware.power_heat_timestamp_ms,
        now_ms, config.max_fast_age_ms);
    if (approved.skill == Skill::Hold || !world.enemy_visible ||
        !world.enemy_confirmed || world.ammo <= 0 ||
        !world.hardware.shooter_power_on ||
        (heat_fresh && world.hardware.shooter_heat + config.heat_soft_margin >=
                           world.hardware.shooter_heat_limit)) {
        approved.fire_policy = FirePolicy::HoldFire;
    }

    return approved;
}

} // 命名空间 diesel::decision

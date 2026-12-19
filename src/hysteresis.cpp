#include "diesel/decision/decision.hpp"

#include <cmath>

namespace diesel::decision {
namespace {

constexpr double kFullHpEps = 1e-6;

bool valid_config(const DecisionConfig &config)
{
    return std::isfinite(config.retreat_hp_ratio) &&
           std::isfinite(config.retreat_exit_hp_ratio) &&
           config.retreat_hp_ratio >= 0.0 &&
           config.retreat_hp_ratio < config.retreat_exit_hp_ratio &&
           config.retreat_exit_hp_ratio <= 1.0 &&
           std::isfinite(config.field_length_m) &&
           config.field_length_m > 0.0 && std::isfinite(config.field_width_m) &&
           config.field_width_m > 0.0 &&
           std::isfinite(config.short_pursue_max_radius_m) &&
           config.short_pursue_max_radius_m > 0.0 &&
           std::isfinite(config.short_pursue_min_hp_ratio) &&
           config.short_pursue_min_hp_ratio >= 0.0 &&
           config.short_pursue_min_hp_ratio <= 1.0 &&
           std::isfinite(config.high_threat_retreat_hp_ratio) &&
           config.high_threat_retreat_hp_ratio >= 0.0 &&
           config.high_threat_retreat_hp_ratio <= 1.0 &&
           std::isfinite(config.high_dps_retreat_threshold) &&
           config.high_dps_retreat_threshold > 0.0 &&
           config.short_pursue_min_ammo >= 0 &&
           config.conserve_ammo_threshold >= 0 &&
           std::isfinite(config.central_zone_radius_m) &&
           config.central_zone_radius_m > 0.0 &&
           config.ally_tunnel_corridor.valid() &&
           config.enemy_supply_forbidden.valid() &&
           config.buffer_energy_eco_exit_j >= config.buffer_energy_eco_j &&
           config.max_target_age_ms > 0 &&
           std::isfinite(config.elevated_target_z_threshold_m) &&
           config.elevated_target_z_threshold_m > 0.0 &&
           std::isfinite(config.min_target_confidence) &&
           config.min_target_confidence >= 0.0 &&
           config.min_target_confidence <= 1.0;
}

} // 匿名命名空间

Decision run_decision(const WorldSnapshot &world, std::uint64_t now_ms,
                      DecisionState &state, const DecisionConfig &config)
{
    // 先检查基础异常与生命周期：坏数据或急停绝不污染跨周期锁存状态。
    const ActionMask raw_mask =
        compute_action_mask(world, state, now_ms, config);
    const Decision probe =
        enforce_safety(world, state, raw_mask,
                       {Skill::Hold, DecisionReason::Selected}, now_ms, config);

    if (probe.reason == DecisionReason::EmergencyStop ||
        probe.reason == DecisionReason::InvalidWorld ||
        probe.reason == DecisionReason::StaleWorld ||
        probe.reason == DecisionReason::LifecycleUnknown) {
        // 急停/坏数据/超时均会切断底盘输出并切 Stop，清掉短时缓冲能量节能锁存，
        // 避免恢复通信后残留误降功率；若恢复时缓冲仍 < 25
        // J，首帧会立即重入节能。 保留 retreat_active /
        // weakness_recovery_active 不被异常帧误解除。
        state.eco_save_active = false;
        return probe;
    }

    if (probe.reason == DecisionReason::MatchNotRunning) {
        state = DecisionState{};
        return probe;
    }

    if (probe.reason == DecisionReason::RobotDead) {
        state.retreat_active = false;
        state.weakness_recovery_active = false;
        state.short_pursue_active = false;
        state.eco_save_active = false;
        return probe;
    }

    if (!valid_config(config)) {
        return Decision{Skill::Hold, DecisionReason::InvalidConfig,
                        ChassisMode::Stop, AimPolicy::None,
                        FirePolicy::HoldFire};
    }

    // 赛规 §3.3.2.2：复活虚弱时清除上一生命期普通锁存，但锁存虚弱回满状态，
    // 使刷卡解虚弱后继续留在补给区回满血（100%）再重返战场。
    if (world.robot_life_state == RobotLifeState::Weak) {
        state.retreat_active = false;
        state.short_pursue_active = false;
        state.weakness_recovery_active = true;
    } else {
        if (state.weakness_recovery_active &&
            world.hp_ratio + kFullHpEps >= config.retreat_exit_hp_ratio) {
            state.weakness_recovery_active = false;
        }

        const bool high_threat =
            world.derived.heavy_hit_recent ||
            world.derived.recent_dps >= config.high_dps_retreat_threshold;
        if (!state.weakness_recovery_active) {
            if (world.hp_ratio <= config.retreat_hp_ratio ||
                (high_threat &&
                 world.hp_ratio <= config.high_threat_retreat_hp_ratio)) {
                state.retreat_active = true;
            } else if (world.hp_ratio + kFullHpEps >=
                       config.retreat_exit_hp_ratio) {
                state.retreat_active = false;
            }
        }

        const bool zone_fresh = central_zone_usable(world.central_zone, now_ms,
                                                    config.max_event_age_ms);
        const bool rfid_fresh = channel_fresh(world.hardware.rfid_valid,
                                              world.hardware.rfid_timestamp_ms,
                                              now_ms, config.max_medium_age_ms);
        const bool capture_confirmed =
            world.main_zone_captured ||
            (rfid_fresh && world.hardware.rfid_central_zone);
        if (capture_confirmed && zone_fresh &&
            world.central_zone.controlled_by_ally) {
            state.opening_complete = true;
        }
    }

    // 底盘缓冲能量滞回更新（赛规 §3.3.1.4：上限 60 J，耗尽断电 5 s）。
    // 刚遭 42mm 重击且缓冲仍在硬底线以上时提前释放滞回，优先保小陀螺生存。
    const bool power_fresh = channel_fresh(
        world.hardware.power_heat_valid, world.hardware.power_heat_timestamp_ms,
        now_ms, config.max_fast_age_ms);
    if (power_fresh) {
        if (world.hardware.buffer_energy_j < config.buffer_energy_eco_j) {
            state.eco_save_active = true;
        } else if (world.hardware.buffer_energy_j >=
                       config.buffer_energy_eco_exit_j ||
                   world.derived.heavy_hit_recent) {
            state.eco_save_active = false;
        }
    } else {
        // 功率热量通道断流过期后清除陈旧节能锁存，恢复时以实时缓冲能量为准。
        state.eco_save_active = false;
    }

    // 统一经过 L5-b -> L5-a -> L5-c，不再绕开战术层。
    const ActionMask mask = compute_action_mask(world, state, now_ms, config);
    const Decision candidate = decide(world, state, mask, now_ms, config);
    const Decision approved =
        enforce_safety(world, state, mask, candidate, now_ms, config);

    if (approved.skill == Skill::Pursue) {
        if (!state.short_pursue_active) {
            state.short_pursue_active = true;
            state.short_pursue_started_ms = now_ms;
        }
    } else {
        state.short_pursue_active = false;
    }

    return approved;
}

} // 命名空间 diesel::decision

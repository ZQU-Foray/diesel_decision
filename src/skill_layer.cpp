#include "diesel/decision/decision.hpp"
#include "diesel/decision/state_estimator.hpp"

#include <algorithm>
#include <cmath>

namespace diesel::decision {

bool short_pursue_target_safe(const WorldSnapshot &world, std::uint64_t now_ms,
                              const DecisionConfig &config)
{
    // 哨兵底盘不上台：高台或高度非有限目标一律禁止底盘追击（云台射击不受影响）。
    if (is_target_elevated(world, config)) {
        return false;
    }
    const std::uint64_t max_age_ms =
        std::min(config.max_pose_age_ms, config.max_target_age_ms);
    if (!world.target_goal ||
        !channel_fresh(true, world.target_timestamp_ms, now_ms, max_age_ms)) {
        return false;
    }
    const auto &goal = *world.target_goal;
    if (!std::isfinite(goal.x) || !std::isfinite(goal.y) ||
        !std::isfinite(goal.yaw)) {
        return false;
    }
    const NavigationGoal canonical =
        to_canonical_pose(goal, world.hardware.team_side, config.field_length_m,
                          config.field_width_m);
    // 赛规 R45（59 页）：严禁追击进入对方补给禁区。
    if (config.enemy_supply_forbidden.contains(canonical.x, canonical.y)) {
        return false;
    }
    const double dist_to_center =
        std::hypot(canonical.x - config.central_zone_center.x,
                   canonical.y - config.central_zone_center.y);
    return dist_to_center <= config.short_pursue_max_radius_m;
}

ActionMask compute_action_mask(const WorldSnapshot &world, std::uint64_t now_ms,
                               const DecisionConfig &config)
{
    ActionMask mask;
    mask.set(Skill::Hold, true);

    const bool basic_usable =
        world.valid && !world.emergency_stop && std::isfinite(world.hp_ratio) &&
        world.hp_ratio >= 0.0 && world.hp_ratio <= 1.0 && world.ammo >= 0 &&
        now_ms >= world.timestamp_ms &&
        now_ms - world.timestamp_ms <= config.max_snapshot_age_ms &&
        world.match_phase == MatchPhase::Running;
    if (!basic_usable) {
        return mask;
    }

    if (world.robot_life_state == RobotLifeState::Weak) {
        mask.set(Skill::RecoverWeakness, world.navigation_available);
        return mask;
    }

    if (world.robot_life_state != RobotLifeState::Alive) {
        return mask;
    }

    // 无状态硬件/安全前置：与 Retreat 一致，放行导航可用的虚弱回满完成检查；
    // 是否继续执行由有状态 mask（weakness_recovery_active）与 L5-a 裁决。
    mask.set(Skill::RecoverWeakness, world.navigation_available);
    mask.set(Skill::Retreat, world.navigation_available);

    if (config.opening_enabled) {
        const bool zone_usable = central_zone_usable(world.central_zone, now_ms,
                                                     config.max_event_age_ms);
        const bool zone_corrupted =
            central_zone_corrupted(world.central_zone, now_ms);
        // 0x0101 仅单通道丢包/过期且未损坏时允许降级原地保圈，杜绝长断流变砖；
        // 但严禁盲目短距前压（Pursue）或伪造回占（RecaptureCentral）。
        const bool degraded_defend = !zone_usable && !zone_corrupted;
        mask.set(Skill::OpeningCapture, world.navigation_available);
        mask.set(Skill::DefendCentral,
                 world.navigation_available &&
                     ((zone_usable && world.central_zone.controlled_by_ally) ||
                      degraded_defend));
        mask.set(Skill::RecaptureCentral,
                 world.navigation_available && zone_usable &&
                     !world.central_zone.controlled_by_ally);
        const bool short_pursue_allowed =
            world.navigation_available && zone_usable &&
            world.central_zone.controlled_by_ally &&
            !world.central_zone.enemy_activating && world.enemy_visible &&
            world.enemy_confirmed &&
            world.hp_ratio > config.short_pursue_min_hp_ratio &&
            world.ammo >= config.short_pursue_min_ammo &&
            short_pursue_target_safe(world, now_ms, config);
        mask.set(Skill::Pursue, short_pursue_allowed);
        mask.set(Skill::Patrol, false);
        return mask;
    }

    mask.set(Skill::Patrol, world.navigation_available);
    mask.set(Skill::Pursue, world.navigation_available && world.enemy_visible &&
                                world.enemy_confirmed && world.ammo > 0 &&
                                world.hp_ratio > config.retreat_hp_ratio &&
                                !is_target_elevated(world, config));
    return mask;
}

ActionMask compute_action_mask(const WorldSnapshot &world,
                               const DecisionState &state, std::uint64_t now_ms,
                               const DecisionConfig &config)
{
    ActionMask mask;
    mask.set(Skill::Hold, true);

    const bool basic_usable =
        world.valid && !world.emergency_stop && std::isfinite(world.hp_ratio) &&
        world.hp_ratio >= 0.0 && world.hp_ratio <= 1.0 && world.ammo >= 0 &&
        now_ms >= world.timestamp_ms &&
        now_ms - world.timestamp_ms <= config.max_snapshot_age_ms &&
        world.match_phase == MatchPhase::Running;
    if (!basic_usable) {
        return mask;
    }

    // 赛规 §3.3.2.2（35 页）：复活虚弱期间发射机构锁定、无法激活控制区，
    // 安全门仅放行前往己方补给区解虚弱的独立任务。
    if (world.robot_life_state == RobotLifeState::Weak) {
        mask.set(Skill::RecoverWeakness, world.navigation_available);
        return mask;
    }

    if (world.robot_life_state != RobotLifeState::Alive) {
        return mask;
    }

    mask.set(Skill::RecoverWeakness,
             state.weakness_recovery_active && world.navigation_available);
    mask.set(Skill::Retreat, world.navigation_available);

    if (config.opening_enabled) {
        // 0x0101 为 1 Hz 裁判包，须使用 max_event_age_ms（默认 2200 ms）。
        const bool zone_usable = central_zone_usable(world.central_zone, now_ms,
                                                     config.max_event_age_ms);
        const bool zone_corrupted =
            central_zone_corrupted(world.central_zone, now_ms);
        const bool degraded_defend = !zone_usable && !zone_corrupted;
        mask.set(Skill::OpeningCapture,
                 !state.opening_complete && world.navigation_available);
        mask.set(Skill::DefendCentral,
                 state.opening_complete && world.navigation_available &&
                     ((zone_usable && world.central_zone.controlled_by_ally) ||
                      degraded_defend));
        mask.set(Skill::RecaptureCentral,
                 state.opening_complete && world.navigation_available &&
                     zone_usable && !world.central_zone.controlled_by_ally);

        const bool pursue_within_time =
            !state.short_pursue_active ||
            (now_ms >= state.short_pursue_started_ms &&
             now_ms - state.short_pursue_started_ms <
                 config.short_pursue_max_duration_ms);
        const bool short_pursue_allowed =
            state.opening_complete && world.navigation_available &&
            zone_usable && world.central_zone.controlled_by_ally &&
            !world.central_zone.enemy_activating && world.enemy_visible &&
            world.enemy_confirmed &&
            world.hp_ratio > config.short_pursue_min_hp_ratio &&
            world.ammo >= config.short_pursue_min_ammo && pursue_within_time &&
            short_pursue_target_safe(world, now_ms, config);
        mask.set(Skill::Pursue, short_pursue_allowed);
        mask.set(Skill::Patrol, false);
        return mask;
    }

    mask.set(Skill::Patrol, world.navigation_available);
    mask.set(Skill::Pursue, world.navigation_available && world.enemy_visible &&
                                world.enemy_confirmed && world.ammo > 0 &&
                                world.hp_ratio > config.retreat_hp_ratio &&
                                !is_target_elevated(world, config));
    return mask;
}

} // 命名空间 diesel::decision

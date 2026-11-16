#include "foray_decision/decision.hpp"

#include <cmath>

namespace foray_decision {

Decision run_decision(const WorldSnapshot &world, std::uint64_t now_ms,
                      DecisionState &state, const DecisionConfig &config)
{
    const ActionMask mask = compute_action_mask(world, now_ms, config);
    // 复用安全门的状态检查；异常或急停期间不使用血量更新历史状态。
    const Decision checked = enforce_safety(
        world, mask, {Skill::Hold, DecisionReason::Selected}, now_ms, config);
    if (checked.reason != DecisionReason::Selected) {
        // 新对局、阵亡或复活虚弱都会终止上一生命阶段的行为锁定。
        if (checked.reason == DecisionReason::MatchNotRunning ||
            checked.reason == DecisionReason::RobotDead ||
            checked.reason == DecisionReason::RobotWeak) {
            state.retreat_active = false;
            if (checked.reason == DecisionReason::MatchNotRunning)
                state.opening_complete = false;
        }
        return checked;
    }

    if (!std::isfinite(config.retreat_hp_ratio) ||
        !std::isfinite(config.retreat_exit_hp_ratio) ||
        config.retreat_hp_ratio < 0.0 ||
        config.retreat_hp_ratio >= config.retreat_exit_hp_ratio ||
        config.retreat_exit_hp_ratio > 1.0) {
        return {Skill::Hold, DecisionReason::InvalidConfig};
    }

    if (world.hp_ratio <= config.retreat_hp_ratio) {
        state.retreat_active = true;
    } else if (world.hp_ratio >= config.retreat_exit_hp_ratio) {
        state.retreat_active = false;
    }

    if (world.main_zone_captured &&
        central_zone_usable(world.central_zone, now_ms,
                            config.max_snapshot_age_ms) &&
        world.central_zone.controlled_by_ally)
        state.opening_complete = true;

    if (!state.retreat_active) {
        if (config.opening_enabled && !state.opening_complete) {
            const Decision candidate =
                mask.allows(Skill::OpeningCapture)
                    ? Decision{Skill::OpeningCapture,
                               DecisionReason::OpeningCapturePending}
                    : Decision{Skill::Hold,
                               DecisionReason::NavigationUnavailable};
            return enforce_safety(world, mask, candidate, now_ms, config);
        }
        if (config.opening_enabled) {
            if (!central_zone_usable(world.central_zone, now_ms,
                                     config.max_snapshot_age_ms))
                return {Skill::Hold, DecisionReason::CentralZoneUnobserved};
            const Decision candidate =
                world.central_zone.controlled_by_ally
                    ? Decision{Skill::DefendCentral,
                               DecisionReason::CentralZoneDefending}
                    : Decision{Skill::RecaptureCentral,
                               DecisionReason::CentralZoneRecapture};
            return enforce_safety(world, mask, candidate, now_ms, config);
        }
        return run_decision(world, now_ms, config);
    }
    if (!mask.allows(Skill::Retreat)) {
        // 无法导航时先保持，恢复导航后仍需继续完成血量恢复。
        return {Skill::Hold, DecisionReason::NavigationUnavailable};
    }

    const Decision candidate{Skill::Retreat,
                             world.hp_ratio <= config.retreat_hp_ratio
                                 ? DecisionReason::LowHp
                                 : DecisionReason::RecoveringHp};
    // 撤退锁定期间不参与普通评分，但最终输出仍须经过安全门。
    return enforce_safety(world, mask, candidate, now_ms, config);
}

} // 命名空间 foray_decision

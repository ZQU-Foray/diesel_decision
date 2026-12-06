#include "foray_decision/decision.hpp"

#include <cmath>

namespace foray_decision {

Decision enforce_safety(const WorldSnapshot &world, const ActionMask &mask,
                        const Decision &candidate, std::uint64_t now_ms,
                        const DecisionConfig &config)
{
    if (world.emergency_stop) {
        return {Skill::Hold, DecisionReason::EmergencyStop};
    }
    if (!world.valid || !std::isfinite(world.hp_ratio) ||
        world.hp_ratio < 0.0 || world.hp_ratio > 1.0 || world.ammo < 0) {
        return {Skill::Hold, DecisionReason::InvalidWorld};
    }
    if (now_ms < world.timestamp_ms ||
        now_ms - world.timestamp_ms > config.max_snapshot_age_ms) {
        return {Skill::Hold, DecisionReason::StaleWorld};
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
        return {Skill::Hold, DecisionReason::LifecycleUnknown};
    }
    if (world.match_phase != MatchPhase::Running) {
        return {Skill::Hold, DecisionReason::MatchNotRunning};
    }
    if (world.robot_life_state == RobotLifeState::Dead) {
        return {Skill::Hold, DecisionReason::RobotDead};
    }
    if (world.robot_life_state == RobotLifeState::Weak) {
        return {Skill::Hold, DecisionReason::RobotWeak};
    }
    if (!mask.allows(candidate.skill)) {
        return {Skill::Hold, DecisionReason::MaskedAction};
    }
    switch (candidate.skill) {
    case Skill::Hold:
        break;
    case Skill::Patrol:
    case Skill::Retreat:
    case Skill::OpeningCapture:
    case Skill::RecoverWeakness:
        if (!world.navigation_available) {
            return {Skill::Hold, DecisionReason::MaskedAction};
        }
        break;
    case Skill::DefendCentral:
    case Skill::RecaptureCentral:
        if (!world.navigation_available ||
            !central_zone_usable(world.central_zone, now_ms,
                                 config.max_snapshot_age_ms) ||
            world.central_zone.controlled_by_ally !=
                (candidate.skill == Skill::DefendCentral))
            return {Skill::Hold, DecisionReason::MaskedAction};
        break;
    case Skill::Pursue:
        if (!world.navigation_available || !world.enemy_visible ||
            !world.enemy_confirmed || world.ammo <= 0 ||
            world.hp_ratio <= config.retreat_hp_ratio) {
            return {Skill::Hold, DecisionReason::MaskedAction};
        }
        break;
    case Skill::Count:
        return {Skill::Hold, DecisionReason::MaskedAction};
    }
    return candidate;
}

} // 命名空间 foray_decision

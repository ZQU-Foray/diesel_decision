#include "foray_decision/decision.hpp"

#include <cmath>

namespace foray_decision {

Decision enforce_safety(const WorldSnapshot &world,
                        const ActionMask &mask, const Decision &candidate,
                        std::uint64_t now_ms, const DecisionConfig &config)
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
    if (!mask.allows(candidate.skill)) {
        return {Skill::Hold, DecisionReason::MaskedAction};
    }
    switch (candidate.skill) {
        case Skill::Hold:
            break;
        case Skill::Patrol:
        case Skill::Retreat:
            if (!world.navigation_available) {
                return {Skill::Hold, DecisionReason::MaskedAction};
            }
            break;
        case Skill::Pursue:
            if (!world.navigation_available || !world.enemy_visible ||
                !world.enemy_confirmed || world.ammo <= 0 ||
                world.hp_ratio <= config.retreat_hp_ratio) {
                return {Skill::Hold, DecisionReason::MaskedAction};
            }
            break;
        case Skill::Resupply:
            if (!world.navigation_available || !world.supply_available) {
                return {Skill::Hold, DecisionReason::MaskedAction};
            }
            break;
        case Skill::Count:
            return {Skill::Hold, DecisionReason::MaskedAction};
    }
    return candidate;
}

}  // 命名空间 foray_decision

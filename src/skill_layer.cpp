#include "foray_decision/decision.hpp"

#include <cmath>

namespace foray_decision {

ActionMask compute_action_mask(const WorldSnapshot &world, std::uint64_t now_ms,
                               const DecisionConfig &config)
{
    ActionMask mask;
    mask.set(Skill::Hold, true);

    const bool usable =
        world.valid && !world.emergency_stop && std::isfinite(world.hp_ratio) &&
        world.hp_ratio >= 0.0 && world.hp_ratio <= 1.0 && world.ammo >= 0 &&
        now_ms >= world.timestamp_ms &&
        now_ms - world.timestamp_ms <= config.max_snapshot_age_ms &&
        world.match_phase == MatchPhase::Running &&
        world.robot_life_state == RobotLifeState::Alive;
    if (!usable) {
        return mask;
    }

    mask.set(Skill::Patrol, world.navigation_available);
    mask.set(Skill::Pursue, world.navigation_available && world.enemy_visible &&
                                world.enemy_confirmed && world.ammo > 0 &&
                                world.hp_ratio > config.retreat_hp_ratio);
    mask.set(Skill::Resupply,
             world.navigation_available && world.supply_available);
    mask.set(Skill::Retreat, world.navigation_available);
    mask.set(Skill::OpeningCapture, config.opening_enabled &&
                                        world.navigation_available &&
                                        !world.main_zone_captured);
    return mask;
}

} // 命名空间 foray_decision

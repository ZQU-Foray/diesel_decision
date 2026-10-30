#include "foray_decision/decision.hpp"

#include <array>

namespace foray_decision {

Decision decide(const WorldSnapshot &world, const ActionMask &mask)
{
    return decide(world, mask, DecisionConfig{});
}

Decision decide(const WorldSnapshot &world, const ActionMask &mask,
                const DecisionConfig &config)
{
    // P0 分数表达明确的优先级；获得回放数据并明确比赛目标后再调参。
    const std::array<Skill, 5> skills = {Skill::Hold, Skill::Patrol,
                                         Skill::Pursue, Skill::Resupply,
                                         Skill::Retreat};
    Skill best = Skill::Hold;
    int best_score = 0;
    DecisionReason best_reason = DecisionReason::NoPositiveScore;

    for (const Skill skill : skills) {
        if (!mask.allows(skill)) {
            continue;
        }

        int score = 0;
        DecisionReason reason = DecisionReason::NoPositiveScore;
        switch (skill) {
            case Skill::Hold:
                score = 0;
                break;
            case Skill::Patrol:
                score = config.patrol_score;
                reason = DecisionReason::DefaultPatrol;
                break;
            case Skill::Pursue:
                reason = DecisionReason::ConfirmedEnemy;
                score = world.enemy_visible && world.enemy_confirmed
                            ? config.pursue_score
                            : 0;
                break;
            case Skill::Resupply:
                reason = world.ammo == 0 ? DecisionReason::EmptyAmmo
                                         : DecisionReason::LowAmmo;
                score = world.ammo == 0
                            ? config.resupply_empty_score
                            : (world.ammo <= config.low_ammo_count
                                   ? config.resupply_low_ammo_score
                                   : 0);
                break;
            case Skill::Retreat:
                reason = DecisionReason::LowHp;
                score = world.hp_ratio <= config.retreat_hp_ratio
                            ? config.retreat_score
                            : 0;
                break;
            case Skill::Count:
                break;
        }

        if (score > best_score) {
            best = skill;
            best_score = score;
            best_reason = reason;
        }
    }

    return {best, best_reason};
}

}  // 命名空间 foray_decision

#include "foray_decision/decision.hpp"

#include <cstring>
#include <iostream>
#include <stdexcept>

using namespace foray_decision;

namespace {

void require(bool condition, const char *message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

WorldSnapshot normal_world()
{
    WorldSnapshot world;
    world.valid = true;
    world.timestamp_ms = 1000;
    world.match_phase = MatchPhase::Running;
    world.robot_life_state = RobotLifeState::Alive;
    world.hp_ratio = 1.0;
    world.ammo = 20;
    world.navigation_available = true;
    world.supply_available = true;
    return world;
}

void expect_decision(const WorldSnapshot &world, Skill skill,
                     DecisionReason reason,
                     const DecisionConfig &config = {});

void test_patrol()
{
    const auto world = normal_world();
    require(run_decision(world, 1000).skill == Skill::Patrol,
            "healthy robot with no target should patrol");
}

void test_pursue_needs_iff()
{
    auto world = normal_world();
    world.enemy_visible = true;
    require(run_decision(world, 1000).skill == Skill::Patrol,
            "visible but unconfirmed target must not be pursued");

    world.enemy_confirmed = true;
    require(run_decision(world, 1000).skill == Skill::Pursue,
            "confirmed enemy may be pursued");
}

void test_resupply_and_retreat()
{
    auto world = normal_world();
    world.ammo = 0;
    require(run_decision(world, 1000).skill == Skill::Resupply,
            "empty magazine should request resupply");

    world.hp_ratio = 0.2;
    require(run_decision(world, 1000).skill == Skill::Retreat,
            "low HP should take priority over resupply");
}

void test_fallbacks()
{
    auto world = normal_world();
    require(run_decision(world, 1300).reason == DecisionReason::StaleWorld,
            "stale data must be rejected");

    world.emergency_stop = true;
    require(run_decision(world, 1000).reason == DecisionReason::EmergencyStop,
            "emergency stop must dominate all skills");

    world = normal_world();
    world.hp_ratio = 1.5;
    require(run_decision(world, 1000).reason == DecisionReason::InvalidWorld,
            "out-of-range state must be rejected");
}

void test_gate_rejects_bypass()
{
    auto world = normal_world();
    const ActionMask mask = compute_action_mask(world, 1000);
    const Decision forced{Skill::Pursue, DecisionReason::Selected};
    const Decision result = enforce_safety(world, mask, forced, 1000);
    require(result.skill == Skill::Hold &&
                result.reason == DecisionReason::MaskedAction,
            "safety gate must reject a masked pursuit");

    ActionMask forged_mask;
    forged_mask.set(Skill::Hold, true);
    forged_mask.set(Skill::Pursue, true);
    const Decision forged_result =
        enforce_safety(world, forged_mask, forced, 1000);
    require(forged_result.skill == Skill::Hold &&
                forged_result.reason == DecisionReason::MaskedAction,
            "safety gate must reject unconfirmed target even with forged mask");
}

void test_lifecycle_permissions()
{
    auto world = normal_world();
    world.match_phase = MatchPhase::Unknown;
    expect_decision(world, Skill::Hold, DecisionReason::LifecycleUnknown);
    world.match_phase = static_cast<MatchPhase>(99);
    expect_decision(world, Skill::Hold, DecisionReason::LifecycleUnknown);

    world.match_phase = MatchPhase::Preparation;
    expect_decision(world, Skill::Hold, DecisionReason::MatchNotRunning);
    world.match_phase = MatchPhase::Ended;
    expect_decision(world, Skill::Hold, DecisionReason::MatchNotRunning);

    world.match_phase = MatchPhase::Running;
    world.robot_life_state = static_cast<RobotLifeState>(99);
    expect_decision(world, Skill::Hold, DecisionReason::LifecycleUnknown);
    world.robot_life_state = RobotLifeState::Dead;
    expect_decision(world, Skill::Hold, DecisionReason::RobotDead);
    world.robot_life_state = RobotLifeState::Weak;
    expect_decision(world, Skill::Hold, DecisionReason::RobotWeak);

    const auto weak_mask = compute_action_mask(world, 1000);
    require(weak_mask.allows(Skill::Hold) &&
                !weak_mask.allows(Skill::Patrol) &&
                !weak_mask.allows(Skill::Pursue) &&
                !weak_mask.allows(Skill::Resupply) &&
                !weak_mask.allows(Skill::Retreat),
            "weak robot must only allow Hold in the action mask");

    ActionMask forged_mask;
    forged_mask.set(Skill::Hold, true);
    forged_mask.set(Skill::Patrol, true);
    const auto forged = enforce_safety(
        world, forged_mask,
        {Skill::Patrol, DecisionReason::DefaultPatrol}, 1000);
    require(forged.skill == Skill::Hold &&
                forged.reason == DecisionReason::RobotWeak,
            "safety gate must reject skills while robot is weak");
}

void expect_decision(const WorldSnapshot &world, Skill skill,
                     DecisionReason reason, const DecisionConfig &config)
{
    const Decision result = run_decision(world, 1000, config);
    require(result.skill == skill && result.reason == reason,
            "selected skill and explanation must match the scenario");
}

void test_selection_reasons()
{
    auto world = normal_world();
    expect_decision(world, Skill::Patrol, DecisionReason::DefaultPatrol);
    world.enemy_visible = true;
    expect_decision(world, Skill::Patrol, DecisionReason::DefaultPatrol);
    world.enemy_confirmed = true;
    expect_decision(world, Skill::Pursue, DecisionReason::ConfirmedEnemy);

    const DecisionConfig config;
    world.ammo = config.low_ammo_count;
    // 默认评分下，追击优先于低弹药补给。
    expect_decision(world, Skill::Pursue, DecisionReason::ConfirmedEnemy);
    world.enemy_visible = false;
    expect_decision(world, Skill::Resupply, DecisionReason::LowAmmo);
    world.ammo = 0;
    expect_decision(world, Skill::Resupply, DecisionReason::EmptyAmmo);
    world.hp_ratio = config.retreat_hp_ratio;
    expect_decision(world, Skill::Retreat, DecisionReason::LowHp);
    world.navigation_available = false;
    expect_decision(world, Skill::Hold, DecisionReason::NoPositiveScore);
}

void test_reason_follows_winner()
{
    auto world = normal_world();
    world.enemy_visible = true;
    world.enemy_confirmed = true;
    world.ammo = 0;
    auto mask = compute_action_mask(world, 1000);
    // 禁止补给时，补给原因也不能混入最终结果。
    mask.set(Skill::Resupply, false);
    auto result = decide(world, mask);
    require(result.skill == Skill::Patrol &&
                result.reason == DecisionReason::DefaultPatrol,
            "masked skill must not contribute a reason");

    world.ammo = 20;
    DecisionConfig config;
    config.pursue_score = config.patrol_score;
    expect_decision(world, Skill::Patrol, DecisionReason::DefaultPatrol,
                    config);
    config.pursue_score = 0;
    config.patrol_score = 0;
    expect_decision(world, Skill::Hold, DecisionReason::NoPositiveScore,
                    config);

    config = DecisionConfig{};
    world.ammo = config.low_ammo_count;
    config.resupply_low_ammo_score = config.pursue_score + 1;
    expect_decision(world, Skill::Resupply, DecisionReason::LowAmmo, config);
}

void test_gate_reason_precedence()
{
    auto world = normal_world();
    const auto mask = compute_action_mask(world, 1000);
    const auto candidate = decide(world, mask);
    require(enforce_safety(world, mask, candidate, 1000).reason ==
                DecisionReason::DefaultPatrol,
            "gate must preserve an accepted tactical reason");
    require(enforce_safety(world, mask, candidate, 1300).reason ==
                DecisionReason::StaleWorld,
            "gate must replace tactical reason for stale data");
    world.valid = false;
    require(enforce_safety(world, mask, candidate, 1300).reason ==
                DecisionReason::InvalidWorld,
            "invalid state must take priority over stale data");
    world.emergency_stop = true;
    require(enforce_safety(world, mask, candidate, 1300).reason ==
                DecisionReason::EmergencyStop,
            "emergency must take priority over other rejection reasons");
}

void test_reason_names()
{
    const DecisionReason reasons[] = {DecisionReason::Selected,
                                      DecisionReason::InvalidWorld,
                                      DecisionReason::StaleWorld,
                                      DecisionReason::EmergencyStop,
                                      DecisionReason::MaskedAction,
                                      DecisionReason::DefaultPatrol,
                                      DecisionReason::ConfirmedEnemy,
                                      DecisionReason::LowAmmo,
                                      DecisionReason::EmptyAmmo,
                                      DecisionReason::LowHp,
                                      DecisionReason::NoPositiveScore,
                                      DecisionReason::RecoveringHp,
                                      DecisionReason::NavigationUnavailable,
                                      DecisionReason::InvalidConfig,
                                      DecisionReason::AwaitingSupply,
                                      DecisionReason::RecoveryCooldown,
                                      DecisionReason::RecoveryExhausted,
                                      DecisionReason::LifecycleUnknown,
                                      DecisionReason::MatchNotRunning,
                                      DecisionReason::RobotDead,
                                      DecisionReason::RobotWeak};
    for (const auto reason : reasons) {
        require(std::strcmp(decision_reason_name(reason), "Unknown") != 0,
                "all declared reasons must have diagnostic text");
    }
    require(std::strcmp(decision_reason_name(static_cast<DecisionReason>(999)),
                        "Unknown") == 0,
            "unknown reason must have a diagnostic fallback");
}

} // 匿名命名空间

int main()
{
    try {
        test_patrol();
        test_pursue_needs_iff();
        test_resupply_and_retreat();
        test_fallbacks();
        test_gate_rejects_bypass();
        test_lifecycle_permissions();
        test_selection_reasons();
        test_reason_follows_winner();
        test_gate_reason_precedence();
        test_reason_names();
        std::cout << "foray_decision_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "foray_decision_test: FAIL: " << error.what() << '\n';
        return 1;
    }
}

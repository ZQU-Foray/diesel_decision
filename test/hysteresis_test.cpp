#include "foray_decision/decision.hpp"

#include <iostream>
#include <limits>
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
    world.enemy_visible = true;
    world.enemy_confirmed = true;
    return world;
}

void expect(const Decision &result, Skill skill, DecisionReason reason)
{
    require(result.skill == skill && result.reason == reason,
            "unexpected skill or reason in hysteresis scenario");
}

void test_threshold_sequence()
{
    auto world = normal_world();
    DecisionState state;
    // 同一机器人在多个周期共享同一个状态，目标一直存在以验证追击不会抢占。
    const double hp[] = {0.8, 0.30, 0.31, 0.29, 0.49, 0.50, 0.40};
    const Skill skills[] = {Skill::Pursue,  Skill::Retreat, Skill::Retreat,
                            Skill::Retreat, Skill::Retreat, Skill::Pursue,
                            Skill::Pursue};
    const DecisionReason reasons[] = {
        DecisionReason::ConfirmedEnemy, DecisionReason::LowHp,
        DecisionReason::RecoveringHp,   DecisionReason::LowHp,
        DecisionReason::RecoveringHp,   DecisionReason::ConfirmedEnemy,
        DecisionReason::ConfirmedEnemy};
    for (std::size_t i = 0; i < sizeof(hp) / sizeof(hp[0]); ++i) {
        world.hp_ratio = hp[i];
        world.timestamp_ms = 1000 + i;
        expect(run_decision(world, world.timestamp_ms, state), skills[i],
               reasons[i]);
    }
    require(!state.retreat_active, "exit threshold must release retreat");
    world.hp_ratio = 0.31;
    expect(run_decision(world, world.timestamp_ms), Skill::Pursue,
           DecisionReason::ConfirmedEnemy);
}

void test_interruptions_preserve_state()
{
    auto world = normal_world();
    DecisionState state;
    world.hp_ratio = 0.2;
    expect(run_decision(world, 1000, state), Skill::Retreat,
           DecisionReason::LowHp);

    // 即使坏数据声称血量恢复，也不能解除之前的撤退锁定。
    world.hp_ratio = 0.9;
    expect(run_decision(world, 1300, state), Skill::Hold,
           DecisionReason::StaleWorld);
    world.emergency_stop = true;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::EmergencyStop);
    world.emergency_stop = false;
    world.valid = false;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::InvalidWorld);
    require(state.retreat_active, "interruptions must preserve the latch");

    world.valid = true;
    world.hp_ratio = 0.4;
    world.navigation_available = false;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::NavigationUnavailable);
    require(state.retreat_active, "navigation loss must preserve the latch");
    world.navigation_available = true;
    expect(run_decision(world, 1000, state), Skill::Retreat,
           DecisionReason::RecoveringHp);
    world.hp_ratio = 0.5;
    expect(run_decision(world, 1000, state), Skill::Pursue,
           DecisionReason::ConfirmedEnemy);
}

void test_bad_data_cannot_enter_retreat()
{
    auto world = normal_world();
    DecisionState state;
    world.hp_ratio = 0.1;
    expect(run_decision(world, 1300, state), Skill::Hold,
           DecisionReason::StaleWorld);
    require(!state.retreat_active, "stale low HP must not activate retreat");
    expect(run_decision(world, 999, state), Skill::Hold,
           DecisionReason::StaleWorld);
    world.hp_ratio = std::numeric_limits<double>::quiet_NaN();
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::InvalidWorld);
    require(!state.retreat_active, "invalid HP must not activate retreat");
}

void test_configuration_and_isolation()
{
    auto world = normal_world();
    DecisionState first;
    DecisionState second;
    DecisionConfig config;
    config.retreat_hp_ratio = 0.2;
    config.retreat_exit_hp_ratio = 0.6;
    world.hp_ratio = 0.2;
    expect(run_decision(world, 1000, first, config), Skill::Retreat,
           DecisionReason::LowHp);
    world.hp_ratio = 0.4;
    expect(run_decision(world, 1000, second, config), Skill::Pursue,
           DecisionReason::ConfirmedEnemy);
    expect(run_decision(world, 1000, first, config), Skill::Retreat,
           DecisionReason::RecoveringHp);

    config.retreat_exit_hp_ratio = config.retreat_hp_ratio;
    expect(run_decision(world, 1000, first, config), Skill::Hold,
           DecisionReason::InvalidConfig);
    require(first.retreat_active, "bad configuration must not reset state");
    const double bad_exits[] = {0.1, 1.1,
                                std::numeric_limits<double>::infinity(),
                                std::numeric_limits<double>::quiet_NaN()};
    for (double value : bad_exits) {
        config.retreat_exit_hp_ratio = value;
        expect(run_decision(world, 1000, first, config), Skill::Hold,
               DecisionReason::InvalidConfig);
    }
    config.retreat_exit_hp_ratio = 0.6;
    config.retreat_hp_ratio = -0.1;
    expect(run_decision(world, 1000, first, config), Skill::Hold,
           DecisionReason::InvalidConfig);
    config.retreat_hp_ratio = std::numeric_limits<double>::quiet_NaN();
    expect(run_decision(world, 1000, first, config), Skill::Hold,
           DecisionReason::InvalidConfig);
    first = DecisionState{};
    require(!first.retreat_active, "explicit reset must start a new session");
}

void test_retreat_beats_custom_scores()
{
    auto world = normal_world();
    DecisionState state;
    DecisionConfig config;
    // 调高追击与补给分数，撤退锁定仍然优先于普通评分。
    config.retreat_score = 0;
    config.pursue_score = 1000;
    config.resupply_empty_score = 2000;
    world.hp_ratio = 0.3;
    world.ammo = 0;
    world.navigation_available = false;
    expect(run_decision(world, 1000, state, config), Skill::Hold,
           DecisionReason::NavigationUnavailable);
    require(state.retreat_active, "low HP must latch even without navigation");
    world.hp_ratio = 0.4;
    world.navigation_available = true;
    expect(run_decision(world, 1000, state, config), Skill::Retreat,
           DecisionReason::RecoveringHp);
}

void test_lifecycle_resets_latches()
{
    auto world = normal_world();
    DecisionState state;
    world.hp_ratio = 0.2;
    expect(run_decision(world, 1000, state), Skill::Retreat,
           DecisionReason::LowHp);
    require(state.retreat_active, "low HP must activate retreat latch");

    world.robot_life_state = RobotLifeState::Dead;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::RobotDead);
    require(!state.retreat_active && !state.resupply_active,
            "death must clear behavior latches from the previous life");

    world.robot_life_state = RobotLifeState::Weak;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::RobotWeak);
    world.robot_life_state = RobotLifeState::Alive;
    world.hp_ratio = 0.8;
    expect(run_decision(world, 1000, state), Skill::Pursue,
           DecisionReason::ConfirmedEnemy);

    state.resupply_active = true;
    world.match_phase = MatchPhase::Ended;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::MatchNotRunning);
    require(!state.resupply_active,
            "leaving the running phase must clear behavior latches");
}

} // 匿名命名空间

int main()
{
    try {
        test_threshold_sequence();
        test_interruptions_preserve_state();
        test_bad_data_cannot_enter_retreat();
        test_configuration_and_isolation();
        test_retreat_beats_custom_scores();
        test_lifecycle_resets_latches();
        std::cout << "foray_hysteresis_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "foray_hysteresis_test: FAIL: " << error.what() << '\n';
        return 1;
    }
}

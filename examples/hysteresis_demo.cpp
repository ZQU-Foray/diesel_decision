#include "foray_decision/decision.hpp"

#include <iostream>

using namespace foray_decision;

int main()
{
    WorldSnapshot world;
    world.valid = true;
    world.match_phase = MatchPhase::Running;
    world.robot_life_state = RobotLifeState::Alive;
    world.ammo = 20;
    world.navigation_available = true;
    world.enemy_visible = true;
    world.enemy_confirmed = true;
    DecisionState state; // 在循环外创建，跨周期保存撤退锁定。
    std::uint64_t now_ms = 1000;
    // 演示输入覆盖进入、边界抖动、恢复与退出后的正常追击。
    for (double hp : {0.8, 0.30, 0.31, 0.29, 0.49, 0.50, 0.40}) {
        world.hp_ratio = hp;
        world.timestamp_ms = now_ms;
        const auto result = run_decision(world, now_ms, state);
        const char *skill = result.skill == Skill::Retreat  ? "Retreat"
                            : result.skill == Skill::Pursue ? "Pursue"
                                                            : "Hold";
        std::cout << "hp=" << hp << " -> " << skill
                  << " | reason=" << decision_reason_name(result.reason)
                  << " | retreat_active=" << state.retreat_active << '\n';
        now_ms += 100; // 演示决策周期为 100 毫秒，不代表实车配置。
    }
}

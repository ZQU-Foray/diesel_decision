#include "foray_decision/decision.hpp"

#include <iostream>

using namespace foray_decision;

namespace {

const char *skill_name(Skill skill)
{
    switch (skill) {
    case Skill::Hold:
        return "Hold";
    case Skill::Patrol:
        return "Patrol";
    case Skill::Pursue:
        return "Pursue";
    case Skill::Retreat:
        return "Retreat";
    case Skill::OpeningCapture:
        return "OpeningCapture";
    case Skill::DefendCentral:
        return "DefendCentral";
    case Skill::RecaptureCentral:
        return "RecaptureCentral";
    case Skill::Count:
        return "Invalid";
    }
    return "Invalid";
}

void show(const char *scene, const WorldSnapshot &world)
{
    constexpr std::uint64_t now_ms = 1000;
    const Decision decision = run_decision(world, now_ms);
    std::cout << scene << ": " << skill_name(decision.skill)
              << " | reason=" << decision_reason_name(decision.reason) << '\n';
}

} // 匿名命名空间

int main()
{
    WorldSnapshot world;
    world.valid = true;
    world.timestamp_ms = 1000;
    world.match_phase = MatchPhase::Running;
    world.robot_life_state = RobotLifeState::Alive;
    world.hp_ratio = 1.0;
    world.ammo = 20;
    world.navigation_available = true;

    show("No target", world);
    world.enemy_visible = true;
    show("Unconfirmed target", world);
    world.enemy_confirmed = true;
    show("Confirmed enemy", world);
    world.enemy_visible = false;
    world.enemy_confirmed = false;
    world.ammo = 3; // 低弹量仍需按其他任务选择，不触发补弹。
    show("Low ammo", world);
    world.ammo = 0;
    show("Empty ammo", world);
    world.hp_ratio = 0.2;
    show("Low HP", world);
    world.timestamp_ms = 0;
    show("Stale snapshot", world);
    world.timestamp_ms = 1000;
    world.emergency_stop = true;
    show("Emergency stop", world);
    world.emergency_stop = false;
    world.navigation_available = false;
    show("Navigation unavailable", world);
    world.navigation_available = true;
    world.match_phase = MatchPhase::Preparation;
    show("Match not running", world);
    world.match_phase = MatchPhase::Running;
    world.robot_life_state = RobotLifeState::Dead;
    show("Robot dead", world);
    world.robot_life_state = RobotLifeState::Weak;
    show("Robot weak", world);
}

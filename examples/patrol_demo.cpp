#include "diesel/decision/mock_navigation.hpp"
#include "diesel/decision/skill_executor.hpp"

#include <iostream>
#include <stdexcept>

using namespace diesel::decision;

int main(int argc, char **argv)
{
    if (argc != 2) {
        std::cerr
            << "Usage: diesel_patrol_demo /absolute/path/sentry_main.xml\n";
        return 1;
    }
    try {
        MockNavigation navigation;
        SkillExecutorConfig config;
        // 仅供离线演示的地图点，单位米和弧度，不能直接用于实车。
        config.patrol_points = {{"map", 1.0, 0.0, 0.0}, {"map", 2.0, 1.0, 0.0}};
        SkillExecutor executor(navigation, config, argv[1]);
        WorldSnapshot world;
        world.valid = true;
        world.match_phase = MatchPhase::Running;
        world.robot_life_state = RobotLifeState::Alive;
        world.hp_ratio = 1.0;
        world.ammo = 20;
        world.navigation_available = true;
        DecisionState state;
        // 使用模拟时间；无需等待真实时间，也不会启动任何机器人运动。
        for (std::uint64_t now = 0; now <= 800; now += 50) {
            world.timestamp_ms = now;
            if (now == 350) {
                world.hp_ratio = 0.2;
            }
            const auto intent = run_decision(world, now, state);
            const auto result = executor.tick(intent, world, now);
            std::cout << "t=" << now
                      << " reason=" << decision_reason_name(intent.reason)
                      << " execution=" << result.detail
                      << " point=" << result.patrol_index
                      << " goals=" << navigation.goals().size()
                      << " cancels=" << navigation.cancel_count() << '\n';
        }
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

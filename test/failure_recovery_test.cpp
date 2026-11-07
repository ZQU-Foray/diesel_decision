#include "foray_decision/failure_recovery.hpp"
#include "foray_decision/mock_navigation.hpp"
#include <iostream>
#include <stdexcept>

using namespace foray_decision;
namespace {
void check(bool value, const char *message)
{
    if (!value)
        throw std::runtime_error(message);
}
void budget()
{
    FailureRecovery recovery({1, 10});
    Decision patrol{Skill::Patrol, DecisionReason::DefaultPatrol};
    ExecutionReport failed{Skill::Patrol, Skill::Hold, ExecutionPhase::Failed};
    recovery.observe(failed, 100);
    recovery.observe(failed, 101);
    check(recovery.failures(Skill::Patrol) == 1, "duplicate failure counted");
    check(recovery.filter(patrol, 200).reason ==
              DecisionReason::RecoveryCooldown,
          "retry without Hold");
    recovery.observe({}, 102);
    check(recovery.filter(patrol, 99).skill == Skill::Hold, "clock rollback");
    check(recovery.filter(patrol, 109).skill == Skill::Hold, "early retry");
    check(recovery.filter(patrol, 110).skill == Skill::Patrol,
          "retry boundary");
    recovery.observe(failed, 110);
    check(recovery.filter(patrol, 1000).reason ==
              DecisionReason::RecoveryExhausted,
          "budget must exhaust");
    check(recovery.filter({Skill::Retreat, DecisionReason::LowHp}, 111).skill ==
              Skill::Retreat,
          "patrol failure blocked retreat");
    check(recovery.filter({Skill::Hold, DecisionReason::EmergencyStop}, 111)
                  .reason == DecisionReason::EmergencyStop,
          "emergency reason overwritten");
    recovery.observe({Skill::Patrol, Skill::Patrol, ExecutionPhase::Succeeded},
                     112);
    check(recovery.failures(Skill::Patrol) == 2,
          "success erased session budget");
    FailureRecovery no_retry({0, 10});
    no_retry.observe(failed, 0);
    check(no_retry.filter(patrol, 100).reason ==
              DecisionReason::RecoveryExhausted,
          "zero retry policy");
}
void executor_loop(const std::string &xml)
{
    MockNavigation navigation;
    // 一轮树内三次拒绝；恢复层冷却后开始新一轮，默认模拟结果为成功。
    for (int i = 0; i < 3; ++i)
        navigation.enqueue({MockOutcome::Reject, 0});
    SkillExecutorConfig config;
    config.patrol_points = {{"map", 1., 0., 0.}};
    SkillExecutor executor(navigation, config, xml);
    FailureRecovery recovery({1, 10});
    WorldSnapshot world;
    world.valid = world.navigation_available = true;
    world.match_phase = MatchPhase::Running;
    world.robot_life_state = RobotLifeState::Alive;
    world.hp_ratio = 0.8;
    world.ammo = 20;
    auto tick = [&](std::uint64_t now) {
        world.timestamp_ms = now;
        const auto intent = recovery.filter(
            {Skill::Patrol, DecisionReason::DefaultPatrol}, now);
        const auto report = executor.tick(intent, world, now);
        recovery.observe(report, now);
        return report;
    };
    // tickExactlyOnce 允许重试节点跨周期推进，不能假设三次拒绝在同周期完成。
    std::uint64_t failed_at = 0;
    while (tick(failed_at).phase != ExecutionPhase::Failed) {
        check(++failed_at < 10, "tree rejection missing");
    }
    check(tick(failed_at + 1).requested == Skill::Hold,
          "failure did not dispatch Hold");
    check(tick(failed_at + 9).requested == Skill::Hold,
          "cooldown not respected");
    check(tick(failed_at + 10).phase == ExecutionPhase::Running,
          "executor latch not reset");
    check(tick(failed_at + 210).phase == ExecutionPhase::Succeeded,
          "retry did not succeed");
}
void cancel_barrier(const std::string &xml)
{
    MockNavigation navigation(100);
    navigation.enqueue({MockOutcome::NeverFinish, 0});
    SkillExecutorConfig config;
    config.patrol_points = {{"map", 1., 0., 0.}};
    config.navigation_timeout_ms = 5;
    config.cancel_timeout_ms = 2;
    SkillExecutor executor(navigation, config, xml);
    FailureRecovery recovery({1, 10});
    WorldSnapshot world;
    world.valid = world.navigation_available = true;
    world.match_phase = MatchPhase::Running;
    world.robot_life_state = RobotLifeState::Alive;
    world.hp_ratio = 0.8;
    world.ammo = 20;
    for (std::uint64_t now = 0; now <= 104; ++now) {
        world.timestamp_ms = now;
        const auto report = executor.tick(
            recovery.filter({Skill::Patrol, DecisionReason::DefaultPatrol},
                            now),
            world, now);
        recovery.observe(report, now);
        check(navigation.goals().size() == 1,
              "retry before cancel acknowledgment");
    }
    check(recovery.failures(Skill::Patrol) == 1,
          "cancel timeout repeatedly consumed retry budget");
    for (std::uint64_t now = 105; now <= 106; ++now) {
        world.timestamp_ms = now;
        recovery.observe(
            executor.tick(
                recovery.filter({Skill::Patrol, DecisionReason::DefaultPatrol},
                                now),
                world, now),
            now);
    }
    check(navigation.goals().size() == 2,
          "did not recover after cancel acknowledgment");
}
} // 匿名命名空间

int main(int argc, char **argv)
{
    try {
        if (argc != 2)
            throw std::runtime_error("patrol XML path required");
        budget();
        executor_loop(argv[1]);
        cancel_barrier(argv[1]);
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}

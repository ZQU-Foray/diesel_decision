#include "diesel/decision/failure_recovery.hpp"
#include "diesel/decision/mock_navigation.hpp"

#include <iostream>
#include <stdexcept>

using namespace diesel::decision;

namespace {

void check(bool value, const char *message)
{
    if (!value) {
        throw std::runtime_error(message);
    }
}

void test_sliding_window_and_backoff()
{
    FailureRecoveryConfig cfg;
    cfg.max_retries = 2;
    cfg.cooldown_ms = 10;
    cfg.max_cooldown_ms = 40;
    cfg.window_ms = 100;
    cfg.hard_exhaust = false;
    cfg.tunnel_bypass_after_failures = 2;

    FailureRecovery recovery(cfg);
    const Decision defend{
        Skill::DefendCentral, DecisionReason::CentralZoneDefending,
        ChassisMode::SpinVariable, AimPolicy::Scan360, FirePolicy::Conserve};
    const ExecutionReport failed{Skill::DefendCentral, Skill::Hold,
                                 ExecutionPhase::Failed};

    // 第 1 次失败：重复上报不重复计数，未见 Hold Idle 前禁止重试。
    recovery.observe(failed, 100);
    recovery.observe(failed, 101);
    check(recovery.failures(Skill::DefendCentral) == 1,
          "duplicate failure counted");
    const auto paused = recovery.filter(defend, 150);
    check(paused.skill == Skill::Hold &&
              paused.reason == DecisionReason::RecoveryCooldown &&
              paused.chassis_mode == ChassisMode::Stop &&
              paused.aim_policy == AimPolicy::Scan360 &&
              paused.fire_policy == FirePolicy::Conserve,
          "cooldown must stop chassis but preserve aim/fire self-defense");

    // 确认 Hold Idle 后按基础冷却 10 ms 放行。
    recovery.observe({}, 102);
    check(recovery.filter(defend, 109).skill == Skill::Hold,
          "early retry before base cooldown");
    check(recovery.filter(defend, 110).skill == Skill::DefendCentral,
          "first retry after base cooldown");

    // 第 2 次失败：指数退避 20 ms（10 << 1）。
    recovery.observe(failed, 120);
    recovery.observe({}, 121);
    check(recovery.filter(defend, 139).skill == Skill::Hold,
          "exponential backoff 20ms must hold at 19ms");
    check(recovery.filter(defend, 140).skill == Skill::DefendCentral,
          "exponential backoff 20ms must allow at 20ms");

    // 第 3 次失败：超出窗口内 max_retries=2 -> 进入窗口退避而非永久变砖。
    recovery.observe(failed, 150);
    recovery.observe({}, 151);
    check(recovery.filter(defend, 199).reason ==
              DecisionReason::RecoveryExhausted,
          "exceeding window budget must report RecoveryExhausted");

    // 到达 t=200（t=100 的最早失败滑出 100ms 窗口），额度自动恢复，不再变砖！
    check(
        recovery.filter(defend, 200).skill == Skill::DefendCentral,
        "sliding window expiration must self-heal instead of permanent brick");

    // 任务成功后清空失败记录。
    recovery.observe(
        {Skill::DefendCentral, Skill::DefendCentral, ExecutionPhase::Succeeded},
        210);
    check(recovery.failures(Skill::DefendCentral) == 0,
          "success must clear sliding window failures");
}

void test_tunnel_bypass_and_lifecycle_reset()
{
    FailureRecoveryConfig cfg;
    cfg.max_retries = 2;
    cfg.cooldown_ms = 10;
    cfg.max_cooldown_ms = 40;
    cfg.window_ms = 500;
    cfg.tunnel_bypass_after_failures = 2;

    FailureRecovery recovery(cfg);
    const ExecutionReport opening_fail{Skill::OpeningCapture, Skill::Hold,
                                       ExecutionPhase::Failed};
    recovery.observe(opening_fail, 100);
    recovery.observe({}, 101);
    check(!recovery.should_bypass_tunnel(),
          "single failure must not bypass tunnel yet");
    recovery.observe(opening_fail, 120);
    recovery.observe({}, 121);
    check(recovery.should_bypass_tunnel(),
          "two opening failures must recommend tunnel bypass");

    // 复活重置清空失败窗口，但保留本局绕外路建议；新局重置连同绕外路一起清空。
    recovery.notify_reset(false);
    check(recovery.failures(Skill::OpeningCapture) == 0 &&
              recovery.should_bypass_tunnel(),
          "respawn reset must clear failures but keep tunnel bypass");
    recovery.notify_reset(true);
    check(!recovery.should_bypass_tunnel(),
          "new match reset must clear tunnel bypass");
}

void test_executor_loop_and_cancel_barrier(const std::string &xml)
{
    MockNavigation navigation;
    for (int i = 0; i < 3; ++i) {
        navigation.enqueue({MockOutcome::Reject, 0});
    }
    SkillExecutorConfig config;
    config.patrol_points = {{"map", 1., 0., 0.}};
    SkillExecutor executor(navigation, config, xml);
    FailureRecoveryConfig rcfg;
    rcfg.max_retries = 1;
    rcfg.cooldown_ms = 10;
    rcfg.max_cooldown_ms = 40;
    rcfg.window_ms = 500;
    FailureRecovery recovery(rcfg);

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
    check(recovery.failures(Skill::Patrol) == 0,
          "succeeded retry must clear failure count");

    // 取消确认屏障测试：取消确认前绝不启动新目标，也不重复扣减预算。
    MockNavigation slow_nav(100);
    slow_nav.enqueue({MockOutcome::NeverFinish, 0});
    SkillExecutorConfig slow_cfg;
    slow_cfg.patrol_points = {{"map", 1., 0., 0.}};
    slow_cfg.navigation_timeout_ms = 5;
    slow_cfg.cancel_timeout_ms = 2;
    SkillExecutor slow_executor(slow_nav, slow_cfg, xml);
    FailureRecovery slow_recovery(rcfg);
    for (std::uint64_t now = 0; now <= 104; ++now) {
        world.timestamp_ms = now;
        const auto report = slow_executor.tick(
            slow_recovery.filter({Skill::Patrol, DecisionReason::DefaultPatrol},
                                 now),
            world, now);
        slow_recovery.observe(report, now);
        check(slow_nav.goals().size() == 1,
              "retry before cancel acknowledgment");
    }
    check(slow_recovery.failures(Skill::Patrol) == 1,
          "cancel timeout repeatedly consumed retry budget");
    for (std::uint64_t now = 105; now <= 106; ++now) {
        world.timestamp_ms = now;
        slow_recovery.observe(
            slow_executor.tick(
                slow_recovery.filter(
                    {Skill::Patrol, DecisionReason::DefaultPatrol}, now),
                world, now),
            now);
    }
    check(slow_nav.goals().size() == 2,
          "did not recover after cancel acknowledgment");

    // 切技能取消旧动作超时时，绝不能把旧技能的 cancel_timeout
    // 误扣到新请求的紧急 Retreat 上。
    MockNavigation switch_nav(20);
    switch_nav.enqueue({MockOutcome::NeverFinish, 0});
    SkillExecutorConfig switch_cfg;
    switch_cfg.patrol_points = {{"map", 1., 0., 0.}};
    switch_cfg.retreat_point = NavigationGoal{"map", 0., 0., 0.};
    switch_cfg.navigation_timeout_ms = 50;
    switch_cfg.cancel_timeout_ms = 5;
    SkillExecutor switch_executor(switch_nav, switch_cfg, xml);
    FailureRecovery switch_recovery(rcfg);

    WorldSnapshot switch_world = world;
    switch_world.timestamp_ms = 0;
    switch_recovery.observe(
        switch_executor.tick(
            switch_recovery.filter(
                {Skill::Patrol, DecisionReason::DefaultPatrol}, 0),
            switch_world, 0),
        0);
    switch_world.timestamp_ms = 6;
    switch_world.hp_ratio = 0.2;
    const auto canceling_report = switch_executor.tick(
        switch_recovery.filter({Skill::Retreat, DecisionReason::LowHp}, 6),
        switch_world, 6);
    check(canceling_report.active == Skill::Patrol &&
              canceling_report.requested == Skill::Retreat &&
              canceling_report.phase == ExecutionPhase::Canceling,
          "first switch tick must enter Canceling");
    switch_recovery.observe(canceling_report, 6);

    switch_world.timestamp_ms = 11;
    const auto switch_report = switch_executor.tick(
        switch_recovery.filter({Skill::Retreat, DecisionReason::LowHp}, 11),
        switch_world, 11);
    check(switch_report.active == Skill::Patrol &&
              switch_report.requested == Skill::Retreat &&
              switch_report.phase == ExecutionPhase::Failed,
          "switching from hanging Patrol to Retreat must report Patrol active "
          "cancel_timeout");
    switch_recovery.observe(switch_report, 11);
    check(switch_recovery.failures(Skill::Retreat) == 0,
          "cancel timeout from old Patrol must not penalize new Retreat");
    check(switch_recovery.filter({Skill::Retreat, DecisionReason::LowHp}, 11)
                  .skill == Skill::Retreat,
          "Retreat must not be put into cooldown by old Patrol cancel_timeout");
}

} // 匿名命名空间

int main(int argc, char **argv)
{
    try {
        if (argc != 2) {
            throw std::runtime_error("patrol XML path required");
        }
        test_sliding_window_and_backoff();
        test_tunnel_bypass_and_lifecycle_reset();
        test_executor_loop_and_cancel_barrier(argv[1]);
        std::cout << "diesel_failure_recovery_test: PASS\n";
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}

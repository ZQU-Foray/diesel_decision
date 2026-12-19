#include "diesel/decision/mock_navigation.hpp"
#include "diesel/decision/skill_executor.hpp"

#include <iostream>
#include <stdexcept>

using namespace diesel::decision;

namespace {

void require(bool condition, const char *message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

SkillExecutorConfig settings()
{
    SkillExecutorConfig config;
    config.patrol_points = {{"map", 1.0, 0.0, 0.0}, {"map", 2.0, 0.0, 0.0}};
    config.navigation_timeout_ms = 100;
    config.cancel_timeout_ms = 50;
    return config;
}

WorldSnapshot world_at(std::uint64_t now)
{
    WorldSnapshot world;
    world.valid = true;
    world.timestamp_ms = now;
    world.match_phase = MatchPhase::Running;
    world.robot_life_state = RobotLifeState::Alive;
    world.hp_ratio = 1.0;
    world.ammo = 20;
    world.navigation_available = true;
    return world;
}

ExecutionReport tick(SkillExecutor &executor, Skill skill, std::uint64_t now)
{
    return executor.tick({skill, DecisionReason::Selected}, world_at(now), now);
}

void test_points_and_no_restart(const std::string &xml)
{
    MockNavigation nav;
    nav.enqueue({MockOutcome::Succeed, 20});
    nav.enqueue({MockOutcome::Succeed, 20});
    nav.enqueue({MockOutcome::Succeed, 20});
    SkillExecutor executor(nav, settings(), xml);
    tick(executor, Skill::Patrol, 0);
    tick(executor, Skill::Patrol, 10);
    require(nav.goals().size() == 1, "same intent must not restart navigation");
    require(tick(executor, Skill::Patrol, 20).phase ==
                ExecutionPhase::Succeeded,
            "arrival must complete a patrol step");
    tick(executor, Skill::Patrol, 30);
    tick(executor, Skill::Patrol, 50);
    tick(executor, Skill::Patrol, 60);
    require(nav.goals().size() == 3 && nav.goals()[0].x == 1.0 &&
                nav.goals()[1].x == 2.0 && nav.goals()[2].x == 1.0,
            "patrol must cycle configured points");
}

void test_finite_retry_and_reset(const std::string &xml)
{
    MockNavigation nav;
    for (int i = 0; i < 3; ++i) {
        nav.enqueue({MockOutcome::Fail, 10});
    }
    SkillExecutor executor(nav, settings(), xml);
    tick(executor, Skill::Patrol, 0);
    tick(executor, Skill::Patrol, 10);
    tick(executor, Skill::Patrol, 20);
    require(tick(executor, Skill::Patrol, 30).phase == ExecutionPhase::Failed,
            "three failed attempts must exhaust the XML retry limit");
    tick(executor, Skill::Patrol, 40);
    require(nav.goals().size() == 3,
            "failure must latch instead of retrying forever");
    tick(executor, Skill::Hold, 50);
    tick(executor, Skill::Patrol, 60);
    require(nav.goals().size() == 4,
            "new intent after Hold must restart a failed skill");
}

void test_cancel_before_switch(const std::string &xml)
{
    MockNavigation nav(20);
    nav.enqueue({MockOutcome::NeverFinish, 0});
    SkillExecutor executor(nav, settings(), xml);
    tick(executor, Skill::Patrol, 0);
    require(tick(executor, Skill::Retreat, 10).phase ==
                ExecutionPhase::Canceling,
            "switching to retreat must first wait for old navigation");
    tick(executor, Skill::Patrol, 20);
    require(nav.goals().size() == 1 && nav.cancel_count() == 1,
            "changing back during cancellation must not start a new goal");
    tick(executor, Skill::Patrol, 30);
    require(nav.goals().size() == 2,
            "new goal may start only after cancellation finishes");
}

void test_timeout_waits_for_cancel(const std::string &xml)
{
    MockNavigation nav(20);
    nav.enqueue({MockOutcome::NeverFinish, 0});
    nav.enqueue({MockOutcome::Succeed, 10});
    SkillExecutor executor(nav, settings(), xml);
    tick(executor, Skill::Patrol, 0);
    tick(executor, Skill::Patrol, 100);
    tick(executor, Skill::Patrol, 110);
    require(nav.goals().size() == 1,
            "timeout retry must wait for cancel acknowledgment");
    tick(executor, Skill::Patrol, 120);
    require(nav.goals().size() == 2, "retry should start after cancellation");
    require(tick(executor, Skill::Patrol, 130).phase ==
                ExecutionPhase::Succeeded,
            "retry may finish successfully");
}

void test_cancel_timeout_blocks_goals(const std::string &xml)
{
    MockNavigation nav(200);
    nav.enqueue({MockOutcome::NeverFinish, 0});
    SkillExecutor executor(nav, settings(), xml);
    tick(executor, Skill::Patrol, 0);
    tick(executor, Skill::Hold, 10);
    require(tick(executor, Skill::Patrol, 60).phase == ExecutionPhase::Failed,
            "cancel timeout must be reported");
    tick(executor, Skill::Patrol, 100);
    require(nav.goals().size() == 1,
            "cancel timeout must never release goal ownership");
    tick(executor, Skill::Patrol, 210);
    require(nav.goals().size() == 1,
            "failure remains latched even after late confirmation");
    tick(executor, Skill::Hold, 220);
    tick(executor, Skill::Patrol, 230);
    require(nav.goals().size() == 2,
            "explicit reset after confirmed stop may resume");
}

void test_safety_and_unsupported(const std::string &xml)
{
    MockNavigation nav(10);
    nav.enqueue({MockOutcome::NeverFinish, 0});
    SkillExecutor executor(nav, settings(), xml);
    tick(executor, Skill::Patrol, 0);
    auto world = world_at(10);
    world.emergency_stop = true;
    require(
        executor.tick({Skill::Patrol, DecisionReason::Selected}, world, 10)
                .phase == ExecutionPhase::Canceling,
        "emergency must cancel active patrol despite a stale caller intent");
    tick(executor, Skill::Hold, 20);
    require(tick(executor, Skill::Retreat, 30).phase == ExecutionPhase::Failed,
            "missing retreat point must fail explicitly");
    world = world_at(0);
    // 10 Hz 主通道超时默认 400 ms，500 ms 时必须拦截过期输入。
    require(executor.tick({Skill::Patrol, DecisionReason::Selected}, world, 500)
                    .requested == Skill::Hold,
            "stale input must not start patrol");
    world = world_at(510);
    world.navigation_available = false;
    require(executor.tick({Skill::Patrol, DecisionReason::Selected}, world, 510)
                    .requested == Skill::Hold,
            "unavailable navigation must block patrol");

    // 时钟连续倒退期间（now_ms < p.last_ms），即使世界时间戳同步声称新鲜，
    // 也不得在第二拍覆写 last_ms 后提前解冻。
    MockNavigation clock_nav(0);
    clock_nav.enqueue({MockOutcome::Succeed, 100});
    clock_nav.enqueue({MockOutcome::Succeed, 100});
    SkillExecutor clock_executor(clock_nav, settings(), xml);
    const auto start_rep = tick(clock_executor, Skill::Patrol, 1000);
    require(start_rep.requested == Skill::Patrol,
            "initial forward tick must dispatch Patrol");
    const auto cancel_rep = tick(clock_executor, Skill::Patrol, 900);
    require(cancel_rep.requested == Skill::Hold &&
                cancel_rep.phase == ExecutionPhase::Canceling,
            "first regressed tick must force Hold and cancel active Patrol");
    for (const std::uint64_t regressed :
         {std::uint64_t{950}, std::uint64_t{999}}) {
        const auto reg_rep = tick(clock_executor, Skill::Patrol, regressed);
        require(reg_rep.requested == Skill::Hold &&
                    reg_rep.phase == ExecutionPhase::Idle &&
                    reg_rep.detail == "StaleWorld",
                "subsequent regressed ticks must stay held with StaleWorld");
    }
    require(tick(clock_executor, Skill::Patrol, 1000).requested ==
                Skill::Patrol,
            "clock returning to last_ms must resume Patrol");
}

void test_rejection_and_bad_config(const std::string &xml)
{
    MockNavigation nav;
    for (int i = 0; i < 3; ++i) {
        nav.enqueue({MockOutcome::Reject, 0});
    }
    SkillExecutor executor(nav, settings(), xml);
    // 异步重试装饰器可能主动让出本次 tick，因此允许多周期耗尽拒绝次数。
    tick(executor, Skill::Patrol, 0);
    tick(executor, Skill::Patrol, 1);
    require(tick(executor, Skill::Patrol, 2).phase == ExecutionPhase::Failed,
            "goal rejection must terminate within the retry limit");
    bool rejected = false;
    try {
        SkillExecutor invalid(nav, SkillExecutorConfig{}, xml);
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    require(rejected, "empty patrol configuration must be rejected");
}

} // 匿名命名空间

int main(int argc, char **argv)
{
    try {
        require(argc == 2, "pass the patrol XML path");
        const std::string xml = argv[1];
        test_points_and_no_restart(xml);
        test_finite_retry_and_reset(xml);
        test_cancel_before_switch(xml);
        test_timeout_waits_for_cancel(xml);
        test_cancel_timeout_blocks_goals(xml);
        test_safety_and_unsupported(xml);
        test_rejection_and_bad_config(xml);
        std::cout << "diesel_patrol_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_patrol_test: FAIL: " << error.what() << '\n';
        return 1;
    }
}

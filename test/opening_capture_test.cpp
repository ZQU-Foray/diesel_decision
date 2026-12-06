#include "foray_decision/decision.hpp"
#include "foray_decision/mock_navigation.hpp"
#include "foray_decision/skill_executor.hpp"

#include <iostream>
#include <stdexcept>

using namespace foray_decision;

namespace {
void check(bool ok, const char *message)
{
    if (!ok)
        throw std::runtime_error(message);
}

WorldSnapshot world(std::uint64_t now)
{
    WorldSnapshot w;
    w.valid = true;
    w.timestamp_ms = now;
    w.match_phase = MatchPhase::Running;
    w.robot_life_state = RobotLifeState::Alive;
    w.hp_ratio = 0.8;
    w.ammo = 20;
    w.navigation_available = true;
    return w;
}

SkillExecutorConfig executor_config()
{
    SkillExecutorConfig c;
    c.patrol_points = {{"map", 8., 0., 0.}};
    c.opening_route = {{"map", 1., 0., 0.},
                       {"map", 2., 0., 0.},
                       {"map", 3., 0., 0.}};
    c.capture_timeout_ms = 50;
    return c;
}

void policy()
{
    DecisionConfig c;
    c.opening_enabled = true;
    DecisionState state;
    auto w = world(0);
    w.enemy_visible = w.enemy_confirmed = true;
    check(run_decision(w, 0, state, c).skill == Skill::OpeningCapture,
          "opening must precede ordinary pursuit");
    w.timestamp_ms = 10;
    w.hp_ratio = 0.2;
    check(run_decision(w, 10, state, c).skill == Skill::Retreat,
          "low HP must interrupt opening");
    w.timestamp_ms = 20;
    w.hp_ratio = 1.0;
    check(run_decision(w, 20, state, c).skill == Skill::OpeningCapture,
          "opening must resume after full HP recovery");
    w.timestamp_ms = 25;
    w.navigation_available = false;
    check(run_decision(w, 25, state, c).skill == Skill::Hold,
          "opening must wait when navigation is unavailable");
    w.navigation_available = true;
    w.timestamp_ms = 30;
    w.main_zone_captured = true;
    check(run_decision(w, 30, state, c).skill == Skill::OpeningCapture &&
              !state.opening_complete,
          "capture flag alone must not complete opening");
    w.central_zone = {true, 30, 5, 0, false, false, true};
    check(run_decision(w, 30, state, c).skill == Skill::DefendCentral &&
              state.opening_complete,
          "capture feedback must finish opening");
    w.timestamp_ms = 40;
    w.main_zone_captured = false;
    w.central_zone = {true, 40, 4, 3, false, true, false};
    check(run_decision(w, 40, state, c).skill == Skill::RecaptureCentral,
          "one-shot opening must switch to recapture after control is lost");
    w.match_phase = MatchPhase::Ended;
    w.timestamp_ms = 50;
    check(run_decision(w, 50, state, c).skill == Skill::Hold &&
              !state.opening_complete,
          "new match must reset opening latch");
}

void route_and_capture(const std::string &xml)
{
    MockNavigation nav;
    for (int i = 0; i < 3; ++i)
        nav.enqueue({MockOutcome::Succeed, 10});
    DecisionConfig policy_config;
    policy_config.opening_enabled = true;
    SkillExecutor executor(nav, executor_config(), xml, policy_config);
    const Decision opening{Skill::OpeningCapture,
                           DecisionReason::OpeningCapturePending};
    for (std::uint64_t now = 0; now <= 90; now += 10) {
        auto w = world(now);
        const auto report = executor.tick(opening, w, now);
        check(report.phase != ExecutionPhase::Failed,
              "opening must not fail before capture timeout");
        if (now == 0)
            check(nav.goals().size() == 1 && nav.goals()[0].x == 1.,
                  "first goal must be tunnel entry");
        if (nav.goals().size() == 3 && report.phase == ExecutionPhase::Running)
            break;
    }
    check(nav.goals().size() == 3 && nav.goals()[1].x == 2. &&
              nav.goals()[2].x == 3.,
          "route must pass tunnel exit before control zone");
    auto w = world(100);
    check(executor.tick(opening, w, 100).phase == ExecutionPhase::Running,
          "arriving at zone cannot substitute capture feedback");
    w = world(110);
    w.main_zone_captured = true;
    check(executor.tick(opening, w, 110).phase == ExecutionPhase::Running,
          "capture flag without fresh zone control must not finish opening");
    w = world(120);
    w.main_zone_captured = true;
    w.central_zone = {true, 120, 5, 0, false, false, true};
    // 正常运行由策略层在收到反馈后切换技能；这里单独检查树的等待节点。
    check(executor.tick(opening, w, 120).phase == ExecutionPhase::Succeeded,
          "fresh zone control must complete opening");
}

void interruption(const std::string &xml)
{
    MockNavigation nav(10);
    nav.enqueue({MockOutcome::Succeed, 10});
    nav.enqueue({MockOutcome::NeverFinish, 0});
    nav.enqueue({MockOutcome::Succeed, 10});
    DecisionConfig policy_config;
    policy_config.opening_enabled = true;
    SkillExecutor executor(nav, executor_config(), xml, policy_config);
    const Decision opening{Skill::OpeningCapture,
                           DecisionReason::OpeningCapturePending};
    executor.tick(opening, world(0), 0);
    executor.tick(opening, world(10), 10);
    executor.tick(opening, world(20), 20);
    check(nav.goals().size() == 2 && nav.goals()[1].x == 2.,
          "second route goal must start");
    auto w = world(30);
    w.hp_ratio = 0.2;
    check(executor.tick({Skill::Retreat, DecisionReason::LowHp}, w, 30).phase ==
              ExecutionPhase::Canceling,
          "retreat must cancel opening navigation");
    check(nav.cancel_count() == 1, "cancellation must reach navigation");
    w = world(40);
    check(executor.tick(opening, w, 40).phase == ExecutionPhase::Running &&
              nav.goals().size() == 3 && nav.goals()[2].x == 1.,
          "resumed opening must restart from entry after cancel confirmation");
}

void capture_timeout(const std::string &xml)
{
    MockNavigation nav;
    for (int i = 0; i < 3; ++i)
        nav.enqueue({MockOutcome::Succeed, 10});
    DecisionConfig policy_config;
    policy_config.opening_enabled = true;
    SkillExecutor executor(nav, executor_config(), xml, policy_config);
    const Decision opening{Skill::OpeningCapture,
                           DecisionReason::OpeningCapturePending};
    for (std::uint64_t now = 0; now <= 30; now += 10)
        executor.tick(opening, world(now), now);
    check(executor.tick(opening, world(80), 80).phase ==
              ExecutionPhase::Failed,
          "missing capture feedback must time out");
}
} // 匿名命名空间

int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    try {
        policy();
        route_and_capture(argv[1]);
        interruption(argv[1]);
        capture_timeout(argv[1]);
        std::cout << "opening_capture_test: PASS\n";
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

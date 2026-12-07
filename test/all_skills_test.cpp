#include "diesel/decision/mock_navigation.hpp"
#include "diesel/decision/skill_executor.hpp"
#include <iostream>
#include <stdexcept>
using namespace diesel::decision;
namespace {
void check(bool value, const char *message)
{
    if (!value)
        throw std::runtime_error(message);
}
WorldSnapshot world()
{
    WorldSnapshot w;
    w.valid = true;
    w.match_phase = MatchPhase::Running;
    w.robot_life_state = RobotLifeState::Alive;
    w.hp_ratio = 0.8;
    w.ammo = 20;
    w.navigation_available = true;
    return w;
}
SkillExecutorConfig config()
{
    SkillExecutorConfig c;
    c.patrol_points = {{"map", 1., 0., 0.}};
    c.retreat_point = NavigationGoal{"map", 0., 0., 0.};
    c.recovery_timeout_ms = 50;
    return c;
}
ExecutionReport step(SkillExecutor &e, Skill s, WorldSnapshot w,
                     std::uint64_t now)
{
    w.timestamp_ms = now;
    return e.tick({s, DecisionReason::Selected}, w, now);
}
void recovery(const std::string &xml)
{
    MockNavigation nav;
    nav.enqueue({MockOutcome::Succeed, 10});
    SkillExecutor e(nav, config(), xml);
    auto w = world();
    w.hp_ratio = 0.2;
    step(e, Skill::Retreat, w, 0);
    check(step(e, Skill::Retreat, w, 10).phase == ExecutionPhase::Running,
          "arrival is not recovery");
    w.hp_ratio = 0.4;
    check(step(e, Skill::Retreat, w, 20).phase == ExecutionPhase::Running,
          "below exit must wait");
    w.hp_ratio = 1.0;
    check(step(e, Skill::Retreat, w, 30).phase == ExecutionPhase::Succeeded,
          "full HP exit must complete");
    step(e, Skill::Retreat, w, 40);
    check(nav.goals().size() == 1, "must not resubmit completed skill");
}
void wait_timeout(const std::string &xml)
{
    MockNavigation nav;
    nav.enqueue({MockOutcome::Succeed, 10});
    SkillExecutor e(nav, config(), xml);
    auto w = world();
    w.hp_ratio = 0.2;
    step(e, Skill::Retreat, w, 0);
    step(e, Skill::Retreat, w, 10);
    check(step(e, Skill::Retreat, w, 60).phase == ExecutionPhase::Failed,
          "recovery must time out");
}
void pursuit(const std::string &xml)
{
    MockNavigation nav(10);
    nav.enqueue({MockOutcome::NeverFinish, 0});
    SkillExecutor e(nav, config(), xml);
    auto w = world();
    w.enemy_visible = w.enemy_confirmed = true;
    w.target_goal = NavigationGoal{"map", 3., 2., 0.};
    w.target_timestamp_ms = 0;
    step(e, Skill::Pursue, w, 0);
    w.target_goal->x = 4.;
    w.target_timestamp_ms = 10;
    check(step(e, Skill::Pursue, w, 10).phase == ExecutionPhase::Canceling,
          "moving target must cancel first");
    step(e, Skill::Pursue, w, 15);
    check(nav.goals().size() == 1, "pending cancel blocks replacement");
    w.target_timestamp_ms = 20;
    step(e, Skill::Pursue, w, 20);
    check(nav.goals().size() == 2 && nav.goals().back().x == 4.,
          "replan uses latest target");
    w.target_goal->frame_id = "camera";
    check(step(e, Skill::Pursue, w, 30).phase == ExecutionPhase::Canceling,
          "wrong frame cancels pursuit");
    step(e, Skill::Hold, w, 40);
    w.target_goal->frame_id = "map";
    w.target_timestamp_ms = 0;
    check(step(e, Skill::Pursue, w, 400).requested == Skill::Hold,
          "stale target must block pursuit");
}
void transitions(const std::string &xml)
{
    MockNavigation nav(10);
    nav.enqueue({MockOutcome::NeverFinish, 0});
    SkillExecutor e(nav, config(), xml);
    auto w = world();
    step(e, Skill::Patrol, w, 0);
    w.hp_ratio = 0.2;
    check(step(e, Skill::Retreat, w, 10).phase == ExecutionPhase::Canceling,
          "retreat must cancel patrol");
    step(e, Skill::Retreat, w, 20);
    check(nav.goals().size() == 2 && nav.goals().back().x == 0.,
          "retreat navigates home after cancel");
    step(e, Skill::Hold, w, 30);
    check(step(e, Skill::Hold, w, 40).phase == ExecutionPhase::Idle,
          "Hold waits for confirmed stop");
}
void weakness_recovery(const std::string &xml)
{
    MockNavigation nav;
    nav.enqueue({MockOutcome::Succeed, 10});
    SkillExecutor e(nav, config(), xml);
    auto w = world();
    w.robot_life_state = RobotLifeState::Weak;
    w.hp_ratio = 0.2;
    check(step(e, Skill::RecoverWeakness, w, 0).phase ==
              ExecutionPhase::Running,
          "weak robot must navigate to ally supply");
    check(step(e, Skill::RecoverWeakness, w, 10).phase ==
              ExecutionPhase::Running,
          "arriving at supply while still weak must wait for RFID clear");
    // 扫卡解除虚弱转为 Alive 但未回满血，须继续等待回满。
    w.robot_life_state = RobotLifeState::Alive;
    w.hp_ratio = 0.6;
    check(step(e, Skill::RecoverWeakness, w, 20).phase ==
              ExecutionPhase::Running,
          "weakness cleared below full HP must keep recovering");
    w.hp_ratio = 1.0;
    check(step(e, Skill::RecoverWeakness, w, 30).phase ==
              ExecutionPhase::Succeeded,
          "full HP after weakness clear must succeed");
}
} // 匿名命名空间
int main(int argc, char **argv)
{
    try {
        check(argc == 2, "pass sentry_main.xml path");
        recovery(argv[1]);
        wait_timeout(argv[1]);
        pursuit(argv[1]);
        transitions(argv[1]);
        weakness_recovery(argv[1]);
        std::cout << "all_skills_test: PASS\n";
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}

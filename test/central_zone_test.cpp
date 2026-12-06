#include "diesel/decision/decision.hpp"
#include "diesel/decision/mock_navigation.hpp"
#include "diesel/decision/skill_executor.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace diesel::decision;

namespace {
void check(bool ok, const char *message)
{
    if (!ok)
        throw std::runtime_error(message);
}

WorldSnapshot world(std::uint64_t now, bool controlled)
{
    WorldSnapshot w;
    w.valid = true;
    w.timestamp_ms = now;
    w.match_phase = MatchPhase::Running;
    w.robot_life_state = RobotLifeState::Alive;
    w.hp_ratio = 0.8;
    w.ammo = 20;
    w.navigation_available = true;
    w.enemy_visible = w.enemy_confirmed = true;
    w.central_zone = {
        true,      now,        static_cast<std::uint8_t>(controlled ? 5 : 3),
        0,         controlled, !controlled,
        controlled};
    return w;
}

SkillExecutorConfig executor_config()
{
    SkillExecutorConfig config;
    config.patrol_points = {{"map", 8., 0., 0.}};
    config.opening_route = {
        {"map", 1., 0., 0.}, {"map", 2., 0., 0.}, {"map", 3., 0., 0.}};
    config.capture_timeout_ms = 50;
    return config;
}

void policy_and_safety()
{
    DecisionConfig config;
    config.opening_enabled = true;
    DecisionState state;
    auto w = world(0, true);
    w.main_zone_captured = true;
    check(run_decision(w, 0, state, config).skill == Skill::DefendCentral,
          "defense must precede pursuit after opening capture");
    w = world(10, false);
    check(run_decision(w, 10, state, config).skill == Skill::RecaptureCentral,
          "lost control must cause recapture without tunnel route");
    w = world(20, false);
    w.central_zone.valid = false;
    check(run_decision(w, 20, state, config).reason ==
              DecisionReason::CentralZoneUnobserved,
          "missing zone observation must hold");
    // 1 Hz 0x0101 超时默认 2200 ms，3000 ms 时时间戳为 0 的观测必须判过期。
    w = world(3000, true);
    w.central_zone.timestamp_ms = 0;
    check(run_decision(w, 3000, state, config).skill == Skill::Hold,
          "stale zone observation must hold");
    w = world(3010, true);
    w.central_zone.ally_progress = 6;
    check(run_decision(w, 3010, state, config).skill == Skill::Hold,
          "out-of-range capture progress must hold");
    w = world(3020, true);
    w.hp_ratio = 0.2;
    check(run_decision(w, 3020, state, config).skill == Skill::Retreat,
          "low HP must interrupt central defense");
    w = world(3030, true);
    w.emergency_stop = true;
    check(run_decision(w, 3030, state, config).reason ==
              DecisionReason::EmergencyStop,
          "emergency stop must override central defense");
    w = world(3040, true);
    ActionMask forged;
    forged.set(Skill::DefendCentral, true);
    w.central_zone.valid = false;
    check(enforce_safety(w, forged,
                         {Skill::DefendCentral, DecisionReason::Selected}, 3040,
                         config)
                  .skill == Skill::Hold,
          "safety gate must reject a forged defense mask");
}

void trees(const std::string &xml)
{
    MockNavigation nav;
    nav.enqueue({MockOutcome::Succeed, 10});
    nav.enqueue({MockOutcome::Succeed, 10});
    nav.enqueue({MockOutcome::Succeed, 10});
    DecisionConfig config;
    config.opening_enabled = true;
    SkillExecutor executor(nav, executor_config(), xml, config);
    const Decision defend{Skill::DefendCentral,
                          DecisionReason::CentralZoneDefending};
    const Decision recapture{Skill::RecaptureCentral,
                             DecisionReason::CentralZoneRecapture};
    check(executor.tick(defend, world(0, true), 0).phase ==
              ExecutionPhase::Running,
          "defense must navigate to the central zone");
    check(nav.goals().size() == 1 && nav.goals()[0].x == 3.,
          "defense must use central goal, not tunnel entry");
    check(executor.tick(defend, world(10, true), 10).phase ==
              ExecutionPhase::Running,
          "defense must remain active after navigation succeeds");
    check(executor.tick(recapture, world(20, false), 20).phase ==
              ExecutionPhase::Running,
          "lost control must dispatch recapture");
    check(nav.goals().size() == 2 && nav.goals()[1].x == 3.,
          "recapture must go directly to center");
    check(executor.tick(recapture, world(30, false), 30).phase ==
              ExecutionPhase::Running,
          "arriving at central goal is not recapture success");
    check(executor.tick(recapture, world(80, false), 80).phase ==
              ExecutionPhase::Failed,
          "recapture must fail when control feedback times out");
}

void interrupted_navigation(const std::string &xml)
{
    MockNavigation nav(10);
    nav.enqueue({MockOutcome::NeverFinish, 0});
    nav.enqueue({MockOutcome::Succeed, 10});
    DecisionConfig config;
    config.opening_enabled = true;
    SkillExecutor executor(nav, executor_config(), xml, config);
    const Decision defend{Skill::DefendCentral,
                          DecisionReason::CentralZoneDefending};
    const Decision recapture{Skill::RecaptureCentral,
                             DecisionReason::CentralZoneRecapture};
    check(executor.tick(defend, world(0, true), 0).phase ==
              ExecutionPhase::Running,
          "defense navigation must start");
    check(executor.tick(recapture, world(10, false), 10).phase ==
                  ExecutionPhase::Canceling &&
              nav.cancel_count() == 1 && nav.goals().size() == 1,
          "recapture must await cancellation of old defense goal");
    check(executor.tick(recapture, world(20, false), 20).phase ==
                  ExecutionPhase::Running &&
              nav.goals().size() == 2,
          "recapture may start only after cancellation is confirmed");
}
void dodge_and_pullback(const std::string &xml)
{
    MockNavigation nav;
    nav.enqueue({MockOutcome::Succeed, 10});
    nav.enqueue({MockOutcome::Succeed, 10});
    nav.enqueue({MockOutcome::Succeed, 10});
    DecisionConfig policy;
    policy.opening_enabled = true;
    policy.central_zone_center = {"map", 6.0, 4.0, 0.0};
    policy.central_zone_radius_m = 1.0;

    SkillExecutorConfig cfg = executor_config();
    cfg.central_defend_points = {{"map", 5.6, 4.0, 0.0},
                                 {"map", 6.4, 4.0, 0.0}};
    cfg.defend_reposition_interval_ms = 2000;
    cfg.defend_hurt_reposition_min_ms = 500;
    SkillExecutor executor(nav, cfg, xml, policy);

    const Decision defend{Skill::DefendCentral,
                          DecisionReason::CentralZoneDefending};
    // 1. 导航至第 1 个躲弹点 (5.6, 4.0)。
    check(executor.tick(defend, world(0, true), 0).phase ==
                  ExecutionPhase::Running &&
              nav.goals().size() == 1 && nav.goals()[0].x == 5.6,
          "defense must navigate to first dodge point");
    check(executor.tick(defend, world(10, true), 10).phase ==
              ExecutionPhase::Running,
          "arrival at first dodge point enters MaintainCentralControl");

    // 2. 受击 600 ms 后触发立即换点躲 42mm -> 下一拍前往第 2 点 (6.4, 4.0)。
    auto hurt_w = world(610, true);
    hurt_w.derived.under_fire = true;
    check(executor.tick(defend, hurt_w, 610).phase == ExecutionPhase::Succeeded,
          "under_fire after min interval must trigger dodge reposition");
    check(executor.tick(defend, world(620, true), 620).phase ==
                  ExecutionPhase::Running &&
              nav.goals().size() == 2 && nav.goals()[1].x == 6.4,
          "next tick must navigate to second dodge point");

    // 3. 到达后被敌车撞出中央区半径 -> 立刻触发离区拉回重新导航。
    check(executor.tick(defend, world(630, true), 630).phase ==
              ExecutionPhase::Running,
          "arrival at second dodge point holds zone");
    auto pushed = world(700, true);
    pushed.pose_valid = true;
    pushed.pose_timestamp_ms = 700;
    pushed.robot_pose = NavigationGoal{"map", 8.0, 4.0, 0.0};
    check(executor.tick(defend, pushed, 700).phase == ExecutionPhase::Succeeded,
          "pushed outside central radius must trigger pullback");
    check(executor.tick(defend, world(710, true), 710).phase ==
                  ExecutionPhase::Running &&
              nav.goals().size() == 3,
          "pullback must re-dispatch central defend navigation");
}

class CostAwareMockNavigation : public MockNavigation {
  public:
    bool query_map_cost(double map_x, double map_y, double &normalized_cost,
                        bool &lethal) const override
    {
        // 封锁中心右侧区域 (x >= 6.0)，验证动态评分器只选左侧自由区。
        if (map_x >= 6.0 && map_y >= 0.0) {
            normalized_cost = 1.0;
            lethal = true;
            return true;
        }
        normalized_cost = 0.0;
        lethal = false;
        return true;
    }
};

void dynamic_defend_scoring_in_executor(const std::string &xml)
{
    CostAwareMockNavigation nav;
    nav.enqueue({MockOutcome::Succeed, 10});
    nav.enqueue({MockOutcome::Succeed, 10});
    DecisionConfig policy;
    policy.opening_enabled = true;
    policy.central_zone_center = {"map", 6.0, 4.0, 0.0};
    policy.central_zone_radius_m = 1.2;

    SkillExecutorConfig cfg = executor_config();
    cfg.dynamic_defend_scoring_enabled = true;
    cfg.defend_reposition_interval_ms = 2000;
    cfg.defend_hurt_reposition_min_ms = 500;
    SkillExecutor executor(nav, cfg, xml, policy);

    const Decision defend{Skill::DefendCentral,
                          DecisionReason::CentralZoneDefending};
    auto w0 = world(0, true);
    w0.pose_valid = true;
    w0.pose_timestamp_ms = 0;
    w0.robot_pose = NavigationGoal{"map", 5.5, 4.0, 0.0};
    check(executor.tick(defend, w0, 0).phase == ExecutionPhase::Running &&
              nav.goals().size() == 1 && nav.goals()[0].x < 6.0,
          "dynamic scorer must avoid lethal right half");
    check(executor.tick(defend, world(10, true), 10).phase ==
              ExecutionPhase::Running,
          "arrival enters MaintainCentralControl");

    auto hurt = world(610, true);
    hurt.derived.under_fire = true;
    hurt.derived.last_hurt_armor_id = 0;
    hurt.pose_valid = true;
    hurt.pose_timestamp_ms = 610;
    hurt.robot_pose = nav.goals()[0];
    check(executor.tick(defend, hurt, 610).phase == ExecutionPhase::Succeeded,
          "hurt under dynamic scoring must trigger reposition");
    check(executor.tick(defend, hurt, 620).phase == ExecutionPhase::Running &&
              nav.goals().size() == 2 && nav.goals()[1].x < 6.0 &&
              (std::abs(nav.goals()[1].x - nav.goals()[0].x) > 0.2 ||
               std::abs(nav.goals()[1].y - nav.goals()[0].y) > 0.2),
          "dynamic dodge must pick a new passable defend goal");
}
} // 匿名命名空间

int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    try {
        policy_and_safety();
        trees(argv[1]);
        interrupted_navigation(argv[1]);
        dodge_and_pullback(argv[1]);
        dynamic_defend_scoring_in_executor(argv[1]);
        std::cout << "central_zone_test: PASS\n";
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

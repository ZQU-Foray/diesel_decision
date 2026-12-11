#include "diesel/decision/battle_sim.hpp"

#include <cmath>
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

void test_deterministic_reproducibility()
{
    BattleSimulator sim;
    BattleSimConfig cfg;
    cfg.seed = 2027042;
    cfg.scenario = SimScenarioKind::StandardMatch;

    const auto a = sim.run(cfg);
    const auto b = sim.run(cfg);

    require(a.total_ticks == b.total_ticks &&
                a.final_ally_control_degree == b.final_ally_control_degree &&
                a.final_enemy_control_degree == b.final_enemy_control_degree &&
                a.death_count == b.death_count &&
                a.retreat_count == b.retreat_count &&
                a.dodge_reposition_count == b.dodge_reposition_count,
            "same seed must produce identical simulation metrics");
    require(a.safety_violations == 0,
            "standard match must have zero safety violations");
    require(a.tunnel_corridor_ticks > 0,
            "standard match must actually enter ally_tunnel_corridor");
    require(a.central_control_time_s > 60.0,
            "sentry must hold central zone for meaningful duration");
    require(a.first_capture_time_s > 0.0 && a.first_capture_time_s < 60.0,
            "opening capture must complete in early game");
    require(a.wall_time_ms < 1000.0,
            "single 300s match must run well under 1 second");
}

void test_red_blue_symmetry_equivalence()
{
    BattleSimulator sim;
    BattleSimConfig red_cfg;
    red_cfg.seed = 2027099;
    red_cfg.team_side = TeamSide::Red;
    red_cfg.scenario = SimScenarioKind::StandardMatch;

    BattleSimConfig blue_cfg = red_cfg;
    blue_cfg.team_side = TeamSide::Blue;

    const auto red = sim.run(red_cfg);
    const auto blue = sim.run(blue_cfg);

    require(red.safety_violations == 0 && blue.safety_violations == 0,
            "both red and blue sides must have zero safety violations");
    require(
        red.final_ally_control_degree == blue.final_ally_control_degree &&
            red.final_enemy_control_degree == blue.final_enemy_control_degree &&
            red.death_count == blue.death_count &&
            std::abs(red.central_control_time_s - blue.central_control_time_s) <
                1e-6,
        "180-deg mirrored blue team must match red team identically");
}

void test_specialized_scenarios()
{
    BattleSimulator sim;

    // 1. 隧道堵路必须触发绕外路并仍能占领中央区。
    BattleSimConfig tunnel_cfg;
    tunnel_cfg.seed = 202710;
    tunnel_cfg.scenario = SimScenarioKind::TunnelBlocked;
    const auto tunnel_m = sim.run(tunnel_cfg);
    require(tunnel_m.safety_violations == 0,
            "tunnel blocked scenario must keep zero safety violations");
    require(tunnel_m.tunnel_corridor_ticks >= 20,
            "tunnel blocked scenario must enter ally_tunnel_corridor before "
            "bypass");
    require(tunnel_m.tunnel_bypass_triggered,
            "blocked tunnel must trigger outer-route bypass");
    require(tunnel_m.first_capture_time_s > 0.0,
            "outer-route bypass must still capture central zone");

    // 2. 阵亡 -> 复活虚弱 -> 无敌回补给区解虚弱回满血闭环。
    BattleSimConfig weak_cfg;
    weak_cfg.seed = 202711;
    weak_cfg.scenario = SimScenarioKind::RespawnWeaknessCycle;
    const auto weak_m = sim.run(weak_cfg);
    require(weak_m.safety_violations == 0,
            "respawn weakness scenario must keep zero safety violations");
    require(weak_m.death_count >= 1 && weak_m.weakness_recoveries >= 1,
            "respawn cycle must complete RecoverWeakness at ally supply");

    // 3. 故障注入（1Hz/10Hz 断流、定位丢失、急停）必须零安全违规。
    BattleSimConfig fault_cfg;
    fault_cfg.seed = 202712;
    fault_cfg.scenario = SimScenarioKind::FaultInjection;
    const auto fault_m = sim.run(fault_cfg);
    require(fault_m.safety_violations == 0,
            "fault injection must keep zero safety violations");

    // 4. 残局最后 15 s 即使处于 27.5% 低血也拒绝执行撤退，优先死守中央区。
    BattleSimConfig endgame_cfg;
    endgame_cfg.seed = 202713;
    endgame_cfg.scenario = SimScenarioKind::EndgameSprint;
    const auto endgame_m = sim.run(endgame_cfg);
    require(endgame_m.safety_violations == 0,
            "endgame sprint must keep zero safety violations");
    require(endgame_m.retreat_count == 0,
            "endgame sprint must refuse Retreat skill even at 27.5% HP");
    require(endgame_m.endgame_central_ratio >= 0.50,
            "endgame sprint must hold central zone before any fatal hit");
}

void test_monte_carlo_batch_safety()
{
    BattleSimulator sim;
    BattleSimConfig cfg;
    cfg.seed = 2027200;
    cfg.scenario = SimScenarioKind::Heavy42mmPressure;

    const auto batch = sim.run_batch(cfg, 40);
    require(batch.matches == 40, "batch must run requested match count");
    require(batch.total_safety_violations == 0,
            "40-match Heavy42mm Monte Carlo must have zero safety violations");
    require(batch.mean_central_control_s > 40.0,
            "sentry must maintain meaningful central zone control under 42mm");
}

} // 匿名命名空间

int main()
{
    try {
        test_deterministic_reproducibility();
        test_red_blue_symmetry_equivalence();
        test_specialized_scenarios();
        test_monte_carlo_batch_safety();
        std::cout << "diesel_battle_sim_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_battle_sim_test: FAIL: " << error.what() << '\n';
        return 1;
    }
}

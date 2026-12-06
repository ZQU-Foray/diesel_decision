#include "diesel/decision/battle_sim.hpp"

#include <iomanip>
#include <iostream>
#include <string>

using namespace diesel::decision;

int main(int argc, char **argv)
{
    std::uint32_t matches = 20;
    if (argc >= 2) {
        try {
            matches = static_cast<std::uint32_t>(std::stoul(argv[1]));
        } catch (...) {
            std::cerr
                << "Usage: diesel_battle_sim_cli [matches_per_scenario]\n";
            return 1;
        }
    }

    BattleSimulator sim;
    const SimScenarioKind scenarios[] = {
        SimScenarioKind::StandardMatch,  SimScenarioKind::Heavy42mmPressure,
        SimScenarioKind::TunnelBlocked,  SimScenarioKind::EndgameSprint,
        SimScenarioKind::FaultInjection, SimScenarioKind::RespawnWeaknessCycle,
    };

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "=== Diesel RMUL 2027 3V3 BattleSim Benchmark (" << matches
              << " matches/scenario) ===\n";
    for (const auto kind : scenarios) {
        BattleSimConfig cfg;
        cfg.scenario = kind;
        cfg.seed = 202700;
        const auto s = sim.run_batch(cfg, matches);
        std::cout << sim_scenario_name(kind)
                  << " | win=" << (s.win_rate * 100.0) << "%"
                  << " | ctrl_diff=" << s.mean_control_diff
                  << " | ctrl_s=" << s.mean_central_control_s
                  << " | deaths=" << s.mean_deaths
                  << " | violations=" << s.total_safety_violations
                  << " | mean_us=" << s.mean_decision_us
                  << " | max_p99_us=" << s.max_p99_decision_us
                  << " | wall_ms=" << s.total_wall_time_ms << '\n';
    }
    return 0;
}

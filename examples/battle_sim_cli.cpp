#include "diesel/decision/battle_sim.hpp"
#include "diesel/decision/trace_logger.hpp"

#include <iomanip>
#include <iostream>
#include <optional>
#include <string>

using namespace diesel::decision;

namespace {

const char *scenario_cn_name(SimScenarioKind kind)
{
    switch (kind) {
    case SimScenarioKind::StandardMatch:
        return "常规对抗";
    case SimScenarioKind::Heavy42mmPressure:
        return "重装42mm高压压制";
    case SimScenarioKind::TunnelBlocked:
        return "开局隧道被堵";
    case SimScenarioKind::EndgameSprint:
        return "残局最后25秒抢控";
    case SimScenarioKind::FaultInjection:
        return "裁判断流与急停注入";
    case SimScenarioKind::RespawnWeaknessCycle:
        return "阵亡复活解虚弱闭环";
    }
    return "未知场景";
}

std::optional<SimScenarioKind> parse_scenario(const std::string &name)
{
    if (name == "StandardMatch" || name == "standard") {
        return SimScenarioKind::StandardMatch;
    }
    if (name == "Heavy42mmPressure" || name == "heavy") {
        return SimScenarioKind::Heavy42mmPressure;
    }
    if (name == "TunnelBlocked" || name == "tunnel") {
        return SimScenarioKind::TunnelBlocked;
    }
    if (name == "EndgameSprint" || name == "endgame") {
        return SimScenarioKind::EndgameSprint;
    }
    if (name == "FaultInjection" || name == "fault") {
        return SimScenarioKind::FaultInjection;
    }
    if (name == "RespawnWeaknessCycle" || name == "weak") {
        return SimScenarioKind::RespawnWeaknessCycle;
    }
    return std::nullopt;
}

void print_summary_line(const std::string &label,
                        const BattleSimBatchSummary &s)
{
    std::cout << label << " | 胜率=" << (s.win_rate * 100.0) << "%"
              << " | 控制度差=" << s.mean_control_diff
              << " | 控区=" << s.mean_central_control_s << "s"
              << " | 阵亡=" << s.mean_deaths
              << " | 独立安全预言机违规=" << s.total_safety_violations
              << " | 单帧=" << s.mean_decision_us << "us"
              << " | P99=" << s.max_p99_decision_us << "us"
              << " | 总耗时=" << s.total_wall_time_ms << "ms\n";
}

const char *build_mode_tag()
{
#ifdef NDEBUG
    return "Release(NDEBUG)";
#else
    return "Non-Release(未启用NDEBUG)";
#endif
}

void print_usage()
{
    std::cerr << "用法:\n"
              << "  diesel_battle_sim_cli [每场景局数]\n"
              << "  diesel_battle_sim_cli --compare [局数]\n"
              << "  diesel_battle_sim_cli --dump-trace <场景> <输出.jsonl> "
                 "[随机种子]\n"
              << "可选场景: standard | heavy | tunnel | endgame | fault | "
                 "weak\n";
}

} // 匿名命名空间

int main(int argc, char **argv)
{
    BattleSimulator sim;
    std::cout << std::fixed << std::setprecision(2);

    if (argc >= 2 && std::string(argv[1]) == "--compare") {
        std::uint32_t matches = 40;
        if (argc >= 3) {
            try {
                matches = static_cast<std::uint32_t>(std::stoul(argv[2]));
            } catch (...) {
                print_usage();
                return 1;
            }
        }
        std::cout << "=== 同种子策略消融对照：重装42mm高压压制（n=" << matches
                  << ", seed=202700, 构建=" << build_mode_tag()
                  << "；轻仿真仅作回归参考，不替代实图/Gazebo）===\n";
        BattleSimConfig full_cfg;
        full_cfg.scenario = SimScenarioKind::Heavy42mmPressure;
        full_cfg.seed = 202700;
        print_summary_line("完整M2.5（动态躲弹+节能滞回）",
                           sim.run_batch(full_cfg, matches));

        BattleSimConfig static_cfg = full_cfg;
        static_cfg.enable_dynamic_defend = false;
        print_summary_line("对照A（关闭动态躲弹，改静态轮换）",
                           sim.run_batch(static_cfg, matches));

        BattleSimConfig no_eco_hyst = full_cfg;
        no_eco_hyst.policy.buffer_energy_eco_exit_j =
            no_eco_hyst.policy.buffer_energy_eco_j;
        print_summary_line("对照B（关闭缓冲能量滞回）",
                           sim.run_batch(no_eco_hyst, matches));
        return 0;
    }

    if (argc >= 2 && std::string(argv[1]) == "--dump-trace") {
        if (argc < 4) {
            print_usage();
            return 1;
        }
        const auto kind = parse_scenario(argv[2]);
        if (!kind) {
            std::cerr << "未知场景名: " << argv[2] << '\n';
            print_usage();
            return 1;
        }
        BattleSimConfig cfg;
        cfg.scenario = *kind;
        cfg.seed = 202701;
        if (argc >= 5) {
            try {
                cfg.seed = std::stoull(argv[4]);
            } catch (...) {
                print_usage();
                return 1;
            }
        }
        DecisionTraceLogger logger(argv[3]);
        if (!logger.is_open()) {
            std::cerr << "无法写入黑匣子文件: " << argv[3] << '\n';
            return 1;
        }
        const auto metrics = sim.run(cfg, [&](const SimTickRecord &rec) {
            DecisionTraceEntry entry;
            entry.now_ms = rec.now_ms;
            entry.world_stamp_ms = rec.world.timestamp_ms;
            entry.central_zone_stamp_ms = rec.world.central_zone.timestamp_ms;
            entry.pose_stamp_ms = rec.world.pose_timestamp_ms;
            entry.world = rec.world;
            entry.mask = rec.mask;
            entry.candidate = rec.decision;
            entry.dispatched = rec.decision;
            entry.state = rec.state;
            logger.write(entry);
        });
        logger.close();
        std::cout << "已导出黑匣子日志: " << argv[3]
                  << " | 场景=" << scenario_cn_name(*kind)
                  << " | 总帧数=" << logger.written_count()
                  << " | 胜负=" << (metrics.ally_won ? "胜" : "负")
                  << " | 控区=" << metrics.central_control_time_s << "s"
                  << " | 安全违规=" << metrics.safety_violations << '\n';
        return 0;
    }

    std::uint32_t matches = 20;
    if (argc >= 2) {
        try {
            matches = static_cast<std::uint32_t>(std::stoul(argv[1]));
        } catch (...) {
            print_usage();
            return 1;
        }
    }

    const SimScenarioKind scenarios[] = {
        SimScenarioKind::StandardMatch,  SimScenarioKind::Heavy42mmPressure,
        SimScenarioKind::TunnelBlocked,  SimScenarioKind::EndgameSprint,
        SimScenarioKind::FaultInjection, SimScenarioKind::RespawnWeaknessCycle,
    };

    std::cout << "=== Diesel RMUL 2027 3V3 轻量对局仿真基准（每场景 n="
              << matches << ", seed=202700, 构建=" << build_mode_tag()
              << "）===\n";
    for (const auto kind : scenarios) {
        BattleSimConfig cfg;
        cfg.scenario = kind;
        cfg.seed = 202700;
        const std::string label = std::string(scenario_cn_name(kind)) + "(" +
                                  sim_scenario_name(kind) + ")";
        print_summary_line(label, sim.run_batch(cfg, matches));
    }
    return 0;
}

#include "../test/real_map_scenarios.hpp"

#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>

using namespace diesel::decision::real_map;

namespace {

void print_usage()
{
    std::cout
        << "用法: diesel_real_map_demo [选项]\n"
        << "  --tree <sentry_main.xml>        行为树主文件路径\n"
        << "  --nav-dir <diesel_navigation>   diesel_navigation 源码目录\n"
        << "  --dump-trace <1|2|3|4> <路径>   导出指定场景的 JSONL 黑匣子日志\n"
        << "                                  （可直接交由 "
           "scripts/analyze_trace.py 中文复盘）\n";
}

void print_report(const RealMapScenarioReport &r)
{
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "【场景 " << static_cast<int>(r.id) << "】" << r.zh_name
              << "\n"
              << "  用时=" << (static_cast<double>(r.duration_ms) / 1000.0)
              << "s | 帧数=" << r.ticks << " | 实走路程=" << r.travelled_m
              << "m | 终点=(" << r.final_x << ", " << r.final_y << ")\n"
              << "  实体墙碰撞=" << r.static_wall_collisions
              << " | 动态障碍碰撞=" << r.dynamic_obstacle_collisions
              << " | 最小实体墙净空=" << std::setprecision(3)
              << r.min_wall_clearance_m << "m\n"
              << std::setprecision(2)
              << "  A3隧道窗口命中=" << r.tunnel_a3_window_hits
              << " 帧 | 隧道禁陀螺违规="
              << r.align_straight_violations_in_tunnel << " | 出洞解锁小陀螺="
              << (r.spin_unlocked_after_tunnel_exit ? "是" : "否")
              << " | 绕外路最低Y=" << r.min_y_m << "m\n"
              << "  绕外路触发=" << (r.tunnel_bypass_triggered ? "是" : "否")
              << " | 后端关闭隧道=" << (r.backend_tunnel_disabled ? "是" : "否")
              << " | 占领完成=" << (r.opening_completed ? "是" : "否") << "\n";
    if (!r.defend_goals.empty()) {
        std::cout << "  动态防守选点（共 " << r.defend_goals.size()
                  << " 次，抵达 " << r.defend_reaches << " 次）：";
        for (std::size_t i = 0; i < r.defend_goals.size(); ++i) {
            const auto &g = r.defend_goals[i];
            if (i > 0) {
                std::cout << " -> ";
            }
            std::cout << "(" << g.x << "," << g.y
                      << ",距动态障碍=" << g.min_dynamic_dist_m << "m)";
        }
        std::cout << "\n";
    }
}

} // 匿名命名空间

int main(int argc, char **argv)
{
#ifdef DIESEL_DEFAULT_TREE_FILE
    std::string tree_file = DIESEL_DEFAULT_TREE_FILE;
#else
    std::string tree_file;
#endif
#ifdef DIESEL_DEFAULT_NAV_DIR
    std::string nav_dir = DIESEL_DEFAULT_NAV_DIR;
#else
    std::string nav_dir;
#endif
    int dump_scenario = 0;
    std::string dump_path;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            print_usage();
            return 0;
        }
        if (arg == "--tree" && i + 1 < argc) {
            tree_file = argv[++i];
        } else if (arg == "--nav-dir" && i + 1 < argc) {
            nav_dir = argv[++i];
        } else if (arg == "--dump-trace" && i + 2 < argc) {
            dump_scenario = std::atoi(argv[++i]);
            dump_path = argv[++i];
        } else {
            std::cerr << "未知参数: " << arg << "\n";
            print_usage();
            return 2;
        }
    }

    if (tree_file.empty() || nav_dir.empty()) {
        std::cerr << "缺少 --tree 或 --nav-dir 路径\n";
        print_usage();
        return 2;
    }

    try {
        const RealMapAssets assets = load_official_rmul2027_assets(nav_dir);
        std::cout << "=== Diesel RMUL 2027 官方 STEP 地图全链路闭环实测（"
                  << assets.grid.width() << "x" << assets.grid.height() << " @ "
                  << assets.grid.resolution() << " m/格）===\n";

        const RealMapScenarioId scenarios[] = {
            RealMapScenarioId::RedOpeningTunnel,
            RealMapScenarioId::BlueOpeningTunnel,
            RealMapScenarioId::TunnelBlockedOuterBypass,
            RealMapScenarioId::CentralDefendDynamicObstacle};
        for (const auto id : scenarios) {
            const std::string trace_out =
                (static_cast<int>(id) == dump_scenario) ? dump_path : "";
            const auto rep =
                run_real_map_scenario(id, assets, tree_file, trace_out);
            print_report(rep);
            if (!trace_out.empty()) {
                std::cout << "  -> 已导出黑匣子日志：" << trace_out << "\n";
            }
        }
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "运行失败: " << error.what() << "\n";
        return 1;
    }
}

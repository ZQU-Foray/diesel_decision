#include "real_map_scenarios.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace diesel::decision;
using namespace diesel::decision::real_map;

namespace {

void require(bool condition, const std::string &message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void verify_red_opening_tunnel(const RealMapAssets &assets,
                               const std::string &tree_file)
{
    const auto r = run_real_map_scenario(RealMapScenarioId::RedOpeningTunnel,
                                         assets, tree_file);
    require(r.reached_central_zone, "红方开局未到达中央区");
    require(r.opening_completed, "红方开局未完成占领确认并切入驻守");
    require(r.tunnel_a3_window_hits > 0,
            "红方开局轨迹未命中官方 A3 上隧道验收窗口");
    require(r.tunnel_corridor_ticks > 0, "红方开局未触发隧道走廊状态估计");
    require(r.align_straight_violations_in_tunnel == 0,
            "红方在隧道走廊内存在未切 AlignStraight 的违规帧");
    require(r.spin_unlocked_after_tunnel_exit,
            "红方驶出隧道进入中央区后未解锁 SpinVariable");
    require(r.static_wall_collisions == 0, "红方穿隧道发生实体墙碰撞");
    require(r.min_wall_clearance_m >= 0.18,
            "红方穿隧道最小实体墙净空过低 (< 0.18 m)");
}

void verify_blue_opening_tunnel(const RealMapAssets &assets,
                                const std::string &tree_file)
{
    const auto r = run_real_map_scenario(RealMapScenarioId::BlueOpeningTunnel,
                                         assets, tree_file);
    require(r.reached_central_zone, "蓝方 180° 镜像开局未到达中央区");
    require(r.opening_completed, "蓝方开局未完成占领确认并切入驻守");
    require(r.tunnel_a3_window_hits > 0,
            "蓝方开局轨迹未命中官方 A3 下隧道镜像验收窗口");
    require(r.tunnel_corridor_ticks > 0, "蓝方开局未触发镜像隧道走廊状态估计");
    require(r.align_straight_violations_in_tunnel == 0,
            "蓝方在镜像隧道走廊内存在未切 AlignStraight 的违规帧");
    require(r.spin_unlocked_after_tunnel_exit,
            "蓝方驶出下隧道进入中央区后未解锁 SpinVariable");
    require(r.static_wall_collisions == 0, "蓝方穿下隧道发生实体墙碰撞");
    require(r.min_wall_clearance_m >= 0.18,
            "蓝方穿下隧道最小实体墙净空过低 (< 0.18 m)");
}

void verify_tunnel_blocked_outer_bypass(const RealMapAssets &assets,
                                        const std::string &tree_file)
{
    const auto r = run_real_map_scenario(
        RealMapScenarioId::TunnelBlockedOuterBypass, assets, tree_file);
    require(r.tunnel_bypass_triggered,
            "隧道出口被动态障碍堵死后未触发 FailureRecovery 绕外路");
    require(r.backend_tunnel_disabled,
            "触发绕外路后未同步关闭 DieselNavigationBackend 隧道强制通行区");
    require(r.reached_central_zone && r.opening_completed,
            "绕外路后未成功抵达并占领中央区");
    require(r.tunnel_a3_window_hits == 0,
            "隧道被封堵绕外路期间轨迹不应穿越上隧道 A3 窗口");
    require(r.min_y_m < 2.8,
            "轨迹未从红方高地南侧外路 (y < 2.8 m) 绕行，疑似穿透障碍");
    require(r.static_wall_collisions == 0, "绕外路发生实体墙碰撞");
    require(r.dynamic_obstacle_collisions == 0, "绕外路与封堵动态障碍发生碰撞");
    require(r.min_wall_clearance_m >= 0.18,
            "绕外路最小实体墙净空过低 (< 0.18 m)");
}

void verify_central_defend_dynamic_obstacle(const RealMapAssets &assets,
                                            const std::string &tree_file)
{
    const auto r = run_real_map_scenario(
        RealMapScenarioId::CentralDefendDynamicObstacle, assets, tree_file);
    require(r.defend_ticks > 100, "中央区防守持续帧数不足");
    require(r.defend_goals.size() >= 2,
            "动态防守评分器未在驻守与受击后生成多点换位目标");
    require(r.defend_reaches >= 1, "真实导航引擎未抵达动态选出的防守点");
    require(r.travelled_m >= 0.45, "中央区动态换点实际位移不足");
    require(r.spin_ticks > 0, "中央区防守期间未开启 SpinVariable");
    require(r.burst_fire_ticks > 0, "面对 1 号重装 42mm 施压未触发 BurstFull");
    require(r.static_wall_collisions == 0, "中央区换点发生实体墙碰撞");
    require(r.dynamic_obstacle_collisions == 0,
            "中央区换点与敌方动态障碍发生碰撞");

    for (const auto &g : r.defend_goals) {
        const double dist_center = std::hypot(g.x - 6.0, g.y - 4.0);
        require(dist_center <= 1.2 + 1e-6,
                "动态防守目标超出中央区可驻守半径 1.2 m");
        require(!g.lethal_in_query, "动态防守目标落入真实膨胀代价图致死格");
        // 动态障碍半径 0.28 m + 车体膨胀 0.32 m = 0.60 m，留 0.03 m
        // 栅格量化余量。
        require(g.min_dynamic_dist_m >= 0.57,
                "动态防守目标侵入动态障碍膨胀安全半径");
    }
}

} // 匿名命名空间

int main(int argc, char **argv)
{
    if (argc < 3) {
        std::cerr << "用法: diesel_real_map_integration_test <sentry_main.xml> "
                     "<diesel_navigation 源码目录>\n";
        return 2;
    }
    try {
        const std::string tree_file = argv[1];
        const std::string nav_dir = argv[2];
        const RealMapAssets assets = load_official_rmul2027_assets(nav_dir);

        verify_red_opening_tunnel(assets, tree_file);
        verify_blue_opening_tunnel(assets, tree_file);
        verify_tunnel_blocked_outer_bypass(assets, tree_file);
        verify_central_defend_dynamic_obstacle(assets, tree_file);

        std::cout << "diesel_real_map_integration_test: PASS (4/4 真实 RMUL "
                     "2027 STEP 地图全链路场景通过)\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_real_map_integration_test: FAIL: " << error.what()
                  << '\n';
        return 1;
    }
}

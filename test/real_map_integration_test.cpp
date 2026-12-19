#include "real_map_scenarios.hpp"

#include "diesel/decision/local_costmap_query.hpp"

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

void verify_local_costmap_query_on_real_step_map(const RealMapAssets &assets)
{
    OccupancyGrid2D grid;
    grid.width = assets.grid.width();
    grid.height = assets.grid.height();
    grid.resolution_m = assets.grid.resolution();
    grid.origin_x_m = assets.grid.origin().x;
    grid.origin_y_m = assets.grid.origin().y;
    grid.cells.resize(static_cast<std::size_t>(grid.width) *
                      static_cast<std::size_t>(grid.height));
    for (int iy = 0; iy < grid.height; ++iy) {
        for (int ix = 0; ix < grid.width; ++ix) {
            const std::uint8_t c = assets.grid.cost_at(ix, iy);
            std::int8_t occ = 0;
            if (c == diesel::nav::kCostUnknown) {
                occ = -1;
            } else if (c == diesel::nav::kCostLethal) {
                occ = 100;
            }
            grid.cells[static_cast<std::size_t>(iy) *
                           static_cast<std::size_t>(grid.width) +
                       static_cast<std::size_t>(ix)] = occ;
        }
    }

    LocalCostmapConfig cfg;
    cfg.robot_radius_m = assets.params.engine.robot_radius;
    cfg.inflation_radius_m =
        cfg.robot_radius_m * std::max(1.2, assets.params.engine.inflation_span);
    LocalCostmapQuery costmap(cfg);
    require(costmap.set_static_grid(grid),
            "官方 rmul_2027.pgm 栅格载入 LocalCostmapQuery 失败");

    // 红方官方出生点 (1.25, 6.75) 与中央区中心 (6.00, 4.00) 必须可通行；
    // 地图外部区域必须严格 fail-closed。
    const auto spawn_cell = costmap.query(1.25, 6.75, 1000);
    require(spawn_cell.valid && !spawn_cell.lethal,
            "真实 STEP 地图红方出生点在 LocalCostmapQuery 中应可通行");
    const auto center_cell = costmap.query(6.00, 4.00, 1000);
    require(center_cell.valid && !center_cell.lethal,
            "真实 STEP 地图中央区中心在 LocalCostmapQuery 中应可通行");
    require(!costmap.query(-1.0, 4.0, 1000).valid,
            "真实 STEP 地图越界查询必须 fail-closed");

    // 在中央区东侧动态占位 (6.50, 4.00, r=0.28 m)，验证无 NavEngine 下
    // DefendPointScorer 直接经 LocalCostmapQuery 选出无碰撞安全防守点。
    require(costmap.update_dynamic_obstacles(
                {DynamicObstacleCircle{6.50, 4.00, 0.28}}, 1000),
            "真实 STEP 地图动态障碍注入失败");
    WorldSnapshot w;
    w.valid = true;
    w.timestamp_ms = 1100;
    w.match_phase = MatchPhase::Running;
    w.robot_life_state = RobotLifeState::Alive;
    w.hp_ratio = 1.0;
    w.ammo = 750;
    w.navigation_available = true;
    w.hardware.robot_id = 7;
    w.hardware.team_side = TeamSide::Red;
    w.pose_valid = true;
    w.pose_timestamp_ms = 1100;
    w.robot_pose = NavigationGoal{"map", 6.00, 4.00, 0.0};

    DecisionConfig policy;
    policy.central_zone_center = {"map", 6.00, 4.00, 0.0};
    policy.central_zone_radius_m = 1.20;

    DefendPointScorer scorer;
    const auto best = scorer.select(
        w, policy, {{"map", 6.50, 4.00, 0.0}, {"map", 5.50, 4.00, 0.0}},
        std::nullopt, true, costmap.make_cost_query(1100));
    require(
        best.valid,
        "无 NavEngine 时 LocalCostmapQuery + DefendPointScorer 应选出安全点");
    require(std::hypot(best.map_goal.x - 6.50, best.map_goal.y - 4.00) >=
                cfg.robot_radius_m + 0.28 - 1e-6,
            "LocalCostmapQuery 选出的防守点侵入了真实地图动态障碍安全半径");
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
        verify_local_costmap_query_on_real_step_map(assets);

        std::cout << "diesel_real_map_integration_test: PASS (4 场景 + "
                     "LocalCostmapQuery 真实 RMUL 2027 STEP 地图验收通过)\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_real_map_integration_test: FAIL: " << error.what()
                  << '\n';
        return 1;
    }
}

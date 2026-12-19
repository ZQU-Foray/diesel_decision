#include "diesel/decision/local_costmap_query.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

using namespace diesel::decision;

namespace {

void require(bool condition, const char *message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

OccupancyGrid2D make_free_grid(int width, int height, double resolution_m,
                               double origin_x_m = 0.0, double origin_y_m = 0.0)
{
    OccupancyGrid2D grid;
    grid.width = width;
    grid.height = height;
    grid.resolution_m = resolution_m;
    grid.origin_x_m = origin_x_m;
    grid.origin_y_m = origin_y_m;
    grid.cells.assign(
        static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0);
    return grid;
}

void set_cell(OccupancyGrid2D &grid, int ix, int iy, std::int8_t value)
{
    grid.cells[static_cast<std::size_t>(iy) *
                   static_cast<std::size_t>(grid.width) +
               static_cast<std::size_t>(ix)] = value;
}

void test_fail_closed_without_map_oob_nan_and_invalid_config()
{
    LocalCostmapQuery uninit;
    require(!uninit.has_static_grid(), "must start without static grid");
    const auto empty_cell = uninit.query(2.0, 2.0, 1000);
    require(!empty_cell.valid && empty_cell.lethal &&
                empty_cell.normalized_cost >= 1.0,
            "uninitialized costmap must fail-closed");

    LocalCostmapConfig bad_cfg;
    bad_cfg.robot_radius_m = 0.50;
    bad_cfg.inflation_radius_m = 0.30; // 小于车体半径，非法。
    LocalCostmapQuery bad_query(bad_cfg);
    require(!bad_query.config_valid(),
            "inflation < robot_radius must mark config invalid");
    auto g = make_free_grid(40, 40, 0.1);
    require(!bad_query.set_static_grid(g),
            "invalid config must reject set_static_grid");

    LocalCostmapQuery q;
    require(q.set_static_grid(g), "valid grid must load");
    require(!q.set_config(bad_cfg) && q.has_static_grid(),
            "invalid set_config must fail without destroying valid grid");

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    require(!q.query(nan, 1.0, 1000).valid && q.query(nan, 1.0, 1000).lethal,
            "NaN query must fail-closed");
    require(!q.query(1.0, inf, 1000).valid && q.query(1.0, inf, 1000).lethal,
            "Inf query must fail-closed");
    require(!q.query(-0.01, 1.0, 1000).valid &&
                q.query(-0.01, 1.0, 1000).lethal,
            "negative out-of-bounds query must fail-closed");
    require(!q.query(4.01, 1.0, 1000).valid && q.query(4.01, 1.0, 1000).lethal,
            "upper out-of-bounds query must fail-closed");
    require(!q.query(1e30, 1.0, 1000).valid,
            "huge out-of-bounds query must not overflow int cast");

    q.invalidate_static_grid();
    require(!q.has_static_grid() && !q.query(2.0, 2.0, 1000).valid,
            "invalidate_static_grid must restore fail-closed state");
}

void test_static_inflation_and_unknown_cells()
{
    LocalCostmapConfig cfg;
    cfg.robot_radius_m = 0.30;
    cfg.inflation_radius_m = 0.60;
    cfg.cost_scaling_factor = 3.0;
    cfg.lethal_occupancy_threshold = 65;

    // 4 m × 4 m，分辨率 0.05 m（80 × 80）。
    auto grid = make_free_grid(80, 80, 0.05);
    // 在 (2.025, 2.025) 对应格 (40, 40) 放置单个致死障碍。
    set_cell(grid, 40, 40, 100);
    // 在 (0.525, 0.525) 对应格 (10, 10) 放置未知格 (-1)。
    set_cell(grid, 10, 10, -1);

    LocalCostmapQuery q(cfg);
    require(q.set_static_grid(grid),
            "grid with obstacle and unknown must load");

    // 1. 致死格本体及其 0.30 m 车体膨胀内均应 lethal=true。
    const auto hit_obs = q.query(2.025, 2.025, 1000);
    require(hit_obs.valid && hit_obs.lethal && hit_obs.normalized_cost >= 1.0,
            "obstacle cell must be lethal");
    const auto inside_robot = q.query(2.275, 2.025, 1000); // 距障碍 0.25 m
    require(inside_robot.valid && inside_robot.lethal,
            "cell within robot_radius must be inflated lethal");

    // 2. 膨胀衰减带（0.30 m < d < 0.60 m）应严格单调递减且非致死。
    const auto near_wall = q.query(2.425, 2.025, 1000); // d = 0.40 m
    const auto mid_wall = q.query(2.525, 2.025, 1000);  // d = 0.50 m
    const auto far_free = q.query(2.725, 2.025, 1000);  // d = 0.70 m
    require(near_wall.valid && !near_wall.lethal &&
                near_wall.normalized_cost > 0.0 &&
                near_wall.normalized_cost < 1.0,
            "0.40m cell must have finite positive inflation cost");
    require(mid_wall.valid && !mid_wall.lethal &&
                mid_wall.normalized_cost > 0.0 &&
                mid_wall.normalized_cost < near_wall.normalized_cost,
            "inflation cost must strictly decrease with distance");
    require(far_free.valid && !far_free.lethal &&
                std::abs(far_free.normalized_cost) < 1e-9,
            "cell beyond inflation_radius must have zero cost");

    // 3. 未知格本体必须 fail-closed（valid=false, lethal=true），
    //    且其车体半径内的邻居同样按 CM-5 规则膨胀为不可通行。
    const auto unk = q.query(0.525, 0.525, 1000);
    require(!unk.valid && unk.lethal, "unknown cell (-1) must fail-closed");
    const auto near_unk = q.query(0.725, 0.525, 1000); // 距未知格 0.20 m
    require(
        near_unk.valid && near_unk.lethal,
        "free cell within robot_radius of unknown cell must inflate lethal");

    // 4. 在线调大车体半径必须立即重算静态膨胀场。
    cfg.robot_radius_m = 0.45;
    cfg.inflation_radius_m = 0.70;
    require(q.set_config(cfg), "valid updated config must rebuild inflation");
    require(q.query(2.425, 2.025, 1000).lethal,
            "0.40m cell must become lethal after robot_radius grows to 0.45m");
}

void test_dynamic_obstacles_ttl_empty_clear_and_duplicate_stamp()
{
    LocalCostmapConfig cfg;
    cfg.robot_radius_m = 0.32;
    cfg.inflation_radius_m = 0.60;
    cfg.dynamic_obstacle_ttl_ms = 500;

    auto grid = make_free_grid(240, 160, 0.05); // 12 m × 8 m 空旷图。
    LocalCostmapQuery q(cfg);
    require(q.set_static_grid(grid), "free 12x8 grid must load");
    require(!q.dynamic_obstacles_fresh(1000),
            "no dynamic snapshot yet must report not fresh");

    // 1. 注入位于 (6.0, 4.0)、盒尺寸 0.60 × 0.50（外接半径 0.30 m）的动态障碍。
    const auto obs = DynamicObstacleCircle::from_box(6.0, 4.0, 0.60, 0.50);
    require(std::abs(obs.radius_m - 0.30) < 1e-9,
            "from_box must take half of max(sx, sy)");
    require(q.update_dynamic_obstacles({obs}, 1000),
            "first dynamic snapshot must be accepted");
    require(q.dynamic_obstacles_fresh(1000) &&
                q.active_dynamic_obstacle_count(1000) == 1,
            "fresh dynamic snapshot must be active");

    // 距障碍中心 0.50 m -> 距表面 0.20 m <= 0.32 m -> 致死。
    const auto blocked = q.query(6.50, 4.0, 1200);
    require(blocked.valid && blocked.lethal,
            "point within obstacle radius + robot_radius must be lethal");
    // 距障碍中心 0.75 m -> 距表面 0.45 m ∈ (0.32, 0.60) -> 膨胀非零代价。
    const auto inflated = q.query(6.75, 4.0, 1200);
    require(inflated.valid && !inflated.lethal &&
                inflated.normalized_cost > 0.0,
            "point in dynamic inflation band must carry positive cost");
    // 距障碍中心 1.00 m -> 距表面 0.70 m > 0.60 m -> 0 代价自由格。
    const auto clear = q.query(7.00, 4.0, 1200);
    require(clear.valid && !clear.lethal &&
                std::abs(clear.normalized_cost) < 1e-9,
            "point beyond dynamic inflation radius must be free");

    // 2. 重复时间戳与乱序旧时间戳必须被拒收，且绝不能延长 TTL。
    require(!q.update_dynamic_obstacles({obs}, 1000),
            "duplicate stamp must be rejected");
    require(!q.update_dynamic_obstacles({obs}, 900),
            "out-of-order older stamp must be rejected");
    // 损坏快照（含负尺寸 / NaN）必须整帧拒收且不破坏原有效快照。
    const auto bad_obs = DynamicObstacleCircle::from_box(6.0, 4.0, -0.2, 0.5);
    require(!q.update_dynamic_obstacles({bad_obs}, 1100),
            "negative box size snapshot must be rejected");
    require(q.dynamic_obstacles_fresh(1500) && q.query(6.50, 4.0, 1500).lethal,
            "exact TTL boundary (500 ms) must still be fresh and active");

    // 3. 超过 500 ms TTL（now = 1501 ms）或未来时间戳（now < stamp）：
    //    过期/异常时间戳不得标记新鲜且不得残留鬼墙。
    require(!q.dynamic_obstacles_fresh(999) &&
                q.active_dynamic_obstacle_count(999) == 0,
            "future dynamic obstacle stamp (now < stamp) must not be fresh");
    require(!q.dynamic_obstacles_fresh(1501) &&
                q.active_dynamic_obstacle_count(1501) == 0,
            "snapshot beyond 500ms TTL must report not fresh and 0 active");
    const auto after_ttl = q.query(6.50, 4.0, 1501);
    require(after_ttl.valid && !after_ttl.lethal &&
                std::abs(after_ttl.normalized_cost) < 1e-9,
            "expired dynamic obstacle must not leave ghost wall");

    // 4. 整帧覆盖无历史残留：障碍移至 (4.0, 4.0) 后，旧 (6.0, 4.0)
    // 立即恢复自由。
    require(q.update_dynamic_obstacles({DynamicObstacleCircle{4.0, 4.0, 0.30}},
                                       1600),
            "newer timestamp snapshot must replace previous obstacles");
    require(!q.query(6.0, 4.0, 1650).lethal && q.query(4.0, 4.0, 1650).lethal,
            "replacement snapshot must leave zero residue at old position");

    // 5. 空数组快照立即清空并刷新新鲜状态（dynamic_obstacles_fresh == true,
    // count == 0）。
    require(q.update_dynamic_obstacles({}, 1700),
            "empty snapshot with newer stamp must clear obstacles");
    require(
        q.dynamic_obstacles_fresh(1750) &&
            q.active_dynamic_obstacle_count(1750) == 0,
        "empty snapshot must keep channel fresh with zero active obstacles");
    require(!q.query(4.0, 4.0, 1750).lethal,
            "empty snapshot must clear previous dynamic obstacle immediately");
}

void test_defend_point_scorer_integration()
{
    LocalCostmapConfig cfg;
    cfg.robot_radius_m = 0.32;
    cfg.inflation_radius_m = 0.58;
    cfg.dynamic_obstacle_ttl_ms = 500;

    auto grid = make_free_grid(240, 160, 0.05);
    LocalCostmapQuery costmap(cfg);
    require(costmap.set_static_grid(grid), "12x8 grid must load");
    // 在中央区圆心 (6.0, 4.0) 与西侧 (5.4, 4.0) 放置两个动态敌车占位。
    require(costmap.update_dynamic_obstacles(
                {DynamicObstacleCircle{6.0, 4.0, 0.30},
                 DynamicObstacleCircle{5.4, 4.0, 0.30}},
                2000),
            "dynamic obstacles must update");

    WorldSnapshot w;
    w.valid = true;
    w.timestamp_ms = 2100;
    w.match_phase = MatchPhase::Running;
    w.robot_life_state = RobotLifeState::Alive;
    w.hp_ratio = 1.0;
    w.ammo = 500;
    w.navigation_available = true;
    w.hardware.robot_id = 7;
    w.hardware.team_side = TeamSide::Red;
    w.pose_valid = true;
    w.pose_timestamp_ms = 2100;
    w.robot_pose = NavigationGoal{"map", 6.6, 4.0, 0.0};

    DecisionConfig policy;
    policy.central_zone_center = {"map", 6.0, 4.0, 0.0};
    policy.central_zone_radius_m = 1.2;

    DefendScorerConfig scorer_cfg;
    scorer_cfg.enable_ring_sampling = true;
    const std::vector<NavigationGoal> static_pts = {
        {"map", 5.4, 4.0, 0.0}, // 被动态障碍占据
        {"map", 6.0, 4.0, 0.0}, // 被动态障碍占据
        {"map", 6.8, 4.0, 0.0}, // 可达安全点
    };

    DefendPointScorer scorer;
    const auto best = scorer.select(w, policy, static_pts, std::nullopt, false,
                                    costmap.make_cost_query(2100), scorer_cfg);
    require(best.valid,
            "DefendPointScorer must find free point around dynamic obstacles");
    require(std::hypot(best.map_goal.x - 6.0, best.map_goal.y - 4.0) > 0.62 &&
                std::hypot(best.map_goal.x - 5.4, best.map_goal.y - 4.0) > 0.62,
            "selected defend goal must stay clear of both dynamic obstacles + "
            "robot_radius");
}

} // 匿名命名空间

int main()
{
    try {
        test_fail_closed_without_map_oob_nan_and_invalid_config();
        test_static_inflation_and_unknown_cells();
        test_dynamic_obstacles_ttl_empty_clear_and_duplicate_stamp();
        test_defend_point_scorer_integration();
        std::cout << "diesel_local_costmap_query_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_local_costmap_query_test: FAIL: " << error.what()
                  << '\n';
        return 1;
    }
}

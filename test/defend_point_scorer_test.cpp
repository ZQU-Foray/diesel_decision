#include "diesel/decision/defend_point_scorer.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace diesel::decision;

namespace {

void require(bool condition, const char *message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

WorldSnapshot base_world()
{
    WorldSnapshot w;
    w.valid = true;
    w.timestamp_ms = 1000;
    w.match_phase = MatchPhase::Running;
    w.robot_life_state = RobotLifeState::Alive;
    w.hp_ratio = 1.0;
    w.ammo = 500;
    w.navigation_available = true;
    w.hardware.robot_id = 7;
    w.hardware.team_side = TeamSide::Red;
    w.pose_valid = true;
    w.pose_timestamp_ms = 1000;
    w.robot_pose = NavigationGoal{"map", 6.0, 4.0, 0.0};
    return w;
}

void test_obstacle_and_inflation_filtering()
{
    DefendPointScorer scorer;
    DecisionConfig policy;
    policy.central_zone_center = {"map", 6.0, 4.0, 0.0};
    policy.central_zone_radius_m = 1.2;

    const std::vector<NavigationGoal> static_pts = {
        {"map", 5.4, 4.0, 0.0}, // 致死障碍
        {"map", 6.6, 4.0, 0.0}, // 高膨胀代价
        {"map", 6.0, 3.4, 0.0}, // 低代价安全区
    };
    DefendScorerConfig cfg;
    cfg.enable_ring_sampling = false;

    const CostQuery query = [](double x, double y) {
        if (std::hypot(x - 5.4, y - 4.0) < 0.2 ||
            std::hypot(x - 6.0, y - 4.0) < 0.2) {
            return MapCellCost{true, 1.0, true};
        }
        if (std::hypot(x - 6.6, y - 4.0) < 0.2) {
            return MapCellCost{true, 0.6, false};
        }
        return MapCellCost{true, 0.0, false};
    };

    const auto best = scorer.select(base_world(), policy, static_pts,
                                    std::nullopt, false, query, cfg);
    require(best.valid, "must select a valid passable defend point");
    require(
        std::abs(best.canonical_goal.x - 6.0) < 1e-6 &&
            std::abs(best.canonical_goal.y - 3.4) < 1e-6,
        "must reject lethal center/left and prefer zero-cost over inflated");

    // 全部候选被地图封死时必须安全返回 valid=false。
    const CostQuery all_blocked = [](double, double) {
        return MapCellCost{true, 1.0, true};
    };
    const auto none = scorer.select(base_world(), policy, static_pts,
                                    std::nullopt, false, all_blocked, cfg);
    require(!none.valid, "all-lethal map must return invalid candidate");

    // 默认构造的 MapCellCost 必须 fail-closed（valid=false, lethal=true），
    // 地图查询失败返回默认结构时绝不能当作自由格放行。
    const MapCellCost default_cell{};
    require(!default_cell.valid && default_cell.lethal,
            "default MapCellCost must fail-closed");
    const CostQuery unavailable_map = [](double, double) {
        return MapCellCost{};
    };
    const auto unavail =
        scorer.select(base_world(), policy, static_pts, std::nullopt, false,
                      unavailable_map, cfg);
    require(!unavail.valid,
            "unavailable map query must reject candidates fail-closed");
}

void test_42mm_lateral_evasion()
{
    DefendPointScorer scorer;
    DecisionConfig policy;
    policy.central_zone_center = {"map", 6.0, 4.0, 0.0};
    policy.central_zone_radius_m = 1.2;

    // 敌方 42mm 在正东方向 (9.0, 4.0)，机器人在中心 (6.0, 4.0) 受击换点：
    // 相对来袭方向的切向横移点 (6.0, 4.66 / 3.34) 应显著优于前后直退点 (5.34
    // / 6.66, 4.0)。
    WorldSnapshot w = base_world();
    w.derived.under_fire = true;
    w.enemy_visible = true;
    w.enemy_confirmed = true;
    w.target_goal = NavigationGoal{"map", 9.0, 4.0, 0.0};

    DefendScorerConfig cfg;
    cfg.enable_ring_sampling = false;
    const std::vector<NavigationGoal> pts = {
        {"map", 6.0, 4.0, 0.0},  // 原地
        {"map", 5.35, 4.0, 0.0}, // 沿弹道直退
        {"map", 6.65, 4.0, 0.0}, // 迎弹道直冲
        {"map", 6.0, 4.65, 0.0}, // 垂直切向横移
    };
    const auto best = scorer.select(
        w, policy, pts, NavigationGoal{"map", 6.0, 4.0, 0.0}, true, {}, cfg);
    require(best.valid, "lateral dodge must find valid goal");
    require(std::abs(best.canonical_goal.x - 6.0) < 1e-6 &&
                std::abs(best.canonical_goal.y - 4.65) < 1e-6,
            "42mm threat from east must prefer north/south lateral evasion");
}

void test_armor_hurt_bearing_without_enemy_vision()
{
    DefendPointScorer scorer;
    DecisionConfig policy;
    policy.central_zone_center = {"map", 6.0, 4.0, 0.0};
    policy.central_zone_radius_m = 1.2;

    // 视觉未锁到敌车，但 0 号前装甲受击（yaw=0 -> 来袭方向正东），应横移至 y
    // 方向。
    WorldSnapshot w = base_world();
    w.derived.under_fire = true;
    w.derived.last_hurt_armor_id = 0;

    DefendScorerConfig cfg;
    cfg.enable_ring_sampling = false;
    const std::vector<NavigationGoal> pts = {
        {"map", 5.3, 4.0, 0.0},
        {"map", 6.0, 3.3, 0.0},
    };
    const auto best = scorer.select(
        w, policy, pts, NavigationGoal{"map", 6.0, 4.0, 0.0}, true, {}, cfg);
    require(best.valid && std::abs(best.canonical_goal.y - 3.3) < 1e-6,
            "front armor hurt without vision must still dodge laterally");
}

void test_blue_side_mirroring_and_stability()
{
    DefendPointScorer scorer;
    DecisionConfig policy;
    policy.field_length_m = 12.0;
    policy.field_width_m = 8.0;
    policy.central_zone_center = {"map", 6.0, 4.0, 0.0};
    policy.central_zone_radius_m = 1.2;

    // 蓝方（robot_id=107）：红方标准点 (5.5, 4.0) 映射到真实地图 (6.5, 4.0)。
    // 若真实地图封锁 (6.5, 4.0)，蓝方必须排除红方点 (5.5, 4.0) 而选
    // (6.5, 4.0)->真实 (5.5, 4.0)。
    WorldSnapshot w = base_world();
    w.hardware.robot_id = 107;
    w.hardware.team_side = TeamSide::Blue;

    DefendScorerConfig cfg;
    cfg.enable_ring_sampling = false;
    const std::vector<NavigationGoal> pts = {
        {"map", 5.5, 4.0, 0.0},
        {"map", 6.5, 4.0, 0.0},
    };
    const CostQuery real_map = [](double mx, double my) {
        if (mx <= 6.1 && std::abs(my - 4.0) < 0.2 && mx >= 5.9) {
            return MapCellCost{true, 1.0, true};
        }
        if (mx > 6.3) {
            return MapCellCost{true, 1.0, true};
        }
        return MapCellCost{true, 0.0, false};
    };

    const auto best =
        scorer.select(w, policy, pts, std::nullopt, false, real_map, cfg);
    require(best.valid, "blue team must find mirrored free point");
    require(std::abs(best.canonical_goal.x - 6.5) < 1e-6,
            "blue team must pick canonical (6.5,4.0) whose map coord is 5.5");
    require(std::abs(best.map_goal.x - 5.5) < 1e-6,
            "blue team map_goal must be mirrored to real map x=5.5");

    // 非换点期保持上次点位不抖动。
    const auto stay = scorer.select(
        w, policy, pts, NavigationGoal{"map", 6.5, 4.0, 0.0}, false, {}, cfg);
    require(stay.valid && std::abs(stay.canonical_goal.x - 6.5) < 1e-6,
            "non-shift tick must keep previous defend goal via hysteresis");
}

void test_enemy_velocity_lookahead_symmetry_and_nan_fallback()
{
    DefendPointScorer scorer;
    DecisionConfig policy;
    policy.field_length_m = 12.0;
    policy.field_width_m = 8.0;
    policy.central_zone_center = {"map", 6.0, 4.0, 0.0};
    policy.central_zone_radius_m = 1.2;

    DefendScorerConfig cfg;
    cfg.enable_ring_sampling = false;
    cfg.enemy_velocity_lookahead_s = 0.50;

    // 敌车位于 (7.5, 4.0) 且高速向北机动 (vx=0, vy=+4.0 m/s)：
    // 0.5 s 后预测位于 (7.5, 6.0)（东北方向），相对 (6.0, 4.0)
    // 切向更接近东南/西北， 相比静止时纯正东来袭应显著提高 (6.5, 3.5)
    // 东南横移相对 (6.0, 4.7) 的得分。
    const std::vector<NavigationGoal> pts = {
        {"map", 6.5, 3.5, 0.0}, // 东南切向
        {"map", 6.5, 4.5, 0.0}, // 东北（迎向敌方预测点）
    };

    WorldSnapshot red_w = base_world();
    red_w.derived.under_fire = true;
    red_w.enemy_visible = true;
    red_w.enemy_confirmed = true;
    red_w.target_goal = NavigationGoal{"map", 7.5, 4.0, 0.0};
    red_w.target_vx_mps = 0.0;
    red_w.target_vy_mps = 4.0;

    const auto red_best =
        scorer.select(red_w, policy, pts, NavigationGoal{"map", 6.0, 4.0, 0.0},
                      true, {}, cfg);
    require(
        red_best.valid && std::abs(red_best.canonical_goal.x - 6.5) < 1e-6 &&
            std::abs(red_best.canonical_goal.y - 3.5) < 1e-6,
        "northbound enemy velocity lookahead must steer dodge away from NE");

    // 蓝方 180° 完全对称场景：map 系目标位于 (4.5, 4.0)、速度反向 (0, -4.0
    // m/s)， 标准系评分与选点必须与红方完全一致，且 map_goal 精确镜像。
    WorldSnapshot blue_w = red_w;
    blue_w.hardware.robot_id = 107;
    blue_w.hardware.team_side = TeamSide::Blue;
    blue_w.target_goal = NavigationGoal{"map", 4.5, 4.0, 0.0};
    blue_w.target_vx_mps = 0.0;
    blue_w.target_vy_mps = -4.0;

    const auto blue_best =
        scorer.select(blue_w, policy, pts, NavigationGoal{"map", 6.0, 4.0, 0.0},
                      true, {}, cfg);
    require(
        blue_best.valid &&
            std::abs(blue_best.canonical_goal.x - red_best.canonical_goal.x) <
                1e-6 &&
            std::abs(blue_best.canonical_goal.y - red_best.canonical_goal.y) <
                1e-6 &&
            std::abs(blue_best.total_score - red_best.total_score) < 1e-6 &&
            std::abs(blue_best.map_goal.x - 5.5) < 1e-6 &&
            std::abs(blue_best.map_goal.y - 4.5) < 1e-6,
        "blue team velocity lookahead must be 180-degree symmetric with red");

    // 非有限速度（NaN / Inf）必须安全回落至零速度当前目标位置，绝不产生 NaN
    // 评分。
    WorldSnapshot nan_v = red_w;
    nan_v.target_vx_mps = std::numeric_limits<double>::quiet_NaN();
    nan_v.target_vy_mps = std::numeric_limits<double>::infinity();
    WorldSnapshot zero_v = red_w;
    zero_v.target_vx_mps = 0.0;
    zero_v.target_vy_mps = 0.0;

    const auto nan_res =
        scorer.select(nan_v, policy, pts, NavigationGoal{"map", 6.0, 4.0, 0.0},
                      true, {}, cfg);
    const auto zero_res =
        scorer.select(zero_v, policy, pts, NavigationGoal{"map", 6.0, 4.0, 0.0},
                      true, {}, cfg);
    require(
        nan_res.valid && std::isfinite(nan_res.total_score) &&
            std::abs(nan_res.total_score - zero_res.total_score) < 1e-9,
        "non-finite enemy velocity must fall back cleanly to current position");

    // 非法提前量配置（负数或 NaN）必须返回空候选。
    DefendScorerConfig bad_cfg = cfg;
    bad_cfg.enemy_velocity_lookahead_s = -0.1;
    require(
        scorer.score_all(red_w, policy, pts, std::nullopt, false, {}, bad_cfg)
            .empty(),
        "negative velocity lookahead config must be rejected");
}

} // 匿名命名空间

int main()
{
    try {
        test_obstacle_and_inflation_filtering();
        test_42mm_lateral_evasion();
        test_armor_hurt_bearing_without_enemy_vision();
        test_blue_side_mirroring_and_stability();
        test_enemy_velocity_lookahead_symmetry_and_nan_fallback();
        std::cout << "diesel_defend_point_scorer_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_defend_point_scorer_test: FAIL: " << error.what()
                  << '\n';
        return 1;
    }
}

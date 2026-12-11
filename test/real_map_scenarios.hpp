#pragma once

#include "diesel/decision/decision.hpp"
#include "diesel/decision/diesel_navigation_backend.hpp"
#include "diesel/decision/failure_recovery.hpp"
#include "diesel/decision/skill_executor.hpp"
#include "diesel/decision/state_estimator.hpp"
#include "diesel/decision/trace_logger.hpp"
#include "diesel/nav/grid_map.hpp"
#include "diesel/nav/params.hpp"
#include "diesel/nav/regions.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace diesel::decision::real_map {

enum class RealMapScenarioId : int {
    RedOpeningTunnel = 1,
    BlueOpeningTunnel = 2,
    TunnelBlockedOuterBypass = 3,
    CentralDefendDynamicObstacle = 4
};

inline const char *scenario_zh_name(RealMapScenarioId id)
{
    switch (id) {
    case RealMapScenarioId::RedOpeningTunnel:
        return "红方开局穿 820mm 上隧道抢中央区";
    case RealMapScenarioId::BlueOpeningTunnel:
        return "蓝方 180° 镜像穿 820mm 下隧道抢中央区";
    case RealMapScenarioId::TunnelBlockedOuterBypass:
        return "动态障碍堵死隧道出口→自愈关闭隧道绕外路";
    case RealMapScenarioId::CentralDefendDynamicObstacle:
        return "中央区动态障碍占位下动态防守评分与无碰撞换点";
    }
    return "未知场景";
}

struct DispatchedGoalRecord {
    double x = 0.0;
    double y = 0.0;
    bool lethal_in_query = false;
    double normalized_cost = 0.0;
    double min_dynamic_dist_m = 0.0;
};

struct RealMapScenarioReport {
    RealMapScenarioId id = RealMapScenarioId::RedOpeningTunnel;
    std::string zh_name;
    std::uint64_t duration_ms = 0;
    std::uint64_t ticks = 0;
    double travelled_m = 0.0;
    double final_x = 0.0;
    double final_y = 0.0;
    double min_y_m = 0.0;
    double max_y_m = 0.0;
    double min_wall_clearance_m = 0.0;
    std::uint32_t static_wall_collisions = 0;
    std::uint32_t dynamic_obstacle_collisions = 0;
    std::uint32_t tunnel_a3_window_hits = 0;
    std::uint32_t tunnel_corridor_ticks = 0;
    std::uint32_t align_straight_violations_in_tunnel = 0;
    std::uint32_t spin_ticks = 0;
    std::uint32_t burst_fire_ticks = 0;
    std::uint32_t defend_ticks = 0;
    std::uint32_t defend_reaches = 0;
    bool reached_central_zone = false;
    bool opening_completed = false;
    bool spin_unlocked_after_tunnel_exit = false;
    bool tunnel_bypass_triggered = false;
    bool backend_tunnel_disabled = false;
    std::vector<DispatchedGoalRecord> defend_goals;
};

struct RealMapAssets {
    diesel::nav::GridMap grid;
    diesel::nav::NavParams params;
    std::vector<diesel::nav::RectRegion> regions;
};

inline RealMapAssets load_official_rmul2027_assets(const std::string &nav_dir)
{
    RealMapAssets assets;
    std::string error;
    const std::string map_yaml = nav_dir + "/maps/rmul_2027/rmul_2027.yaml";
    const std::string shared_yaml = nav_dir + "/config/shared.yaml";
    const std::string robot_yaml = nav_dir + "/config/rmul_2027.yaml";
    const std::string regions_txt = nav_dir + "/config/rmul_2027.regions.txt";

    if (!assets.grid.load_from_yaml(map_yaml, &error)) {
        throw std::runtime_error("加载官方地图失败 (" + map_yaml +
                                 "): " + error);
    }
    if (!diesel::nav::load_params(shared_yaml, robot_yaml, &assets.params,
                                  &error)) {
        throw std::runtime_error("加载导航参数失败: " + error);
    }
    if (!diesel::nav::load_regions_file(regions_txt, &assets.regions, &error)) {
        throw std::runtime_error("加载隧道区域表失败: " + error);
    }
    return assets;
}

namespace detail {

constexpr double kPi = 3.14159265358979323846;
constexpr std::uint64_t kDtMs = 50; // 20 Hz 实车控制节拍。
constexpr double kDtS = 0.05;

// 官方 RMUL2027_3V3_V1.0.0.stp 中央控制区范围 [4.5, 7.5] x [2.5, 5.5]
// （来源
// diesel_simulation/src/diesel_rmul_2027_field/maps/rmul_2027/parameters.json）。
inline bool in_central_zone_square(double x, double y)
{
    return x >= 4.5 && x <= 7.5 && y >= 2.5 && y <= 5.5;
}

// 官方 diesel_simulation A3 隧道验收窗口：
// 红方上隧道顶棚 x∈[3.325, 3.675], y∈[7.06, 7.86]；蓝方 180° 镜像。
inline bool in_red_a3_tunnel_window(double x, double y)
{
    return x >= 3.325 && x <= 3.675 && y >= 7.06 && y <= 7.86;
}

inline bool in_blue_a3_tunnel_window(double x, double y)
{
    return x >= 8.325 && x <= 8.675 && y >= 0.14 && y <= 0.94;
}

// PGM 2D 投影将 250 mm 净高的隧道顶棚画成黑色像素；计算地面实体墙净空时仅排除
// 顶棚本身（实测 rmul_2027.pgm：红方 x∈[3.25,3.75] y∈[7.08,7.84]，蓝方镜像），
// 隧道南北两侧实体墙仍严格计入实体碰撞与净空测量。
inline bool is_overhead_tunnel_roof(double wx, double wy)
{
    const bool red_roof = wx >= 3.25 && wx <= 3.75 && wy >= 7.08 && wy <= 7.84;
    const bool blue_roof = wx >= 8.25 && wx <= 8.75 && wy >= 0.14 && wy <= 0.92;
    return red_roof || blue_roof;
}

inline bool is_solid_ground_wall(const diesel::nav::GridMap &grid, int ix,
                                 int iy)
{
    const std::uint8_t cost = grid.cost_at(ix, iy);
    if (cost != diesel::nav::kCostLethal && cost != diesel::nav::kCostUnknown) {
        return false;
    }
    diesel::nav::Vec2 w{};
    if (!grid.grid_to_world(ix, iy, &w)) {
        return true;
    }
    return !is_overhead_tunnel_roof(w.x, w.y);
}

inline double solid_wall_clearance(const diesel::nav::GridMap &grid, double x,
                                   double y)
{
    int cx = 0;
    int cy = 0;
    if (!grid.world_to_grid({x, y}, &cx, &cy)) {
        return 0.0;
    }
    if (is_solid_ground_wall(grid, cx, cy)) {
        return 0.0;
    }
    const double res = grid.resolution();
    const int span = static_cast<int>(std::ceil(1.0 / res));
    double best = 1.0;
    for (int dy = -span; dy <= span; ++dy) {
        for (int dx = -span; dx <= span; ++dx) {
            if (!is_solid_ground_wall(grid, cx + dx, cy + dy)) {
                continue;
            }
            diesel::nav::Vec2 wall{};
            if (!grid.grid_to_world(cx + dx, cy + dy, &wall)) {
                continue;
            }
            best = std::min(best, std::hypot(x - wall.x, y - wall.y));
        }
    }
    return best;
}

inline const char *exec_phase_name(ExecutionPhase phase)
{
    switch (phase) {
    case ExecutionPhase::Idle:
        return "Idle";
    case ExecutionPhase::Running:
        return "Running";
    case ExecutionPhase::Succeeded:
        return "Succeeded";
    case ExecutionPhase::Canceling:
        return "Canceling";
    case ExecutionPhase::Failed:
        return "Failed";
    case ExecutionPhase::Unsupported:
        return "Unsupported";
    }
    return "Invalid";
}

} // 匿名命名空间 detail

inline RealMapScenarioReport
run_real_map_scenario(RealMapScenarioId scenario, const RealMapAssets &assets,
                      const std::string &tree_file,
                      const std::string &trace_output_path = "")
{
    RealMapScenarioReport report;
    report.id = scenario;
    report.zh_name = scenario_zh_name(scenario);

    DecisionConfig policy;
    policy.opening_enabled = true;
    policy.central_zone_center = {"map", 6.0, 4.0, 0.0};
    policy.central_zone_radius_m = 1.2;
    policy.ally_tunnel_corridor = {3.00, 7.05, 4.00, 7.87};
    policy.enemy_supply_forbidden = {9.50, 0.00, 12.00, 2.00};

    SkillExecutorConfig exec_cfg;
    exec_cfg.goal_frame = "map";
    exec_cfg.patrol_points = {{"map", 6.0, 4.0, 0.0}};
    exec_cfg.retreat_point = NavigationGoal{"map", 1.25, 6.75, 0.0};
    // 官方 RMUL 2027 STEP 红方穿洞参考点位（入口/出口实图净空均 0.459 m）。
    exec_cfg.opening_route = {{"map", 2.40, 7.46, 0.0},
                              {"map", 4.60, 7.46, 0.0},
                              {"map", 6.00, 4.00, 0.0}};
    exec_cfg.central_defend_points = {{"map", 5.60, 4.00, 0.0},
                                      {"map", 6.40, 4.00, 0.0},
                                      {"map", 6.00, 3.60, 0.0},
                                      {"map", 6.00, 4.40, 0.0}};
    exec_cfg.dynamic_defend_scoring_enabled = true;
    exec_cfg.navigation_timeout_ms = 25000;
    exec_cfg.capture_timeout_ms = 30000;
    exec_cfg.defend_reposition_interval_ms = 2000;
    exec_cfg.defend_hurt_reposition_min_ms = 500;

    FailureRecoveryConfig rec_cfg;
    rec_cfg.max_retries = 2;
    rec_cfg.cooldown_ms = 2000;
    rec_cfg.max_cooldown_ms = 8000;
    rec_cfg.window_ms = 25000;
    rec_cfg.tunnel_bypass_after_failures = 2;

    DieselNavigationBackend backend;
    if (!backend.configure(assets.params, assets.regions)) {
        throw std::runtime_error("DieselNavigationBackend::configure 失败");
    }
    backend.set_pose_max_age_ms(policy.max_pose_age_ms);
    if (!backend.set_map(assets.grid)) {
        throw std::runtime_error("DieselNavigationBackend::set_map 失败");
    }

    // 按场景布置初始位姿、阵营与真实动态障碍物。
    std::uint8_t robot_id = 7;
    diesel::nav::Pose2 pose{1.25, 6.75, 0.0};
    std::vector<diesel::nav::DynamicObstacle> dynamic_obstacles;
    DecisionState state;
    bool zone_captured = false;
    std::uint64_t max_duration_ms = 30000;

    switch (scenario) {
    case RealMapScenarioId::RedOpeningTunnel:
        robot_id = 7;
        pose = {1.25, 6.75, 0.0};
        max_duration_ms = 30000;
        break;
    case RealMapScenarioId::BlueOpeningTunnel:
        robot_id = 107;
        // 蓝方出生点为红方 (1.25, 6.75) 绕 (6.0, 4.0) 的精确 180° 镜像。
        pose = {10.75, 1.25, detail::kPi};
        max_duration_ms = 30000;
        break;
    case RealMapScenarioId::TunnelBlockedOuterBypass:
        robot_id = 7;
        pose = {1.25, 6.75, 0.0};
        // 在红方上隧道出口外侧 (4.55, 7.46) 放置半径 0.55 m
        // 动态障碍完全封堵出口。
        dynamic_obstacles = {{{4.55, 7.46}, 0.55, 0}};
        max_duration_ms = 45000;
        break;
    case RealMapScenarioId::CentralDefendDynamicObstacle:
        robot_id = 7;
        // 避开两个动态障碍的膨胀圈起步：距 (5.35, 4.00) 与 (6.00, 4.65) 均
        // 0.757 m。
        pose = {6.10, 3.90, 0.0};
        // 两个敌车动态障碍直接占压静态防守点 (5.60, 4.00) 与 (6.00, 4.40)。
        dynamic_obstacles = {{{5.35, 4.00}, 0.28, 0}, {{6.00, 4.65}, 0.28, 0}};
        state.opening_complete = true;
        zone_captured = true;
        max_duration_ms = 8000;
        break;
    }

    if (!backend.set_dynamic_obstacles(dynamic_obstacles)) {
        throw std::runtime_error("叠画动态障碍失败");
    }

    StateEstimator estimator;
    FailureRecovery recovery(rec_cfg);
    SkillExecutor executor(backend, exec_cfg, tree_file, policy);
    DecisionTraceLogger trace_logger;
    if (!trace_output_path.empty() && !trace_logger.open(trace_output_path)) {
        throw std::runtime_error("无法打开黑匣子输出文件: " +
                                 trace_output_path);
    }

    report.min_y_m = pose.y;
    report.max_y_m = pose.y;
    report.min_wall_clearance_m =
        detail::solid_wall_clearance(assets.grid, pose.x, pose.y);

    std::uint64_t zone_dwell_ms = zone_captured ? 5000 : 0;
    std::uint64_t last_1hz_ms = 0;
    std::uint64_t last_3hz_ms = 0;
    std::uint64_t last_10hz_ms = 0;
    std::uint32_t defend_after_open_ticks = 0;
    bool had_tunnel_before = false;
    bool has_prev_goal = false;
    double prev_goal_x = 0.0;
    double prev_goal_y = 0.0;
    NavigationStatus prev_nav_status = NavigationStatus::Idle;
    std::uint16_t hurt_seq = 0;
    std::uint16_t current_hp = 400;

    for (std::uint64_t now_ms = 1000; now_ms <= 1000 + max_duration_ms;
         now_ms += detail::kDtMs) {
        const std::uint64_t elapsed_ms = now_ms - 1000;
        if (last_1hz_ms == 0 || now_ms - last_1hz_ms >= 1000) {
            last_1hz_ms = now_ms;
        }
        if (last_3hz_ms == 0 || now_ms - last_3hz_ms >= 350) {
            last_3hz_ms = now_ms;
        }
        if (last_10hz_ms == 0 || now_ms - last_10hz_ms >= 100) {
            last_10hz_ms = now_ms;
        }

        backend.set_pose(pose, now_ms);

        const bool in_central = detail::in_central_zone_square(pose.x, pose.y);
        if (in_central) {
            report.reached_central_zone = true;
            if (!zone_captured) {
                zone_dwell_ms += detail::kDtMs;
                if (zone_dwell_ms >= 5000) {
                    zone_captured = true;
                }
            }
        }

        WorldSnapshot world;
        world.valid = true;
        world.timestamp_ms = last_10hz_ms;
        world.match_phase = MatchPhase::Running;
        world.robot_life_state = RobotLifeState::Alive;
        world.hp_ratio = static_cast<double>(current_hp) / 400.0;
        world.ammo = 750;
        world.navigation_available = backend.ready(now_ms);
        world.main_zone_captured = zone_captured;

        world.pose_valid = true;
        world.pose_timestamp_ms = now_ms;
        world.robot_pose = NavigationGoal{"map", pose.x, pose.y, pose.yaw};

        world.hardware.robot_id = robot_id;
        world.hardware.team_side = team_side_from_robot_id(robot_id);
        world.hardware.status_valid = true;
        world.hardware.status_timestamp_ms = last_10hz_ms;
        world.hardware.current_hp = current_hp;
        world.hardware.max_hp = 400;
        world.hardware.power_heat_valid = true;
        world.hardware.power_heat_timestamp_ms = last_10hz_ms;
        world.hardware.buffer_energy_j = 60;
        world.hardware.shooter_heat = 20;
        world.hardware.shooter_heat_limit = 260;

        world.hardware.rfid_valid = true;
        world.hardware.rfid_timestamp_ms = last_3hz_ms;
        world.hardware.rfid_central_zone = in_central;

        world.metrics.match_time_valid = true;
        world.metrics.match_time_timestamp_ms = last_1hz_ms;
        world.metrics.stage_remain_time_s =
            static_cast<std::uint16_t>(300 - elapsed_ms / 1000);
        world.metrics.score_valid = true;
        world.metrics.score_timestamp_ms = last_3hz_ms;
        world.metrics.ally_control_degree = 600;
        world.metrics.enemy_control_degree = 600;

        world.central_zone.valid = true;
        world.central_zone.timestamp_ms = last_1hz_ms;
        world.central_zone.activation =
            in_central ? ZoneActivation::Ally : ZoneActivation::None;
        world.central_zone.control =
            zone_captured ? ZoneControl::Ally : ZoneControl::Neutral;
        world.central_zone.controlled_by_ally = zone_captured;

        if (scenario == RealMapScenarioId::CentralDefendDynamicObstacle) {
            // 敌方 1 号重装在东侧 3.2 m 处（超出 2.5 m 短距前压上限）持续施压。
            world.enemy_visible = true;
            world.enemy_confirmed = true;
            world.target_robot_id = 1;
            world.target_goal = NavigationGoal{"map", 9.20, 4.00, 0.0};
            world.target_timestamp_ms = now_ms;
            if (elapsed_ms == 1500) {
                ++hurt_seq;
                current_hp = 300;
                world.hp_ratio = 0.75;
                world.hardware.current_hp = current_hp;
            }
            if (hurt_seq > 0 && elapsed_ms >= 1500 && elapsed_ms <= 2500) {
                world.last_hurt.valid = true;
                world.last_hurt.timestamp_ms = 2500;
                world.last_hurt.armor_id = 0;
                world.last_hurt.deduction_reason = 0;
                world.last_hurt.hit_sequence = hurt_seq;
                world.last_hurt.damage_hp = 100;
            }
        }

        estimator.update(world, now_ms, policy);

        state.tunnel_bypass_active = recovery.should_bypass_tunnel();
        if (state.tunnel_bypass_active) {
            report.tunnel_bypass_triggered = true;
        }
        backend.set_tunnel_enabled(!state.tunnel_bypass_active);
        if (!backend.tunnel_enabled()) {
            report.backend_tunnel_disabled = true;
        }

        const Decision decision = run_decision(world, now_ms, state, policy);
        const ActionMask mask =
            compute_action_mask(world, state, now_ms, policy);
        const Decision dispatch = recovery.filter(decision, now_ms);
        const ExecutionReport exec_report =
            executor.tick(dispatch, world, now_ms);
        recovery.observe(exec_report, now_ms);

        // 统计策略意图与关键不变量。
        if (world.derived.in_tunnel_corridor) {
            had_tunnel_before = true;
            ++report.tunnel_corridor_ticks;
            if (dispatch.chassis_mode != ChassisMode::AlignStraight &&
                dispatch.chassis_mode != ChassisMode::Stop) {
                ++report.align_straight_violations_in_tunnel;
            }
        }
        if (dispatch.chassis_mode == ChassisMode::SpinVariable) {
            ++report.spin_ticks;
            if (had_tunnel_before && in_central) {
                report.spin_unlocked_after_tunnel_exit = true;
            }
        }
        if (dispatch.fire_policy == FirePolicy::BurstFull) {
            ++report.burst_fire_ticks;
        }
        if (dispatch.skill == Skill::DefendCentral) {
            ++report.defend_ticks;
            const auto nav_st = backend.status();
            if (nav_st == NavigationStatus::Running &&
                backend.current_path().size() >= 2) {
                const auto &goal_back = backend.current_path().back();
                if (!has_prev_goal ||
                    std::hypot(goal_back.x - prev_goal_x,
                               goal_back.y - prev_goal_y) > 0.05) {
                    has_prev_goal = true;
                    prev_goal_x = goal_back.x;
                    prev_goal_y = goal_back.y;
                    DispatchedGoalRecord rec;
                    rec.x = goal_back.x;
                    rec.y = goal_back.y;
                    (void)backend.query_map_cost(
                        rec.x, rec.y, rec.normalized_cost, rec.lethal_in_query);
                    rec.min_dynamic_dist_m =
                        std::numeric_limits<double>::infinity();
                    for (const auto &obs : dynamic_obstacles) {
                        rec.min_dynamic_dist_m =
                            std::min(rec.min_dynamic_dist_m,
                                     std::hypot(rec.x - obs.center.x,
                                                rec.y - obs.center.y));
                    }
                    report.defend_goals.push_back(rec);
                }
            }
            if (prev_nav_status == NavigationStatus::Running &&
                nav_st == NavigationStatus::Succeeded) {
                ++report.defend_reaches;
            }
            prev_nav_status = nav_st;
        }

        if (trace_logger.is_open()) {
            DecisionTraceEntry entry;
            entry.now_ms = now_ms;
            entry.world_stamp_ms = world.timestamp_ms;
            entry.central_zone_stamp_ms = world.central_zone.timestamp_ms;
            entry.pose_stamp_ms = world.pose_timestamp_ms;
            entry.world = world;
            entry.mask = mask;
            entry.candidate = decision;
            entry.dispatched = dispatch;
            entry.state = state;
            entry.execution_phase = detail::exec_phase_name(exec_report.phase);
            entry.execution_detail = exec_report.detail;
            entry.skill_failures = recovery.failures(decision.skill);
            trace_logger.write(entry);
        }

        // 用真实 NavEngine 输出的速度积分底盘位姿。
        const auto cmd = backend.command();
        pose.x += cmd.vx * detail::kDtS;
        pose.y += cmd.vy * detail::kDtS;
        pose.yaw += cmd.omega * detail::kDtS;
        report.travelled_m += std::hypot(cmd.vx, cmd.vy) * detail::kDtS;
        report.min_y_m = std::min(report.min_y_m, pose.y);
        report.max_y_m = std::max(report.max_y_m, pose.y);

        // 核查真实实体墙与动态障碍零碰撞，以及官方 A3 隧道窗口命中。
        const double wall_clear =
            detail::solid_wall_clearance(assets.grid, pose.x, pose.y);
        report.min_wall_clearance_m =
            std::min(report.min_wall_clearance_m, wall_clear);
        if (wall_clear <= 1e-6) {
            ++report.static_wall_collisions;
        }
        for (const auto &obs : dynamic_obstacles) {
            if (std::hypot(pose.x - obs.center.x, pose.y - obs.center.y) <=
                obs.radius) {
                ++report.dynamic_obstacle_collisions;
            }
        }
        if ((robot_id == 7 &&
             detail::in_red_a3_tunnel_window(pose.x, pose.y)) ||
            (robot_id == 107 &&
             detail::in_blue_a3_tunnel_window(pose.x, pose.y))) {
            ++report.tunnel_a3_window_hits;
        }

        ++report.ticks;
        report.duration_ms = elapsed_ms;
        report.final_x = pose.x;
        report.final_y = pose.y;
        report.opening_completed = state.opening_complete;

        if (scenario != RealMapScenarioId::CentralDefendDynamicObstacle &&
            state.opening_complete && dispatch.skill == Skill::DefendCentral) {
            ++defend_after_open_ticks;
            if (defend_after_open_ticks >= 10) {
                break;
            }
        }
    }

    return report;
}

} // 命名空间 diesel::decision::real_map

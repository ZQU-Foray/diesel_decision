#include "diesel/decision/decision.hpp"
#include "diesel/decision/failure_recovery.hpp"
#include "diesel/decision/mock_navigation.hpp"
#include "diesel/decision/skill_executor.hpp"
#include "diesel/decision/state_estimator.hpp"
#include "diesel/decision/trace_logger.hpp"
#include "diesel_decision/msg/prototype_decision.hpp"
#include "diesel_decision/msg/prototype_world.hpp"
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#ifdef DIESEL_HAS_NAV_ENGINE
#include "diesel/decision/diesel_navigation_backend.hpp"
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#ifdef DIESEL_HAS_LOCALIZATION_MSGS
#include <diesel_localization_ros/msg/dynamic_obstacle_array.hpp>
#include <diesel_localization_ros/msg/localization_state.hpp>
#endif
#endif

namespace diesel::decision {

using PrototypeDecisionMsg = diesel_decision::msg::PrototypeDecision;
using PrototypeWorldMsg = diesel_decision::msg::PrototypeWorld;

namespace {

#ifdef DIESEL_HAS_NAV_ENGINE
// 2027 RMUL 3V3 实测哨兵车体外形尺寸（593 x 593 x 243 mm），用于 RViz2
// 实体足迹显示。
constexpr double kRobotLengthM = 0.593;
constexpr double kRobotWidthM = 0.593;
constexpr double kRobotHeightM = 0.243;
// RViz2 实走轨迹最小采样间隔与最大保留点数，防止长时间演示内存增长。
constexpr double kTrailMinStepM = 0.05;
constexpr std::size_t kTrailMaxPoints = 2000;
// 膨胀代价图默认节流发布周期（毫秒，4 Hz；地图或动态障碍变化时立即补发）。
constexpr std::uint64_t kCostmapVizPeriodMs = 250;
// 考核路线规划失败后的重试退避间隔（毫秒），防止堵死时 20 Hz 空转重算。
constexpr std::uint64_t kAssessmentRetryCooldownMs = 1000;
#endif

std::uint64_t steady_ms()
{
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

const char *phase_text(ExecutionPhase phase)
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

MatchPhase match_phase_from_wire(std::uint8_t value)
{
    switch (value) {
    case PrototypeWorldMsg::MATCH_PHASE_PREPARATION:
        return MatchPhase::Preparation;
    case PrototypeWorldMsg::MATCH_PHASE_RUNNING:
        return MatchPhase::Running;
    case PrototypeWorldMsg::MATCH_PHASE_ENDED:
        return MatchPhase::Ended;
    default:
        return MatchPhase::Unknown;
    }
}

RobotLifeState robot_life_from_wire(std::uint8_t value)
{
    switch (value) {
    case PrototypeWorldMsg::ROBOT_LIFE_ALIVE:
        return RobotLifeState::Alive;
    case PrototypeWorldMsg::ROBOT_LIFE_DEAD:
        return RobotLifeState::Dead;
    case PrototypeWorldMsg::ROBOT_LIFE_WEAK:
        return RobotLifeState::Weak;
    default:
        return RobotLifeState::Unknown;
    }
}

ZoneActivation zone_activation_from_wire(std::uint8_t value)
{
    switch (value) {
    case PrototypeWorldMsg::ZONE_ACTIVATION_NONE:
        return ZoneActivation::None;
    case PrototypeWorldMsg::ZONE_ACTIVATION_ALLY:
        return ZoneActivation::Ally;
    case PrototypeWorldMsg::ZONE_ACTIVATION_ENEMY:
        return ZoneActivation::Enemy;
    case PrototypeWorldMsg::ZONE_ACTIVATION_BOTH:
        return ZoneActivation::Both;
    default:
        // 保留越界枚举值，由 central_zone_fields_valid() 识别损坏并
        // fail-closed。
        return static_cast<ZoneActivation>(value);
    }
}

ZoneControl zone_control_from_wire(std::uint8_t value)
{
    switch (value) {
    case PrototypeWorldMsg::ZONE_CONTROL_NEUTRAL:
        return ZoneControl::Neutral;
    case PrototypeWorldMsg::ZONE_CONTROL_ALLY:
        return ZoneControl::Ally;
    case PrototypeWorldMsg::ZONE_CONTROL_ENEMY:
        return ZoneControl::Enemy;
    default:
        // 保留越界枚举值，由 central_zone_fields_valid() 识别损坏并
        // fail-closed。
        return static_cast<ZoneControl>(value);
    }
}

RectZone rect_from_param(const std::vector<double> &v, const char *name)
{
    if (v.size() != 4) {
        throw std::invalid_argument(std::string(name) +
                                    " requires [min_x, min_y, max_x, max_y]");
    }
    const RectZone box{v[0], v[1], v[2], v[3]};
    if (!box.valid()) {
        throw std::invalid_argument(std::string("invalid ") + name);
    }
    return box;
}

struct ConeMarkerSpec {
    double x = 0.0;
    double y = 0.0;
    double radius = 0.15;
};

} // 匿名命名空间

/// 单线程 2027 RMUL 3V3 哨兵决策与考核导航节点；默认模拟导航，可选 diesel
/// 核心适配器。
///
/// 话题契约：
/// - 订阅 `/decision/prototype_world` (`PrototypeWorld`，常规比赛/原型模式)
/// - 订阅 `/decision/emergency_stop` (`std_msgs/Bool`，`transient_local`
/// 锁存急停)
/// - 发布 `/decision/prototype_status` (`PrototypeDecision`，含 4 通道正交意图)
/// - 启用 `backend:=diesel` 时：
///   - 订阅 `map`、`odom`、可选 `localization/state` 与
///   `localization/dynamic_obstacles`
///     （若编译期检测到 `diesel_localization_ros`），以及标准回落
///     `/decision/dynamic_obstacles_circles`；
///   - 发布 `cmd_vel`（坐标系由 `cmd_vel_frame` 控制：`base_footprint` 或
///   `map`）；
///   - `viz_enabled:=true` 时发布 RViz2 四要素可视化话题：
///     `/decision/viz/{robot_trail,robot_footprint,inflated_costmap,dynamic_obstacles,planned_path,waypoints,cmd_vel_arrow,hud_text}`。
///
/// 关键 ROS 2 参数契约（完整默认值见 `config/decision.yaml`）：
/// - `backend` (`string`, 默认 `"mock"`): 导航后端选择（`"mock"` 或
/// `"diesel"`）。
/// - `assessment_mode` (`bool`, 默认 `false`): 免裁判直启考核导航模式（需配合
/// `backend:=diesel`）。
/// - `assessment_waypoints` (`double[]`, 默认空): 考核航点扁平 `[x, y, yaw,
/// ...]` 列表。
/// - `assessment_loop` (`bool`, 默认 `false`): `false` 单趟到终点停机；`true`
/// 循环巡航。
/// - `assessment_continuous` (`bool`, 默认 `true`): `true` 连续拼接 A* +
/// 滑窗跟踪；`false` 逐点启停。
/// - `assessment_start_paused` (`bool`, 默认 `false`): 置 `true`
/// 时启动即锁存急停，待发布 `/decision/emergency_stop=false` 放行。
/// - `assessment_max_linear_mps` (`double`, 默认 `0.0`): 线速度上限覆盖（`0`
/// 沿用导航配置，范围 `[0.0, 6.0]` m/s）。
/// - `assessment_max_accel_mps2` (`double`, 默认 `0.0`): 加速度上限覆盖（`0`
/// 沿用导航配置，范围 `[0.0, 15.0]` m/s²）。
/// - `assessment_frame_offset` (`double[3]`, 默认 `[0, 0, 0]`):
/// 考核航点与桩位刚体偏移 `[dx_m, dy_m, dyaw_rad]`。
/// - `cmd_vel_frame` (`string`, 默认 `"base_footprint"`): `/cmd_vel`
/// 坐标系（`"base_footprint"` / `"map"`）。
/// - `pose_source` (`string`, 默认 `"auto"`): 位姿源策略（`"auto"` / `"odom"` /
/// `"localization_state"`）。
/// - `dynamic_obstacle_ttl_ms` (`int`, 默认 `500`):
/// 动态障碍超时自动清除周期（毫秒）。
/// - `viz_enabled` (`bool`, 默认 `true`): 是否发布 RViz2 四要素可视化话题。
class DecisionNode : public rclcpp::Node {
  public:
    DecisionNode() : Node("diesel_decision_node")
    {
        const auto backend = declare_parameter<std::string>("backend", "mock");
        if (backend != "mock" && backend != "diesel") {
            throw std::invalid_argument("backend must be mock or diesel");
        }
#ifndef DIESEL_HAS_NAV_ENGINE
        if (backend == "diesel") {
            throw std::invalid_argument("diesel backend was not built");
        }
#endif

        policy_.retreat_hp_ratio =
            declare_parameter("retreat_enter_hp_ratio", 0.30);
        policy_.retreat_exit_hp_ratio =
            declare_parameter("retreat_exit_hp_ratio", 1.00);
        policy_.opening_enabled = declare_parameter("opening_enabled", false);

        const auto age = declare_parameter("max_state_age_ms", 400);
        const auto event_age = declare_parameter("max_event_age_ms", 2200);
        const auto medium_age = declare_parameter("max_medium_age_ms", 1000);
        const auto pose_age = declare_parameter("max_pose_age_ms", 250);
        const auto period = declare_parameter("tick_period_ms", 50);
        const auto nav_timeout =
            declare_parameter("navigation_timeout_ms", 15000);
        const auto cancel_timeout =
            declare_parameter("cancel_timeout_ms", 1000);
        const auto recovery_timeout =
            declare_parameter("recovery_timeout_ms", 30000);
        const auto capture_timeout =
            declare_parameter("capture_timeout_ms", 30000);
        const auto defend_interval =
            declare_parameter("defend_reposition_interval_ms", 2000);
        const auto defend_hurt_min =
            declare_parameter("defend_hurt_reposition_min_ms", 500);

        if (age <= 0 || event_age <= 0 || medium_age <= 0 || pose_age <= 0 ||
            period <= 0 || nav_timeout <= 0 || cancel_timeout <= 0 ||
            recovery_timeout <= 0 || capture_timeout <= 0 ||
            defend_interval <= 0 || defend_hurt_min < 0 ||
            !std::isfinite(policy_.retreat_hp_ratio) ||
            !std::isfinite(policy_.retreat_exit_hp_ratio) ||
            policy_.retreat_hp_ratio < 0.0 ||
            policy_.retreat_hp_ratio >= policy_.retreat_exit_hp_ratio ||
            policy_.retreat_exit_hp_ratio > 1.0) {
            throw std::invalid_argument(
                "invalid timing or policy configuration");
        }

        policy_.max_snapshot_age_ms = static_cast<std::uint64_t>(age);
        policy_.max_fast_age_ms = policy_.max_snapshot_age_ms;
        policy_.max_event_age_ms = static_cast<std::uint64_t>(event_age);
        policy_.max_medium_age_ms = static_cast<std::uint64_t>(medium_age);
        policy_.max_pose_age_ms = static_cast<std::uint64_t>(pose_age);

        policy_.field_length_m = declare_parameter("field_length_m", 12.0);
        policy_.field_width_m = declare_parameter("field_width_m", 8.0);
        policy_.central_zone_radius_m =
            declare_parameter("central_zone_radius_m", 1.2);
        const auto endgame_s = declare_parameter("endgame_time_s", 15);
        policy_.short_pursue_max_radius_m =
            declare_parameter("short_pursue_max_radius_m", 2.5);
        policy_.short_pursue_min_hp_ratio =
            declare_parameter("short_pursue_min_hp_ratio", 0.50);
        const auto pursue_min_ammo =
            declare_parameter("short_pursue_min_ammo", 50);
        const auto pursue_max_ms =
            declare_parameter("short_pursue_max_duration_ms", 5000);
        const auto eco_enter = declare_parameter("buffer_energy_eco_j", 25);
        const auto eco_exit = declare_parameter("buffer_energy_eco_exit_j", 32);
        const auto heat_margin = declare_parameter("heat_soft_margin", 40);
        const auto conserve_ammo =
            declare_parameter("conserve_ammo_threshold", 200);
        if (!std::isfinite(policy_.field_length_m) ||
            policy_.field_length_m <= 0.0 ||
            !std::isfinite(policy_.field_width_m) ||
            policy_.field_width_m <= 0.0 ||
            !std::isfinite(policy_.central_zone_radius_m) ||
            policy_.central_zone_radius_m <= 0.0 ||
            !std::isfinite(policy_.short_pursue_max_radius_m) ||
            policy_.short_pursue_max_radius_m <= 0.0 ||
            !std::isfinite(policy_.short_pursue_min_hp_ratio) ||
            policy_.short_pursue_min_hp_ratio < 0.0 ||
            policy_.short_pursue_min_hp_ratio > 1.0 || endgame_s < 0 ||
            pursue_min_ammo < 0 || pursue_max_ms <= 0 || eco_enter < 0 ||
            eco_exit < eco_enter || heat_margin < 0 || conserve_ammo < 0) {
            throw std::invalid_argument(
                "invalid tactical or threshold parameters");
        }
        policy_.endgame_time_s = static_cast<std::uint16_t>(endgame_s);
        policy_.short_pursue_min_ammo = static_cast<int>(pursue_min_ammo);
        policy_.short_pursue_max_duration_ms =
            static_cast<std::uint64_t>(pursue_max_ms);
        policy_.buffer_energy_eco_j = static_cast<std::uint16_t>(eco_enter);
        policy_.buffer_energy_eco_exit_j = static_cast<std::uint16_t>(eco_exit);
        policy_.heat_soft_margin = static_cast<std::uint16_t>(heat_margin);
        policy_.conserve_ammo_threshold = static_cast<int>(conserve_ammo);

        policy_.ally_tunnel_corridor = rect_from_param(
            declare_parameter<std::vector<double>>("ally_tunnel_corridor",
                                                   {3.00, 7.05, 4.00, 7.87}),
            "ally_tunnel_corridor");
        policy_.enemy_supply_forbidden = rect_from_param(
            declare_parameter<std::vector<double>>("enemy_supply_forbidden",
                                                   {9.50, 0.00, 12.00, 2.00}),
            "enemy_supply_forbidden");

        const auto retries = declare_parameter("failure_max_retries", 2);
        const auto cooldown = declare_parameter("failure_cooldown_ms", 2000);
        const auto max_cooldown =
            declare_parameter("failure_max_cooldown_ms", 8000);
        const auto window_ms = declare_parameter("failure_window_ms", 20000);
        const auto bypass_after =
            declare_parameter("tunnel_bypass_after_failures", 2);
        tunnel_bypass_default_ =
            declare_parameter("tunnel_bypass_default", false);
        if (retries < 0 || cooldown <= 0 || max_cooldown < cooldown ||
            window_ms <= 0 || bypass_after < 0) {
            throw std::invalid_argument("invalid failure recovery parameters");
        }
        FailureRecoveryConfig recovery_cfg;
        recovery_cfg.max_retries = static_cast<std::uint32_t>(retries);
        recovery_cfg.cooldown_ms = static_cast<std::uint64_t>(cooldown);
        recovery_cfg.max_cooldown_ms = static_cast<std::uint64_t>(max_cooldown);
        recovery_cfg.window_ms = static_cast<std::uint64_t>(window_ms);
        recovery_cfg.tunnel_bypass_after_failures =
            static_cast<std::uint32_t>(bypass_after);
        recovery_ = FailureRecovery(recovery_cfg);

        // M3.6 考核导航、定位/动态障碍与可视化参数（全构建无条件声明，保证 YAML
        // 校验一致）。
        assessment_mode_ = declare_parameter("assessment_mode", false);
        assessment_loop_ = declare_parameter("assessment_loop", false);
        assessment_continuous_ =
            declare_parameter("assessment_continuous", true);
        assessment_pass_radius_m_ =
            declare_parameter("assessment_waypoint_pass_radius_m", 0.45);
        assessment_goal_tol_m_ =
            declare_parameter("assessment_goal_tolerance_m", 0.18);
        assessment_window_len_m_ =
            declare_parameter("assessment_window_length_m", 4.5);
        assessment_start_paused_ =
            declare_parameter("assessment_start_paused", false);
        assessment_max_linear_mps_ =
            declare_parameter("assessment_max_linear_mps", 0.0);
        assessment_max_accel_mps2_ =
            declare_parameter("assessment_max_accel_mps2", 0.0);
        const auto frame_offset = declare_parameter<std::vector<double>>(
            "assessment_frame_offset", {0.0, 0.0, 0.0});
        cmd_vel_frame_ =
            declare_parameter<std::string>("cmd_vel_frame", "base_footprint");
        pose_source_ = declare_parameter<std::string>("pose_source", "auto");
        const auto dyn_ttl = declare_parameter("dynamic_obstacle_ttl_ms", 500);
        dynamic_obstacle_padding_m_ =
            declare_parameter("dynamic_obstacle_padding_m", 0.05);
        dynamic_obstacle_min_conf_ =
            declare_parameter("dynamic_obstacle_min_confidence", 0.30);
        viz_enabled_ = declare_parameter("viz_enabled", true);

        // 6.0 m/s 与 15.0 m/s² 为全向轮哨兵无功率限制下的物理安全参数上界。
        if ((cmd_vel_frame_ != "base_footprint" && cmd_vel_frame_ != "map") ||
            (pose_source_ != "auto" && pose_source_ != "odom" &&
             pose_source_ != "localization_state") ||
            dyn_ttl <= 0 || !std::isfinite(dynamic_obstacle_padding_m_) ||
            dynamic_obstacle_padding_m_ < 0.0 ||
            !std::isfinite(dynamic_obstacle_min_conf_) ||
            dynamic_obstacle_min_conf_ < 0.0 ||
            dynamic_obstacle_min_conf_ > 1.0 ||
            !std::isfinite(assessment_pass_radius_m_) ||
            assessment_pass_radius_m_ <= 0.0 ||
            !std::isfinite(assessment_goal_tol_m_) ||
            assessment_goal_tol_m_ <= 0.0 ||
            !std::isfinite(assessment_window_len_m_) ||
            assessment_window_len_m_ <= 0.5 ||
            !std::isfinite(assessment_max_linear_mps_) ||
            assessment_max_linear_mps_ < 0.0 ||
            assessment_max_linear_mps_ > 6.0 ||
            !std::isfinite(assessment_max_accel_mps2_) ||
            assessment_max_accel_mps2_ < 0.0 ||
            assessment_max_accel_mps2_ > 15.0 || frame_offset.size() != 3 ||
            !std::isfinite(frame_offset[0]) ||
            !std::isfinite(frame_offset[1]) ||
            !std::isfinite(frame_offset[2])) {
            throw std::invalid_argument(
                "invalid assessment, localization or visualization parameters");
        }
        dynamic_obstacle_ttl_ms_ = static_cast<std::uint64_t>(dyn_ttl);

        SkillExecutorConfig config;
        config.goal_frame = declare_parameter<std::string>("goal_frame", "map");
        config.navigation_timeout_ms = static_cast<std::uint64_t>(nav_timeout);
        config.cancel_timeout_ms = static_cast<std::uint64_t>(cancel_timeout);
        config.recovery_timeout_ms =
            static_cast<std::uint64_t>(recovery_timeout);
        config.capture_timeout_ms = static_cast<std::uint64_t>(capture_timeout);
        config.defend_reposition_interval_ms =
            static_cast<std::uint64_t>(defend_interval);
        config.defend_hurt_reposition_min_ms =
            static_cast<std::uint64_t>(defend_hurt_min);
        config.dynamic_defend_scoring_enabled =
            declare_parameter("dynamic_defend_scoring_enabled", true);
        config.target_max_age_ms = policy_.max_pose_age_ms;
        config.pursuit_replan_distance_m =
            declare_parameter("pursuit_replan_distance_m", 0.5);
        if (!std::isfinite(config.pursuit_replan_distance_m) ||
            config.pursuit_replan_distance_m <= 0.0) {
            throw std::invalid_argument(
                "pursuit_replan_distance_m must be positive");
        }

        auto pose = [&config](const std::vector<double> &v) {
            if (v.size() != 3 || !std::isfinite(v[0]) || !std::isfinite(v[1]) ||
                !std::isfinite(v[2])) {
                throw std::invalid_argument("pose needs finite x, y, yaw");
            }
            return NavigationGoal{config.goal_frame, v[0], v[1], v[2]};
        };
        policy_.central_zone_center =
            pose(declare_parameter<std::vector<double>>("central_zone_center",
                                                        {6.0, 4.0, 0.0}));
        const auto points = declare_parameter<std::vector<double>>(
            "patrol_points", {1., 0., 0., 2., 1., 0.});
        if (points.empty() || points.size() % 3 != 0) {
            throw std::invalid_argument(
                "patrol_points must contain x,y,yaw triples");
        }
        for (std::size_t i = 0; i < points.size(); i += 3) {
            config.patrol_points.push_back(
                pose({points[i], points[i + 1], points[i + 2]}));
        }
        config.retreat_point = pose(declare_parameter<std::vector<double>>(
            "retreat_point", {1.25, 6.75, 0.0}));
        const auto opening = declare_parameter<std::vector<double>>(
            "opening_route", std::vector<double>{});
        if ((policy_.opening_enabled || !opening.empty()) &&
            opening.size() != 9) {
            throw std::invalid_argument(
                "opening_route requires three x,y,yaw triples");
        }
        for (std::size_t i = 0; i + 2 < opening.size(); i += 3) {
            config.opening_route.push_back(
                pose({opening[i], opening[i + 1], opening[i + 2]}));
        }
        const auto defend_pts = declare_parameter<std::vector<double>>(
            "central_defend_points", std::vector<double>{});
        if (defend_pts.size() % 3 != 0) {
            throw std::invalid_argument(
                "central_defend_points must contain x,y,yaw triples");
        }
        for (std::size_t i = 0; i + 2 < defend_pts.size(); i += 3) {
            config.central_defend_points.push_back(
                pose({defend_pts[i], defend_pts[i + 1], defend_pts[i + 2]}));
        }

        const auto assess_wps = declare_parameter<std::vector<double>>(
            "assessment_waypoints", std::vector<double>{});
        if (assess_wps.size() % 3 != 0) {
            throw std::invalid_argument(
                "assessment_waypoints must contain x,y,yaw triples");
        }
        for (std::size_t i = 0; i + 2 < assess_wps.size(); i += 3) {
            assessment_waypoints_.push_back(
                pose({assess_wps[i], assess_wps[i + 1], assess_wps[i + 2]}));
        }
        const auto cone_raw = declare_parameter<std::vector<double>>(
            "assessment_cone_markers", std::vector<double>{});
        if (cone_raw.size() % 3 != 0) {
            throw std::invalid_argument(
                "assessment_cone_markers must contain x,y,radius triples");
        }
        for (std::size_t i = 0; i + 2 < cone_raw.size(); i += 3) {
            if (!std::isfinite(cone_raw[i]) ||
                !std::isfinite(cone_raw[i + 1]) ||
                !std::isfinite(cone_raw[i + 2]) || cone_raw[i + 2] <= 0.0) {
                throw std::invalid_argument("invalid assessment_cone_markers");
            }
            assessment_cones_.push_back(
                {cone_raw[i], cone_raw[i + 1], cone_raw[i + 2]});
        }
        // 按现场建图原点对考核航点与桩位执行二维刚体变换（先旋转再平移）。
        if (std::abs(frame_offset[0]) > 1e-12 ||
            std::abs(frame_offset[1]) > 1e-12 ||
            std::abs(frame_offset[2]) > 1e-12) {
            const double dx = frame_offset[0];
            const double dy = frame_offset[1];
            const double dyaw = frame_offset[2];
            const double c = std::cos(dyaw);
            const double s = std::sin(dyaw);
            for (auto &wp : assessment_waypoints_) {
                const double nx = dx + wp.x * c - wp.y * s;
                const double ny = dy + wp.x * s + wp.y * c;
                wp.x = nx;
                wp.y = ny;
                wp.yaw += dyaw;
            }
            for (auto &cone : assessment_cones_) {
                const double nx = dx + cone.x * c - cone.y * s;
                const double ny = dy + cone.x * s + cone.y * c;
                cone.x = nx;
                cone.y = ny;
            }
        }
        if (assessment_mode_) {
            if (backend != "diesel") {
                throw std::invalid_argument(
                    "assessment_mode requires backend:=diesel");
            }
            if (assessment_waypoints_.empty()) {
                throw std::invalid_argument(
                    "assessment_mode requires non-empty assessment_waypoints");
            }
        }
#ifndef DIESEL_HAS_LOCALIZATION_MSGS
        if (pose_source_ == "localization_state") {
            throw std::invalid_argument(
                "pose_source=localization_state requires "
                "diesel_localization_ros");
        }
#endif

#ifdef DIESEL_HAS_NAV_ENGINE
        use_diesel_ = backend == "diesel";
        if (use_diesel_) {
            const auto params_file =
                declare_parameter<std::string>("nav_params_file", "");
            const auto robot_file =
                declare_parameter<std::string>("nav_robot_file", "");
            const auto regions_file =
                declare_parameter<std::string>("nav_regions_file", "");
            if (params_file.empty() || robot_file.empty() ||
                regions_file.empty()) {
                throw std::invalid_argument(
                    "diesel backend requires navigation params, robot and "
                    "regions files");
            }
            diesel::nav::NavParams nav_params;
            std::vector<diesel::nav::RectRegion> regions;
            std::string nav_error;
            if (!diesel::nav::load_params(params_file, robot_file, &nav_params,
                                          &nav_error) ||
                !diesel::nav::load_regions_file(regions_file, &regions,
                                                &nav_error)) {
                throw std::invalid_argument(
                    "invalid diesel navigation configuration: " + nav_error);
            }
            if (assessment_mode_) {
                if (assessment_max_linear_mps_ > 0.0) {
                    nav_params.pursuit.max_linear = assessment_max_linear_mps_;
                    nav_params.pursuit.min_approach_speed =
                        std::min(nav_params.pursuit.min_approach_speed,
                                 assessment_max_linear_mps_ * 0.5);
                }
                if (assessment_max_accel_mps2_ > 0.0) {
                    nav_params.pursuit.max_accel = assessment_max_accel_mps2_;
                }
            }
            if (!diesel_navigation_.configure(nav_params, regions)) {
                throw std::invalid_argument(
                    "invalid diesel navigation configuration: " + nav_error);
            }
            diesel_navigation_.set_pose_max_age_ms(policy_.max_pose_age_ms);
            diesel_navigation_.set_tunnel_enabled(!tunnel_bypass_default_);
            velocity_pub_ =
                create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

            const auto map_qos =
                rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
            map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
                "map", map_qos,
                [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr input) {
                    on_map(*input);
                });

            if (pose_source_ != "localization_state") {
                odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                    "odom", 10,
                    [this](nav_msgs::msg::Odometry::ConstSharedPtr input) {
                        on_odom(*input);
                    });
            }

#ifdef DIESEL_HAS_LOCALIZATION_MSGS
            if (pose_source_ != "odom") {
                const auto loc_state_qos =
                    rclcpp::QoS(10).reliable().transient_local();
                loc_state_sub_ = create_subscription<
                    diesel_localization_ros::msg::LocalizationState>(
                    "localization/state", loc_state_qos,
                    [this](diesel_localization_ros::msg::LocalizationState::
                               ConstSharedPtr input) {
                        on_localization_state(*input);
                    });
            }
            loc_obstacles_sub_ = create_subscription<
                diesel_localization_ros::msg::DynamicObstacleArray>(
                "localization/dynamic_obstacles", rclcpp::QoS(10).reliable(),
                [this](diesel_localization_ros::msg::DynamicObstacleArray::
                           ConstSharedPtr input) {
                    on_localization_obstacles(*input);
                });
#endif

            // 通用圆形动态障碍回落话题（离线 VM 演示或无定位包测试时使用）。
            sim_obstacles_sub_ =
                create_subscription<geometry_msgs::msg::PoseArray>(
                    "/decision/dynamic_obstacles_circles", 10,
                    [this](
                        geometry_msgs::msg::PoseArray::ConstSharedPtr input) {
                        on_circle_obstacles(*input);
                    });

            if (viz_enabled_) {
                viz_trail_pub_ = create_publisher<nav_msgs::msg::Path>(
                    "/decision/viz/robot_trail", 10);
                viz_planned_path_pub_ = create_publisher<nav_msgs::msg::Path>(
                    "/decision/viz/planned_path", 10);
                viz_costmap_pub_ =
                    create_publisher<nav_msgs::msg::OccupancyGrid>(
                        "/decision/viz/inflated_costmap", map_qos);
                viz_obstacles_pub_ =
                    create_publisher<visualization_msgs::msg::MarkerArray>(
                        "/decision/viz/dynamic_obstacles", 10);
                viz_waypoints_pub_ =
                    create_publisher<visualization_msgs::msg::MarkerArray>(
                        "/decision/viz/waypoints", 10);
                viz_footprint_pub_ =
                    create_publisher<visualization_msgs::msg::Marker>(
                        "/decision/viz/robot_footprint", 10);
                viz_vel_arrow_pub_ =
                    create_publisher<visualization_msgs::msg::Marker>(
                        "/decision/viz/cmd_vel_arrow", 10);
                viz_hud_pub_ =
                    create_publisher<visualization_msgs::msg::Marker>(
                        "/decision/viz/hud_text", 10);
            }
        }
#endif

        const auto trace_path =
            declare_parameter<std::string>("trace_log_path", "");
        if (!trace_path.empty() && !trace_logger_.open(trace_path)) {
            throw std::invalid_argument("unable to open trace_log_path: " +
                                        trace_path);
        }
        if (config.dynamic_defend_scoring_enabled && backend == "mock") {
            RCLCPP_WARN(
                get_logger(),
                "dynamic_defend_scoring_enabled=true with mock backend (no "
                "costmap): scorer will fail-closed and fall back to static "
                "central_defend_points");
        }

        const auto default_tree =
            ament_index_cpp::get_package_share_directory("diesel_decision") +
            "/behavior_trees/sentry_main.xml";
        NavigationBackend &backend_ref =
#ifdef DIESEL_HAS_NAV_ENGINE
            use_diesel_ ? static_cast<NavigationBackend &>(diesel_navigation_) :
#endif
                        static_cast<NavigationBackend &>(navigation_);
        executor_ = std::make_unique<SkillExecutor>(
            backend_ref, config,
            declare_parameter<std::string>("tree_file", default_tree), policy_);
        publisher_ = create_publisher<PrototypeDecisionMsg>(
            "/decision/prototype_status", 10);
        subscriber_ = create_subscription<PrototypeWorldMsg>(
            "/decision/prototype_world", rclcpp::QoS(1),
            [this](PrototypeWorldMsg::ConstSharedPtr input) {
                latest_ = *input;
                received_ms_ = steady_ms();
                received_ = true;
            });
        if (assessment_mode_ && assessment_start_paused_) {
            external_estop_ = true;
            RCLCPP_WARN(
                get_logger(),
                "assessment_start_paused=true: 已锁定零速等待放行"
                "（核对定位与桩位后发布 /decision/emergency_stop=false 启动）");
        }
        const auto estop_qos =
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
        estop_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/decision/emergency_stop", estop_qos,
            [this](std_msgs::msg::Bool::ConstSharedPtr input) {
                external_estop_ = input->data;
            });
        timer_ = create_wall_timer(std::chrono::milliseconds(period),
                                   [this] { step(); });
        RCLCPP_INFO(
            get_logger(),
            "diesel_decision_node started: backend=%s assessment_mode=%s "
            "start_paused=%s max_linear=%.2f cmd_vel_frame=%s pose_source=%s "
            "viz=%s",
            backend.c_str(), assessment_mode_ ? "true" : "false",
            assessment_start_paused_ ? "true" : "false",
            assessment_max_linear_mps_, cmd_vel_frame_.c_str(),
            pose_source_.c_str(), viz_enabled_ ? "true" : "false");
    }

    /// 退出或急停兜底：立即向底盘发布零速 Twist（仅在启用 diesel 后端时生效）。
    void publish_zero_cmd_vel()
    {
#ifdef DIESEL_HAS_NAV_ENGINE
        if (!use_diesel_ || !velocity_pub_) {
            return;
        }
        try {
            velocity_pub_->publish(geometry_msgs::msg::Twist{});
        } catch (...) {
            // 上下文销毁期间允许忽略发布异常，避免影响退出流程。
        }
#endif
    }

  private:
    double stamp_age_ms(const builtin_interfaces::msg::Time &stamp,
                        const rclcpp::Time &ros_now) const
    {
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
            (stamp.sec == 0 && stamp.nanosec == 0)) {
            return -1.0;
        }
        return static_cast<double>(
                   (ros_now - rclcpp::Time(stamp, ros_now.get_clock_type()))
                       .nanoseconds()) /
               1e6;
    }

    std::int64_t stamp_to_ns(const builtin_interfaces::msg::Time &stamp) const
    {
        return static_cast<std::int64_t>(stamp.sec) * 1000000000LL +
               static_cast<std::int64_t>(stamp.nanosec);
    }

#ifdef DIESEL_HAS_NAV_ENGINE
    void on_map(const nav_msgs::msg::OccupancyGrid &input)
    {
        diesel::nav::Costmap map;
        std::string error;
        const auto &info = input.info;
        if (input.header.frame_id != "map" ||
            info.width >
                static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
            info.height >
                static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
            !std::isfinite(info.origin.position.x) ||
            !std::isfinite(info.origin.position.y) ||
            std::abs(info.origin.orientation.x) > 1e-6 ||
            std::abs(info.origin.orientation.y) > 1e-6 ||
            std::abs(info.origin.orientation.z) > 1e-6 ||
            std::abs(info.origin.orientation.w - 1.0) > 1e-6 ||
            input.data.size() !=
                static_cast<std::size_t>(info.width) * info.height ||
            !map.init(static_cast<int>(info.width),
                      static_cast<int>(info.height), info.resolution,
                      {info.origin.position.x, info.origin.position.y},
                      &error)) {
            RCLCPP_ERROR(get_logger(), "invalid navigation map");
            diesel_navigation_.invalidate_map();
            costmap_viz_dirty_ = true;
            return;
        }
        // 已有有效地图且正在导航时跳过重复有效静态图重拷贝，避免 18
        // 万格无意义开销。
        if (diesel_navigation_.has_map() &&
            (navigation_busy(diesel_navigation_.status()) ||
             diesel_navigation_.route_active())) {
            return;
        }
        for (int y = 0; y < map.height(); ++y) {
            for (int x = 0; x < map.width(); ++x) {
                const int value =
                    input.data[static_cast<std::size_t>(y) * info.width + x];
                map.set_cost(x, y,
                             value < 0     ? diesel::nav::kCostUnknown
                             : value >= 65 ? diesel::nav::kCostLethal
                                           : diesel::nav::kCostFree);
            }
        }
        if (!diesel_navigation_.set_map(map)) {
            RCLCPP_WARN(get_logger(),
                        "navigation map update skipped or rejected");
        } else {
            costmap_viz_dirty_ = true;
        }
    }

    void on_odom(const nav_msgs::msg::Odometry &input)
    {
        const auto now_local = steady_ms();
        // 当 pose_source==auto 且 L3 localization/state 处于活跃流时，禁止 odom
        // 越权覆盖 localization/state 的 pose_valid 安全否决。
        if (pose_source_ == "auto" && loc_state_seen_ &&
            now_local >= loc_state_rx_ms_ &&
            now_local - loc_state_rx_ms_ <= policy_.max_pose_age_ms * 2) {
            return;
        }
        const double age_ms =
            stamp_age_ms(input.header.stamp, get_clock()->now());
        if (input.header.frame_id != "map" || !std::isfinite(age_ms) ||
            age_ms < 0.0 ||
            age_ms > static_cast<double>(policy_.max_pose_age_ms)) {
            return;
        }
        const auto &p = input.pose.pose.position;
        const auto &q = input.pose.pose.orientation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        const bool finite = std::isfinite(p.x) && std::isfinite(p.y) &&
                            std::isfinite(q.x) && std::isfinite(q.y) &&
                            std::isfinite(q.z) && std::isfinite(q.w) &&
                            std::isfinite(yaw);
        diesel_navigation_.set_pose({p.x, p.y, yaw}, now_local);
        if (!finite) {
            odom_pose_.reset();
            return;
        }
        odom_pose_ = NavigationGoal{"map", p.x, p.y, yaw};
        odom_pose_ms_ = now_local;
        loc_health_label_ = "ODOM_OK";
    }

#ifdef DIESEL_HAS_LOCALIZATION_MSGS
    void on_localization_state(
        const diesel_localization_ros::msg::LocalizationState &input)
    {
        const auto now_local = steady_ms();
        loc_state_seen_ = true;
        loc_state_rx_ms_ = now_local;

        using LocMsg = diesel_localization_ros::msg::LocalizationState;
        const double age_ms =
            stamp_age_ms(input.header.stamp, get_clock()->now());
        const bool age_sec_ok =
            std::isfinite(input.age_sec) && input.age_sec >= 0.0 &&
            input.age_sec * 1000.0 <=
                static_cast<double>(policy_.max_pose_age_ms);
        const auto &p = input.pose.pose.position;
        const auto &q = input.pose.pose.orientation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        const bool finite = std::isfinite(p.x) && std::isfinite(p.y) &&
                            std::isfinite(q.x) && std::isfinite(q.y) &&
                            std::isfinite(q.z) && std::isfinite(q.w) &&
                            std::isfinite(yaw);

        const bool state_ok = input.pose_valid &&
                              input.state != LocMsg::STATE_LOST &&
                              input.state != LocMsg::STATE_INITIALIZING;
        if (input.header.frame_id != "map" || !state_ok || !finite ||
            !std::isfinite(age_ms) || age_ms < 0.0 ||
            age_ms > static_cast<double>(policy_.max_pose_age_ms) ||
            !age_sec_ok) {
            diesel_navigation_.invalidate_pose();
            odom_pose_.reset();
            loc_health_label_ =
                input.state == LocMsg::STATE_INITIALIZING ? "LOC_INIT"
                : input.state == LocMsg::STATE_LOST       ? "LOC_LOST"
                                                          : "LOC_INVALID";
            return;
        }
        diesel_navigation_.set_pose({p.x, p.y, yaw}, now_local);
        odom_pose_ = NavigationGoal{"map", p.x, p.y, yaw};
        odom_pose_ms_ = now_local;
        loc_health_label_ =
            input.state == LocMsg::STATE_DEGRADED ? "LOC_DEGRADED" : "LOC_OK";
    }

    void on_localization_obstacles(
        const diesel_localization_ros::msg::DynamicObstacleArray &input)
    {
        const double age_ms =
            stamp_age_ms(input.header.stamp, get_clock()->now());
        if (input.header.frame_id != "map" || !std::isfinite(age_ms) ||
            age_ms < 0.0 ||
            age_ms > static_cast<double>(dynamic_obstacle_ttl_ms_)) {
            return;
        }
        const std::int64_t stamp_ns = stamp_to_ns(input.header.stamp);
        // 拒绝重复或倒退时间戳快照，禁止过期重发延长动态障碍 TTL。
        if (has_dyn_obs_stamp_ && stamp_ns <= last_dyn_obs_stamp_ns_) {
            return;
        }
        std::vector<diesel::nav::DynamicObstacle> parsed;
        parsed.reserve(input.obstacles.size());
        for (const auto &obs : input.obstacles) {
            if (!std::isfinite(obs.centroid.x) ||
                !std::isfinite(obs.centroid.y) || !std::isfinite(obs.size.x) ||
                !std::isfinite(obs.size.y) || !std::isfinite(obs.confidence) ||
                obs.confidence < dynamic_obstacle_min_conf_) {
                continue;
            }
            const double half_diag =
                0.5 * std::hypot(std::max(0.0, obs.size.x),
                                 std::max(0.0, obs.size.y));
            const double radius =
                std::clamp(half_diag + dynamic_obstacle_padding_m_, 0.05, 2.5);
            // TTL 与单调时间戳已由 DecisionNode 在单调时钟上严格强制，此处
            // stamp_ns 传 0，避免 Costmap::stamp_obstacles 用系统时钟误杀
            // Gazebo /clock 仿真障碍。
            parsed.push_back({{obs.centroid.x, obs.centroid.y}, radius, 0});
        }
        apply_dynamic_obstacles(parsed, stamp_ns, steady_ms());
    }
#endif

    void on_circle_obstacles(const geometry_msgs::msg::PoseArray &input)
    {
        const double age_ms =
            stamp_age_ms(input.header.stamp, get_clock()->now());
        if (input.header.frame_id != "map" || !std::isfinite(age_ms) ||
            age_ms < 0.0 ||
            age_ms > static_cast<double>(dynamic_obstacle_ttl_ms_)) {
            return;
        }
        const std::int64_t stamp_ns = stamp_to_ns(input.header.stamp);
        if (has_dyn_obs_stamp_ && stamp_ns <= last_dyn_obs_stamp_ns_) {
            return;
        }
        std::vector<diesel::nav::DynamicObstacle> parsed;
        parsed.reserve(input.poses.size());
        for (const auto &p : input.poses) {
            if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y) ||
                !std::isfinite(p.position.z) || p.position.z <= 0.0) {
                continue;
            }
            const double radius = std::clamp(
                p.position.z + dynamic_obstacle_padding_m_, 0.05, 2.5);
            parsed.push_back({{p.position.x, p.position.y}, radius, 0});
        }
        apply_dynamic_obstacles(parsed, stamp_ns, steady_ms());
    }

    void apply_dynamic_obstacles(
        const std::vector<diesel::nav::DynamicObstacle> &parsed,
        std::int64_t stamp_ns, std::uint64_t now_local)
    {
        has_dyn_obs_stamp_ = true;
        last_dyn_obs_stamp_ns_ = stamp_ns;
        dynamic_obstacles_rx_ms_ = now_local;
        const bool had_obs = !diesel_navigation_.dynamic_obstacles().empty();
        (void)diesel_navigation_.set_dynamic_obstacles(parsed);
        if (had_obs || !parsed.empty()) {
            costmap_viz_dirty_ = true;
        }
    }

    void expire_dynamic_obstacles(std::uint64_t now_ms)
    {
        if (diesel_navigation_.dynamic_obstacles().empty()) {
            return;
        }
        if (now_ms < dynamic_obstacles_rx_ms_ ||
            now_ms - dynamic_obstacles_rx_ms_ > dynamic_obstacle_ttl_ms_) {
            (void)diesel_navigation_.set_dynamic_obstacles({});
            costmap_viz_dirty_ = true;
        }
    }

    void publish_cmd_vel(const diesel::nav::VelocityCommand &velocity,
                         std::uint64_t now_ms)
    {
        geometry_msgs::msg::Twist command;
        if (cmd_vel_frame_ == "base_footprint" &&
            diesel_navigation_.has_valid_pose(now_ms)) {
            const double yaw = diesel_navigation_.last_pose().yaw;
            const double c = std::cos(yaw);
            const double s = std::sin(yaw);
            command.linear.x = velocity.vx * c + velocity.vy * s;
            command.linear.y = -velocity.vx * s + velocity.vy * c;
        } else {
            command.linear.x = velocity.vx;
            command.linear.y = velocity.vy;
        }
        command.angular.z = velocity.omega;
        // fail-closed：拦截任何非有限速度输出，防止异常指令直接冲撞底盘。
        if (!std::isfinite(command.linear.x) ||
            !std::isfinite(command.linear.y) ||
            !std::isfinite(command.angular.z)) {
            command = geometry_msgs::msg::Twist{};
        }
        velocity_pub_->publish(command);
    }

    void step_assessment(std::uint64_t now_ms, const rclcpp::Time &ros_now)
    {
        diesel_navigation_.set_tunnel_enabled(!tunnel_bypass_default_);
        const bool ready = diesel_navigation_.ready(now_ms);
        std::string phase = "Idle";
        std::string reason = "AssessmentReady";
        std::string detail = "waiting_map_or_pose";
        std::size_t wp_idx = assessment_discrete_index_;
        diesel::nav::VelocityCommand map_vel{};

        if (external_estop_) {
            if (diesel_navigation_.route_active()) {
                assessment_resume_index_ = std::min(
                    assessment_waypoints_.size() - 1,
                    assessment_resume_offset_ +
                        diesel_navigation_.route_state().current_waypoint);
                diesel_navigation_.cancel_route(now_ms);
            }
            if (navigation_busy(diesel_navigation_.status())) {
                diesel_navigation_.cancel(now_ms);
            }
            phase = "Idle";
            reason = "EmergencyStop";
            detail = "external_emergency_stop";
        } else if (assessment_finished_ && !assessment_loop_) {
            phase = "Succeeded";
            reason = "AssessmentCompleted";
            detail = "slalom_completed";
            wp_idx = assessment_waypoints_.size();
        } else if (!ready) {
            if (diesel_navigation_.route_active()) {
                assessment_resume_index_ = std::min(
                    assessment_waypoints_.size() - 1,
                    assessment_resume_offset_ +
                        diesel_navigation_.route_state().current_waypoint);
                diesel_navigation_.cancel_route(now_ms);
            }
            if (navigation_busy(diesel_navigation_.status())) {
                diesel_navigation_.cancel(now_ms);
            }
            phase = "Idle";
            reason = diesel_navigation_.has_map() ? "PoseInvalidOrStale"
                                                  : "MapUnavailable";
            detail = diesel_navigation_.has_map() ? "waiting_valid_pose"
                                                  : "waiting_map";
        } else if (assessment_continuous_) {
            if (!diesel_navigation_.route_active()) {
                if (assessment_last_fail_ms_ > 0 &&
                    now_ms >= assessment_last_fail_ms_ &&
                    now_ms - assessment_last_fail_ms_ <
                        kAssessmentRetryCooldownMs) {
                    phase = "Failed";
                    reason = "RouteRetryCooldown";
                    detail = "waiting_replan_cooldown";
                } else {
                    const std::size_t start_idx =
                        std::min(assessment_resume_index_,
                                 assessment_waypoints_.size() - 1);
                    std::vector<NavigationGoal> remaining(
                        assessment_waypoints_.begin() +
                            static_cast<std::ptrdiff_t>(start_idx),
                        assessment_waypoints_.end());
                    RouteOptions opts;
                    // 若从中途续跑循环路线，先跑完剩余半圈再恢复整圈循环。
                    opts.loop = assessment_loop_ && (start_idx == 0);
                    opts.waypoint_pass_radius_m = assessment_pass_radius_m_;
                    opts.goal_tolerance_m = assessment_goal_tol_m_;
                    opts.window_length_m = assessment_window_len_m_;
                    if (diesel_navigation_.start_route(remaining, now_ms,
                                                       opts)) {
                        assessment_resume_offset_ = start_idx;
                        assessment_last_fail_ms_ = 0;
                        if (!assessment_timer_started_) {
                            assessment_timer_started_ = true;
                            assessment_run_start_ms_ = now_ms;
                        }
                        RCLCPP_INFO(get_logger(),
                                    "考核连续路线启动：航点数=%zu（从 #%zu "
                                    "续行），loop=%s",
                                    assessment_waypoints_.size(), start_idx + 1,
                                    assessment_loop_ ? "true" : "false");
                    } else {
                        assessment_last_fail_ms_ = now_ms;
                        phase = "Failed";
                        reason = "RoutePlanFailed";
                        detail = diesel::nav::to_string(
                            diesel_navigation_.route_state().last_error);
                    }
                }
            }
            if (diesel_navigation_.route_active()) {
                diesel_navigation_.poll_route(now_ms);
                const auto st = diesel_navigation_.route_state();
                wp_idx =
                    std::min(assessment_waypoints_.size(),
                             assessment_resume_offset_ + st.current_waypoint);
                assessment_resume_index_ =
                    std::min(wp_idx, assessment_waypoints_.size() - 1);
                assessment_elapsed_s_ =
                    static_cast<double>(now_ms - assessment_run_start_ms_) /
                    1000.0;
                if (st.status == NavigationStatus::Succeeded) {
                    if (assessment_loop_) {
                        assessment_resume_index_ = 0;
                        assessment_resume_offset_ = 0;
                        phase = "Running";
                        reason = "AssessmentLapRestart";
                        detail = "restarting_full_loop";
                    } else {
                        assessment_finished_ = true;
                        phase = "Succeeded";
                        reason = "AssessmentCompleted";
                        detail = "slalom_completed";
                        RCLCPP_INFO(get_logger(),
                                    "考核路线完成！总用时=%.2f s，里程=%.2f "
                                    "m，重规划=%d 次",
                                    assessment_elapsed_s_, st.total_distance_m,
                                    st.replan_count);
                    }
                } else if (st.status == NavigationStatus::Failed) {
                    assessment_last_fail_ms_ = now_ms;
                    phase = "Failed";
                    reason = "RouteExecutionFailed";
                    detail = diesel::nav::to_string(st.last_error);
                } else {
                    phase = "Running";
                    reason = "AssessmentRouteRunning";
                    detail = "following_continuous_route";
                    map_vel = diesel_navigation_.command();
                }
            }
        } else {
            // 逐航点常规模式（供需要停靠检验的演示路线使用）。
            diesel_navigation_.poll(now_ms);
            if (!assessment_timer_started_) {
                assessment_timer_started_ = true;
                assessment_run_start_ms_ = now_ms;
            }
            const auto st = diesel_navigation_.status();
            if (st == NavigationStatus::Succeeded) {
                ++assessment_discrete_index_;
                if (assessment_discrete_index_ >=
                    assessment_waypoints_.size()) {
                    if (assessment_loop_) {
                        assessment_discrete_index_ = 0;
                    } else {
                        assessment_finished_ = true;
                    }
                }
            }
            if (assessment_finished_) {
                phase = "Succeeded";
                reason = "AssessmentCompleted";
                detail = "discrete_route_completed";
                wp_idx = assessment_waypoints_.size();
            } else {
                if (!navigation_busy(diesel_navigation_.status())) {
                    (void)diesel_navigation_.start(
                        assessment_waypoints_[assessment_discrete_index_],
                        now_ms);
                }
                assessment_elapsed_s_ =
                    static_cast<double>(now_ms - assessment_run_start_ms_) /
                    1000.0;
                wp_idx = assessment_discrete_index_;
                if (diesel_navigation_.status() == NavigationStatus::Running) {
                    phase = "Running";
                    reason = "AssessmentWaypointRunning";
                    detail = "following_waypoint";
                    map_vel = diesel_navigation_.command();
                } else {
                    phase = "Failed";
                    reason = "WaypointPlanFailed";
                    detail =
                        diesel::nav::to_string(diesel_navigation_.last_error());
                }
            }
        }

        publish_cmd_vel(map_vel, now_ms);
        if (viz_enabled_) {
            publish_visualization(now_ms, ros_now, map_vel, phase, reason,
                                  wp_idx);
        }

        PrototypeDecisionMsg output;
        output.header.stamp = ros_now;
        output.skill = "Patrol";
        output.effective_skill = phase == "Running" ? "Patrol" : "Hold";
        output.reason = reason;
        output.dispatch_reason = reason;
        output.skill_failures = 0;
        output.active_skill = phase == "Running" ? "Patrol" : "Hold";
        output.phase = phase;
        output.detail = detail;
        output.chassis_mode = phase == "Running" ? "FastMove" : "Stop";
        output.aim_policy = "None";
        output.fire_policy = "HoldFire";
        output.tunnel_bypass_active = tunnel_bypass_default_;
        output.patrol_index = static_cast<std::uint32_t>(wp_idx);
        publisher_->publish(output);
    }

    void publish_visualization(std::uint64_t now_ms,
                               const rclcpp::Time &ros_now,
                               const diesel::nav::VelocityCommand &map_vel,
                               const std::string &phase,
                               const std::string &reason,
                               std::size_t current_wp_idx)
    {
        const bool pose_ok = diesel_navigation_.has_valid_pose(now_ms);
        const auto pose = diesel_navigation_.last_pose();

        // 1) 定位：实走轨迹（Path）与 593 mm 实体车体足迹（Marker）。
        if (pose_ok) {
            if (trail_msg_.poses.empty() ||
                std::hypot(pose.x - trail_msg_.poses.back().pose.position.x,
                           pose.y - trail_msg_.poses.back().pose.position.y) >=
                    kTrailMinStepM) {
                geometry_msgs::msg::PoseStamped ps;
                ps.header.stamp = ros_now;
                ps.header.frame_id = "map";
                ps.pose.position.x = pose.x;
                ps.pose.position.y = pose.y;
                ps.pose.position.z = 0.02;
                ps.pose.orientation.z = std::sin(pose.yaw * 0.5);
                ps.pose.orientation.w = std::cos(pose.yaw * 0.5);
                if (trail_msg_.poses.size() >= kTrailMaxPoints) {
                    trail_msg_.poses.erase(trail_msg_.poses.begin());
                }
                trail_msg_.poses.push_back(ps);
            }
            trail_msg_.header.stamp = ros_now;
            trail_msg_.header.frame_id = "map";
            viz_trail_pub_->publish(trail_msg_);

            visualization_msgs::msg::Marker fp;
            fp.header.stamp = ros_now;
            fp.header.frame_id = "map";
            fp.ns = "robot_footprint";
            fp.id = 0;
            fp.type = visualization_msgs::msg::Marker::CUBE;
            fp.action = visualization_msgs::msg::Marker::ADD;
            fp.pose.position.x = pose.x;
            fp.pose.position.y = pose.y;
            fp.pose.position.z = kRobotHeightM * 0.5;
            fp.pose.orientation.z = std::sin(pose.yaw * 0.5);
            fp.pose.orientation.w = std::cos(pose.yaw * 0.5);
            fp.scale.x = kRobotLengthM;
            fp.scale.y = kRobotWidthM;
            fp.scale.z = kRobotHeightM;
            fp.color.r = 0.15f;
            fp.color.g = 0.55f;
            fp.color.b = 0.95f;
            fp.color.a = 0.72f;
            viz_footprint_pub_->publish(fp);
        }

        // 2) 避障：实时膨胀代价图（节流 4 Hz / 变化立即补发）与动态障碍红圈。
        if (diesel_navigation_.has_map() &&
            (costmap_viz_dirty_ || last_costmap_viz_ms_ == 0 ||
             now_ms - last_costmap_viz_ms_ >= kCostmapVizPeriodMs)) {
            const auto &qmap = diesel_navigation_.query_map();
            nav_msgs::msg::OccupancyGrid grid;
            grid.header.stamp = ros_now;
            grid.header.frame_id = "map";
            grid.info.resolution = static_cast<float>(qmap.resolution());
            grid.info.width = static_cast<std::uint32_t>(qmap.width());
            grid.info.height = static_cast<std::uint32_t>(qmap.height());
            grid.info.origin.position.x = qmap.origin().x;
            grid.info.origin.position.y = qmap.origin().y;
            grid.info.origin.orientation.w = 1.0;
            grid.data.resize(static_cast<std::size_t>(qmap.width()) *
                             static_cast<std::size_t>(qmap.height()));
            for (int y = 0; y < qmap.height(); ++y) {
                for (int x = 0; x < qmap.width(); ++x) {
                    const std::uint8_t c = qmap.cost_at(x, y);
                    std::int8_t occ = 0;
                    if (c == diesel::nav::kCostUnknown) {
                        occ = -1;
                    } else if (c >= diesel::nav::kCostReserved) {
                        occ = 100;
                    } else if (c > diesel::nav::kCostFree) {
                        occ = static_cast<std::int8_t>(
                            1 + (static_cast<int>(c - 2) * 98) / 250);
                    }
                    grid.data[static_cast<std::size_t>(y) *
                                  static_cast<std::size_t>(qmap.width()) +
                              static_cast<std::size_t>(x)] = occ;
                }
            }
            viz_costmap_pub_->publish(grid);
            costmap_viz_dirty_ = false;
            last_costmap_viz_ms_ = now_ms;
        }

        {
            visualization_msgs::msg::MarkerArray obs_arr;
            visualization_msgs::msg::Marker clear_all;
            clear_all.header.stamp = ros_now;
            clear_all.header.frame_id = "map";
            clear_all.ns = "dynamic_obstacles";
            clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
            obs_arr.markers.push_back(clear_all);
            int id = 1;
            for (const auto &obs : diesel_navigation_.dynamic_obstacles()) {
                visualization_msgs::msg::Marker cyl;
                cyl.header.stamp = ros_now;
                cyl.header.frame_id = "map";
                cyl.ns = "dynamic_obstacles";
                cyl.id = id++;
                cyl.type = visualization_msgs::msg::Marker::CYLINDER;
                cyl.action = visualization_msgs::msg::Marker::ADD;
                cyl.pose.position.x = obs.center.x;
                cyl.pose.position.y = obs.center.y;
                cyl.pose.position.z = 0.25;
                cyl.pose.orientation.w = 1.0;
                cyl.scale.x = obs.radius * 2.0;
                cyl.scale.y = obs.radius * 2.0;
                cyl.scale.z = 0.50;
                cyl.color.r = 0.95f;
                cyl.color.g = 0.15f;
                cyl.color.b = 0.15f;
                cyl.color.a = 0.65f;
                obs_arr.markers.push_back(cyl);
            }
            viz_obstacles_pub_->publish(obs_arr);
        }

        // 3) 路径规划：当前规划路径（Path）与航点/标志物标牌（MarkerArray）。
        {
            nav_msgs::msg::Path path_msg;
            path_msg.header.stamp = ros_now;
            path_msg.header.frame_id = "map";
            const auto &active_p = diesel_navigation_.active_path();
            path_msg.poses.reserve(active_p.size());
            for (const auto &pt : active_p) {
                geometry_msgs::msg::PoseStamped ps;
                ps.header = path_msg.header;
                ps.pose.position.x = pt.x;
                ps.pose.position.y = pt.y;
                ps.pose.position.z = 0.06;
                ps.pose.orientation.z = std::sin(pt.yaw * 0.5);
                ps.pose.orientation.w = std::cos(pt.yaw * 0.5);
                path_msg.poses.push_back(ps);
            }
            viz_planned_path_pub_->publish(path_msg);
        }

        {
            visualization_msgs::msg::MarkerArray wp_arr;
            visualization_msgs::msg::Marker clear_wp;
            clear_wp.header.stamp = ros_now;
            clear_wp.header.frame_id = "map";
            clear_wp.ns = "waypoints";
            clear_wp.action = visualization_msgs::msg::Marker::DELETEALL;
            wp_arr.markers.push_back(clear_wp);

            const auto &wps = assessment_waypoints_;
            int mid = 1;
            for (std::size_t i = 0; i < wps.size(); ++i) {
                visualization_msgs::msg::Marker sphere;
                sphere.header.stamp = ros_now;
                sphere.header.frame_id = "map";
                sphere.ns = "waypoints";
                sphere.id = mid++;
                sphere.type = visualization_msgs::msg::Marker::SPHERE;
                sphere.action = visualization_msgs::msg::Marker::ADD;
                sphere.pose.position.x = wps[i].x;
                sphere.pose.position.y = wps[i].y;
                sphere.pose.position.z = 0.12;
                sphere.pose.orientation.w = 1.0;
                const bool passed = i < current_wp_idx;
                const bool active = i == current_wp_idx;
                sphere.scale.x = active ? 0.28 : 0.20;
                sphere.scale.y = active ? 0.28 : 0.20;
                sphere.scale.z = active ? 0.28 : 0.20;
                if (passed) {
                    sphere.color.r = 0.15f;
                    sphere.color.g = 0.85f;
                    sphere.color.b = 0.25f;
                } else if (active) {
                    sphere.color.r = 1.00f;
                    sphere.color.g = 0.82f;
                    sphere.color.b = 0.05f;
                } else {
                    sphere.color.r = 0.65f;
                    sphere.color.g = 0.68f;
                    sphere.color.b = 0.72f;
                }
                sphere.color.a = 0.90f;
                wp_arr.markers.push_back(sphere);

                visualization_msgs::msg::Marker txt;
                txt.header = sphere.header;
                txt.ns = "waypoints";
                txt.id = mid++;
                txt.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
                txt.action = visualization_msgs::msg::Marker::ADD;
                txt.pose.position.x = wps[i].x;
                txt.pose.position.y = wps[i].y;
                txt.pose.position.z = 0.42;
                txt.pose.orientation.w = 1.0;
                txt.scale.z = 0.22;
                txt.color.r = 1.0f;
                txt.color.g = 1.0f;
                txt.color.b = 1.0f;
                txt.color.a = 0.95f;
                txt.text = (i + 1 == wps.size())
                               ? "FINISH"
                               : ("W" + std::to_string(i + 1));
                wp_arr.markers.push_back(txt);
            }
            for (std::size_t k = 0; k < assessment_cones_.size(); ++k) {
                const auto &cone = assessment_cones_[k];
                visualization_msgs::msg::Marker pylon;
                pylon.header.stamp = ros_now;
                pylon.header.frame_id = "map";
                pylon.ns = "waypoints";
                pylon.id = mid++;
                pylon.type = visualization_msgs::msg::Marker::CYLINDER;
                pylon.action = visualization_msgs::msg::Marker::ADD;
                pylon.pose.position.x = cone.x;
                pylon.pose.position.y = cone.y;
                pylon.pose.position.z = 0.30;
                pylon.pose.orientation.w = 1.0;
                pylon.scale.x = cone.radius * 2.0;
                pylon.scale.y = cone.radius * 2.0;
                pylon.scale.z = 0.60;
                pylon.color.r = 1.00f;
                pylon.color.g = 0.42f;
                pylon.color.b = 0.05f;
                pylon.color.a = 0.95f;
                wp_arr.markers.push_back(pylon);
            }
            viz_waypoints_pub_->publish(wp_arr);
        }

        // 4) 自主移动：实时速度矢量箭头（map 坐标系）与状态 HUD 文本看板。
        {
            const double speed = std::hypot(map_vel.vx, map_vel.vy);
            visualization_msgs::msg::Marker arrow;
            arrow.header.stamp = ros_now;
            arrow.header.frame_id = "map";
            arrow.ns = "cmd_vel_arrow";
            arrow.id = 0;
            arrow.type = visualization_msgs::msg::Marker::ARROW;
            if (pose_ok && speed > 0.02) {
                arrow.action = visualization_msgs::msg::Marker::ADD;
                geometry_msgs::msg::Point p0;
                p0.x = pose.x;
                p0.y = pose.y;
                p0.z = 0.30;
                geometry_msgs::msg::Point p1;
                p1.x = pose.x + map_vel.vx * 0.55;
                p1.y = pose.y + map_vel.vy * 0.55;
                p1.z = 0.30;
                arrow.points = {p0, p1};
                arrow.scale.x = 0.07;
                arrow.scale.y = 0.14;
                arrow.scale.z = 0.18;
                arrow.color.r = 0.10f;
                arrow.color.g = 0.95f;
                arrow.color.b = 0.35f;
                arrow.color.a = 0.95f;
            } else {
                arrow.action = visualization_msgs::msg::Marker::DELETE;
            }
            viz_vel_arrow_pub_->publish(arrow);

            visualization_msgs::msg::Marker hud;
            hud.header.stamp = ros_now;
            hud.header.frame_id = "map";
            hud.ns = "hud_text";
            hud.id = 0;
            hud.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            hud.action = visualization_msgs::msg::Marker::ADD;
            hud.pose.position.x = pose_ok ? pose.x : 6.0;
            hud.pose.position.y = pose_ok ? pose.y + 0.55 : 4.0;
            hud.pose.position.z = 0.90;
            hud.pose.orientation.w = 1.0;
            hud.scale.z = 0.24;
            hud.color.r = external_estop_ ? 1.0f : 0.95f;
            hud.color.g = external_estop_ ? 0.25f : 0.98f;
            hud.color.b = external_estop_ ? 0.25f : 1.0f;
            hud.color.a = 0.95f;
            char buf[256];
            std::snprintf(
                buf, sizeof(buf),
                "[%s] %s | WP %zu/%zu | t=%.2fs | v=%.2fm/s | %s | obs=%zu%s",
                assessment_mode_ ? "ASSESS" : "MATCH", phase.c_str(),
                current_wp_idx, assessment_waypoints_.size(),
                assessment_elapsed_s_, speed,
                pose_ok ? loc_health_label_.c_str() : "POSE_STALE",
                diesel_navigation_.dynamic_obstacles().size(),
                external_estop_ ? " | ESTOP" : "");
            hud.text = buf;
            if (phase == "Failed") {
                hud.text += " (" + reason + ")";
            }
            viz_hud_pub_->publish(hud);
        }
    }
#endif

    void step()
    {
        const auto now_ms = steady_ms();
        const auto ros_now = get_clock()->now();
#ifdef DIESEL_HAS_NAV_ENGINE
        if (use_diesel_) {
            expire_dynamic_obstacles(now_ms);
            if (assessment_mode_) {
                step_assessment(now_ms, ros_now);
                return;
            }
        }
#endif

        auto age_ms = [this, &ros_now](const builtin_interfaces::msg::Time &s) {
            return stamp_age_ms(s, ros_now);
        };
        auto to_mono = [now_ms](double age) -> std::uint64_t {
            if (!std::isfinite(age) || age <= 0.0) {
                return now_ms;
            }
            if (age >= static_cast<double>(now_ms)) {
                return 0;
            }
            return now_ms - static_cast<std::uint64_t>(age);
        };

        WorldSnapshot world;
        const double age = received_ ? age_ms(latest_.header.stamp) : -1.0;
        const bool stamp_valid =
            received_ && latest_.valid && std::isfinite(age) && age >= 0.0;
        if (!stamp_valid) {
            world.valid = false;
            world.timestamp_ms = received_ms_;
        } else if (age > static_cast<double>(policy_.max_snapshot_age_ms)) {
            const std::uint64_t stamp_ms = to_mono(age);
            world.timestamp_ms = std::min(received_ms_, stamp_ms);
            world.valid =
                (now_ms >= world.timestamp_ms &&
                 now_ms - world.timestamp_ms > policy_.max_snapshot_age_ms);
        } else {
            world.valid = true;
            world.timestamp_ms = std::min(received_ms_, to_mono(age));
        }
        world.match_phase = match_phase_from_wire(latest_.match_phase);
        world.robot_life_state = robot_life_from_wire(latest_.robot_life_state);
        world.hp_ratio = latest_.hp_ratio;
        world.ammo = latest_.ammo;
        world.navigation_available = latest_.navigation_available;
#ifdef DIESEL_HAS_NAV_ENGINE
        if (use_diesel_) {
            world.navigation_available &= diesel_navigation_.ready(now_ms);
        }
#endif
        world.main_zone_captured = latest_.main_zone_captured;

        // 0x0201（10 Hz）：robot_id 与供电状态。
        world.hardware.robot_id = latest_.robot_id;
        world.hardware.team_side = team_side_from_robot_id(latest_.robot_id);
        const double status_age = age_ms(latest_.status_stamp);
        if (latest_.status_valid && status_age >= 0.0 &&
            status_age <= static_cast<double>(policy_.max_fast_age_ms) &&
            static_cast<double>(now_ms) >= status_age) {
            world.hardware.status_valid = true;
            world.hardware.status_timestamp_ms = to_mono(status_age);
            world.hardware.current_hp = latest_.current_hp;
            world.hardware.max_hp = latest_.max_hp;
            world.hardware.gimbal_power_on = latest_.gimbal_power_on;
            world.hardware.chassis_power_on = latest_.chassis_power_on;
            world.hardware.shooter_power_on = latest_.shooter_power_on;
        }

        // 0x0001（1 Hz）：比赛剩余时间。
        const double time_age = age_ms(latest_.match_time_stamp);
        if (latest_.match_time_valid && time_age >= 0.0 &&
            time_age <= static_cast<double>(policy_.max_event_age_ms) &&
            static_cast<double>(now_ms) >= time_age) {
            world.metrics.match_time_valid = true;
            world.metrics.match_time_timestamp_ms = to_mono(time_age);
            world.metrics.stage_remain_time_s = latest_.stage_remain_time_s;
        }

        // 0x0003（3 Hz）：双方控制度与总伤害差。
        const double score_age = age_ms(latest_.score_stamp);
        if (latest_.score_valid && score_age >= 0.0 &&
            score_age <= static_cast<double>(policy_.max_medium_age_ms) &&
            static_cast<double>(now_ms) >= score_age) {
            world.metrics.score_valid = true;
            world.metrics.score_timestamp_ms = to_mono(score_age);
            world.metrics.ally_control_degree = latest_.ally_control_degree;
            world.metrics.enemy_control_degree = latest_.enemy_control_degree;
            world.metrics.damage_difference = latest_.damage_difference;
        }

        // 0x0202（10 Hz）：缓冲能量与热量。
        const double ph_age = age_ms(latest_.power_heat_stamp);
        if (latest_.power_heat_valid && ph_age >= 0.0 &&
            ph_age <= static_cast<double>(policy_.max_fast_age_ms) &&
            static_cast<double>(now_ms) >= ph_age) {
            world.hardware.power_heat_valid = true;
            world.hardware.power_heat_timestamp_ms = to_mono(ph_age);
            world.hardware.buffer_energy_j = latest_.buffer_energy_j;
            world.hardware.shooter_heat = latest_.shooter_heat;
            world.hardware.shooter_heat_limit = latest_.shooter_heat_limit;
        }

        // 0x0204（3 Hz）：增益状态。
        const double buff_age = age_ms(latest_.buff_stamp);
        if (latest_.buff_valid && buff_age >= 0.0 &&
            buff_age <= static_cast<double>(policy_.max_medium_age_ms) &&
            static_cast<double>(now_ms) >= buff_age) {
            world.hardware.buff_valid = true;
            world.hardware.buff_timestamp_ms = to_mono(buff_age);
            world.hardware.cooling_buff = latest_.cooling_buff;
            world.hardware.recovery_buff = latest_.recovery_buff;
            world.hardware.defence_buff = latest_.defence_buff;
        }

        // 0x0209（3 Hz）：场地交互卡状态。
        const double rfid_age = age_ms(latest_.rfid_stamp);
        if (latest_.rfid_valid && rfid_age >= 0.0 &&
            rfid_age <= static_cast<double>(policy_.max_medium_age_ms) &&
            static_cast<double>(now_ms) >= rfid_age) {
            world.hardware.rfid_valid = true;
            world.hardware.rfid_timestamp_ms = to_mono(rfid_age);
            world.hardware.rfid_ally_supply = latest_.rfid_ally_supply;
            world.hardware.rfid_central_zone = latest_.rfid_central_zone;
            world.hardware.rfid_tunnel_buff = latest_.rfid_tunnel_buff;
        }

        // 0x0206（事件）：受击信息。
        const double hurt_age = age_ms(latest_.hurt_stamp);
        if (latest_.hurt_valid && hurt_age >= 0.0 && hurt_age <= 3000.0 &&
            static_cast<double>(now_ms) >= hurt_age) {
            world.last_hurt.valid = true;
            world.last_hurt.timestamp_ms = to_mono(hurt_age);
            world.last_hurt.armor_id = latest_.hurt_armor_id;
            world.last_hurt.deduction_reason = latest_.hurt_reason;
            world.last_hurt.hit_sequence = latest_.hurt_sequence;
            world.last_hurt.damage_hp = latest_.hurt_damage_hp;
        }

        // 0x0101（1 Hz）：中央区观测使用 max_event_age_ms（2200 ms）。
        // 严禁吞掉非法枚举、越界进度或未来/无效时间戳，确保损坏帧走 fail-closed
        // Hold。
        if (latest_.central_zone_valid) {
            auto &zone = world.central_zone;
            zone.activation =
                zone_activation_from_wire(latest_.central_zone_activation);
            zone.control = zone_control_from_wire(latest_.central_zone_control);
            zone.ally_progress = latest_.central_ally_progress;
            zone.enemy_progress = latest_.central_enemy_progress;
            zone.ally_activating = latest_.central_ally_activating;
            zone.enemy_activating = latest_.central_enemy_activating;
            zone.controlled_by_ally = latest_.central_zone_controlled_by_ally;

            const double zone_age = age_ms(latest_.central_zone_stamp);
            const bool stamp_invalid_or_future =
                latest_.central_zone_stamp.sec < 0 ||
                latest_.central_zone_stamp.nanosec >= 1000000000u ||
                (latest_.central_zone_stamp.sec == 0 &&
                 latest_.central_zone_stamp.nanosec == 0) ||
                !std::isfinite(zone_age) || zone_age < 0.0;
            if (stamp_invalid_or_future) {
                zone.valid = true;
                zone.timestamp_ms = now_ms + 1;
            } else if (zone_age <=
                           static_cast<double>(policy_.max_event_age_ms) &&
                       static_cast<double>(now_ms) >= zone_age) {
                zone.valid = true;
                zone.timestamp_ms = to_mono(zone_age);
            }
        }

        // 本机定位位姿：优先消费 PrototypeWorld 显式位姿，否则回落 diesel
        // 定位/odom。
        const double pose_age = age_ms(latest_.pose_stamp);
        if (latest_.pose_valid && std::isfinite(latest_.pose_x) &&
            std::isfinite(latest_.pose_y) && std::isfinite(latest_.pose_yaw) &&
            std::isfinite(pose_age) && pose_age >= 0.0 &&
            pose_age <= static_cast<double>(policy_.max_pose_age_ms) &&
            static_cast<double>(now_ms) >= pose_age) {
            world.pose_valid = true;
            world.pose_timestamp_ms = to_mono(pose_age);
            world.robot_pose = NavigationGoal{"map", latest_.pose_x,
                                              latest_.pose_y, latest_.pose_yaw};
        }
#ifdef DIESEL_HAS_NAV_ENGINE
        else if (use_diesel_ && odom_pose_ &&
                 channel_fresh(true, odom_pose_ms_, now_ms,
                               policy_.max_pose_age_ms)) {
            world.pose_valid = true;
            world.pose_timestamp_ms = odom_pose_ms_;
            world.robot_pose = odom_pose_;
        }
#endif

        world.enemy_visible = latest_.enemy_visible;
        world.enemy_confirmed = latest_.enemy_confirmed;
        world.emergency_stop = latest_.emergency_stop || external_estop_;
        world.target_robot_id = latest_.target_robot_id;
        const double target_age = age_ms(latest_.target_stamp);
        if (latest_.target_valid && target_age >= 0.0 &&
            target_age <= static_cast<double>(policy_.max_pose_age_ms) &&
            static_cast<double>(now_ms) >= target_age) {
            world.target_goal =
                NavigationGoal{latest_.target_frame, latest_.target_x,
                               latest_.target_y, latest_.target_yaw};
            world.target_timestamp_ms = to_mono(target_age);
        }

        // 先运行态势估计器推导虚弱、中央区进度与受击 DPS，再同步自愈状态。
        estimator_.update(world, now_ms, policy_);
        if (world.valid && now_ms >= world.timestamp_ms &&
            now_ms - world.timestamp_ms <= policy_.max_snapshot_age_ms) {
            if (world.match_phase == MatchPhase::Preparation ||
                world.match_phase == MatchPhase::Ended) {
                recovery_.notify_reset(true);
            } else if (world.robot_life_state == RobotLifeState::Dead &&
                       prev_life_state_ != RobotLifeState::Dead) {
                recovery_.notify_reset(false);
            }
            prev_life_state_ = world.robot_life_state;
        }
        state_.tunnel_bypass_active =
            tunnel_bypass_default_ || recovery_.should_bypass_tunnel();
#ifdef DIESEL_HAS_NAV_ENGINE
        if (use_diesel_) {
            const bool prev_tunnel = diesel_navigation_.tunnel_enabled();
            diesel_navigation_.set_tunnel_enabled(!state_.tunnel_bypass_active);
            if (prev_tunnel != diesel_navigation_.tunnel_enabled()) {
                costmap_viz_dirty_ = true;
            }
        }
#endif

        const auto decision = run_decision(world, now_ms, state_, policy_);
        const auto mask = compute_action_mask(world, state_, now_ms, policy_);
        const auto dispatch = recovery_.filter(decision, now_ms);
        const auto execution = executor_->tick(dispatch, world, now_ms);
#ifdef DIESEL_HAS_NAV_ENGINE
        if (use_diesel_) {
            const auto velocity = diesel_navigation_.command();
            publish_cmd_vel(velocity, now_ms);
            if (viz_enabled_) {
                publish_visualization(now_ms, ros_now, velocity,
                                      phase_text(execution.phase),
                                      decision_reason_name(dispatch.reason),
                                      execution.patrol_index);
            }
        }
#endif
        recovery_.observe(execution, now_ms);

        if (trace_logger_.is_open()) {
            DecisionTraceEntry entry;
            entry.now_ms = now_ms;
            entry.world_stamp_ms = world.timestamp_ms;
            entry.central_zone_stamp_ms = world.central_zone.timestamp_ms;
            entry.pose_stamp_ms = world.pose_timestamp_ms;
            entry.world = world;
            entry.mask = mask;
            entry.candidate = decision;
            entry.dispatched = dispatch;
            entry.state = state_;
            entry.execution_phase = phase_text(execution.phase);
            entry.execution_detail = execution.detail;
            entry.skill_failures = recovery_.failures(decision.skill);
            trace_logger_.write(entry);
        }

        PrototypeDecisionMsg output;
        output.header.stamp = ros_now;
        output.skill = skill_name(decision.skill);
        output.effective_skill = skill_name(execution.requested);
        output.reason = decision_reason_name(decision.reason);
        output.dispatch_reason = decision_reason_name(dispatch.reason);
        output.skill_failures = recovery_.failures(decision.skill);
        output.active_skill = skill_name(execution.active);
        output.phase = phase_text(execution.phase);
        output.detail = execution.detail;
        output.chassis_mode = chassis_mode_name(dispatch.chassis_mode);
        output.aim_policy = aim_policy_name(dispatch.aim_policy);
        output.fire_policy = fire_policy_name(dispatch.fire_policy);
        output.retreat_active = state_.retreat_active;
        output.weakness_recovery_active = state_.weakness_recovery_active;
        output.tunnel_bypass_active = state_.tunnel_bypass_active;
        output.patrol_index =
            static_cast<std::uint32_t>(execution.patrol_index);
        publisher_->publish(output);
    }

    // 执行器先于后端析构；当前模拟器不产生硬件运动。
    MockNavigation navigation_;
#ifdef DIESEL_HAS_NAV_ENGINE
    DieselNavigationBackend diesel_navigation_;
    bool use_diesel_ = false;
    std::optional<NavigationGoal> odom_pose_;
    std::uint64_t odom_pose_ms_ = 0;
    bool loc_state_seen_ = false;
    std::uint64_t loc_state_rx_ms_ = 0;
    std::string loc_health_label_ = "POSE_WAIT";
    bool has_dyn_obs_stamp_ = false;
    std::int64_t last_dyn_obs_stamp_ns_ = 0;
    std::uint64_t dynamic_obstacles_rx_ms_ = 0;
    bool costmap_viz_dirty_ = false;
    std::uint64_t last_costmap_viz_ms_ = 0;
    nav_msgs::msg::Path trail_msg_;
    bool assessment_finished_ = false;
    bool assessment_timer_started_ = false;
    std::uint64_t assessment_run_start_ms_ = 0;
    std::uint64_t assessment_last_fail_ms_ = 0;
    double assessment_elapsed_s_ = 0.0;
    std::size_t assessment_resume_index_ = 0;
    std::size_t assessment_resume_offset_ = 0;
    std::size_t assessment_discrete_index_ = 0;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
#ifdef DIESEL_HAS_LOCALIZATION_MSGS
    rclcpp::Subscription<diesel_localization_ros::msg::LocalizationState>::
        SharedPtr loc_state_sub_;
    rclcpp::Subscription<diesel_localization_ros::msg::DynamicObstacleArray>::
        SharedPtr loc_obstacles_sub_;
#endif
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr
        sim_obstacles_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr viz_trail_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr viz_planned_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr viz_costmap_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        viz_obstacles_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        viz_waypoints_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
        viz_footprint_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
        viz_vel_arrow_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr viz_hud_pub_;
#endif
    std::unique_ptr<SkillExecutor> executor_;
    StateEstimator estimator_;
    DecisionConfig policy_;
    DecisionState state_;
    FailureRecovery recovery_;
    DecisionTraceLogger trace_logger_;
    bool tunnel_bypass_default_ = false;
    bool assessment_mode_ = false;
    bool assessment_loop_ = false;
    bool assessment_continuous_ = true;
    double assessment_pass_radius_m_ = 0.45;
    double assessment_goal_tol_m_ = 0.18;
    double assessment_window_len_m_ = 4.5;
    bool assessment_start_paused_ = false;
    double assessment_max_linear_mps_ = 0.0;
    double assessment_max_accel_mps2_ = 0.0;
    std::vector<NavigationGoal> assessment_waypoints_;
    std::vector<ConeMarkerSpec> assessment_cones_;
    std::string cmd_vel_frame_ = "base_footprint";
    std::string pose_source_ = "auto";
    std::uint64_t dynamic_obstacle_ttl_ms_ = 500;
    double dynamic_obstacle_padding_m_ = 0.05;
    double dynamic_obstacle_min_conf_ = 0.30;
    bool viz_enabled_ = true;
    bool external_estop_ = false;
    RobotLifeState prev_life_state_ = RobotLifeState::Unknown;
    PrototypeWorldMsg latest_;
    bool received_ = false;
    std::uint64_t received_ms_ = 0;
    rclcpp::Publisher<PrototypeDecisionMsg>::SharedPtr publisher_;
    rclcpp::Subscription<PrototypeWorldMsg>::SharedPtr subscriber_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // 命名空间 diesel::decision

namespace {

std::atomic<bool> g_shutdown_requested{false};

void handle_shutdown_signal(int) { g_shutdown_requested.store(true); }

} // 匿名命名空间

int main(int argc, char **argv)
{
    g_shutdown_requested.store(false);
    // 禁用 rclcpp 默认信号处理器，确保 SIGINT/SIGTERM 时 DDS 上下文仍有效，
    // 能先将零速 Twist 刷出到底盘再销毁上下文。
    rclcpp::InitOptions init_opts;
    rclcpp::init(argc, argv, init_opts, rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, handle_shutdown_signal);
    std::signal(SIGTERM, handle_shutdown_signal);
    try {
        auto node = std::make_shared<diesel::decision::DecisionNode>();
        rclcpp::executors::SingleThreadedExecutor exec;
        exec.add_node(node);
        while (rclcpp::ok() && !g_shutdown_requested.load()) {
            exec.spin_once(std::chrono::milliseconds(20));
        }
        // 连续补发两次零速并短暂等待 DDS 刷新，避免底盘在看门狗超时前滑行。
        node->publish_zero_cmd_vel();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        node->publish_zero_cmd_vel();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        exec.remove_node(node);
        node.reset();
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}

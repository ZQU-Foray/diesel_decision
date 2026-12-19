#include "diesel/decision/decision.hpp"
#include "diesel/decision/failure_recovery.hpp"
#include "diesel/decision/mock_navigation.hpp"
#include "diesel/decision/skill_executor.hpp"
#include "diesel/decision/state_estimator.hpp"
#include "diesel/decision/trace_logger.hpp"
#include "diesel_decision/msg/prototype_decision.hpp"
#include "diesel_decision/msg/prototype_world.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#ifdef DIESEL_HAS_NAV_ENGINE
#include "diesel/decision/diesel_navigation_backend.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#endif

namespace diesel::decision {

using PrototypeDecisionMsg = diesel_decision::msg::PrototypeDecision;
using PrototypeWorldMsg = diesel_decision::msg::PrototypeWorld;

namespace {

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

} // 匿名命名空间

/// 单线程 2027 RMUL 3V3 原型决策节点；默认模拟导航，可选 diesel 核心适配器。
///
/// 话题契约：
/// - 订阅 `/decision/prototype_world` (`PrototypeWorld`)
/// - 发布 `/decision/prototype_status` (`PrototypeDecision`，含 4 通道正交意图)
/// - 启用 `backend:=diesel` 时订阅 `map`、`odom`，发布 `cmd_vel`。
///
/// 关键 ROS 2 参数契约（完整默认值见 `config/decision.yaml`）：
/// - `backend` (`string`, 默认 `"mock"`): 导航后端选择（`"mock"` 或
/// `"diesel"`）。
/// - `max_state_age_ms` / `max_event_age_ms` / `max_medium_age_ms` /
///   `max_pose_age_ms` (`int`, 毫秒): 10 Hz / 1 Hz / 3 Hz /
///   定位分级看门狗上限。
/// - `buffer_energy_eco_j` / `buffer_energy_eco_exit_j` (`int`, 焦耳):
///   底盘缓冲能量节能滞回进入与退出阈值（要求 `exit >= enter`）。
/// - `tunnel_bypass_default` (`bool`, 默认 `false`):
///   置 `true` 时开局直接绕外路并同步关闭 `DieselNavigationBackend`
///   隧道强制通行区。
/// - `dynamic_defend_scoring_enabled` (`bool`, 默认 `true`):
///   是否启用中央区动态防守评分器；当无实时代价图（如 `mock` 后端）时
///   `MapCellCost` 默认 fail-closed 并自动回落至静态 `central_defend_points`。
/// - `trace_log_path` (`string`, 默认 `""`):
///   JSONL 决策黑匣子输出路径，留空关闭；非空时启动即校验可写性，失败抛出异常。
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
            if (v.size() != 3) {
                throw std::invalid_argument("pose needs x, y, yaw");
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
                                                &nav_error) ||
                !diesel_navigation_.configure(nav_params, regions)) {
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
                    diesel::nav::Costmap map;
                    std::string error;
                    const auto &info = input->info;
                    if (input->header.frame_id != "map" ||
                        info.width > static_cast<std::uint32_t>(
                                         std::numeric_limits<int>::max()) ||
                        info.height > static_cast<std::uint32_t>(
                                          std::numeric_limits<int>::max()) ||
                        !std::isfinite(info.origin.position.x) ||
                        !std::isfinite(info.origin.position.y) ||
                        std::abs(info.origin.orientation.x) > 1e-6 ||
                        std::abs(info.origin.orientation.y) > 1e-6 ||
                        std::abs(info.origin.orientation.z) > 1e-6 ||
                        std::abs(info.origin.orientation.w - 1.0) > 1e-6 ||
                        input->data.size() !=
                            static_cast<std::size_t>(info.width) *
                                info.height ||
                        !map.init(
                            static_cast<int>(info.width),
                            static_cast<int>(info.height), info.resolution,
                            {info.origin.position.x, info.origin.position.y},
                            &error)) {
                        RCLCPP_ERROR(get_logger(), "invalid navigation map");
                        diesel_navigation_.invalidate_map();
                        return;
                    }
                    for (int y = 0; y < map.height(); ++y) {
                        for (int x = 0; x < map.width(); ++x) {
                            const int value =
                                input->data[static_cast<std::size_t>(y) *
                                                info.width +
                                            x];
                            map.set_cost(x, y,
                                         value < 0 ? diesel::nav::kCostUnknown
                                         : value >= 65
                                             ? diesel::nav::kCostLethal
                                             : diesel::nav::kCostFree);
                        }
                    }
                    if (!diesel_navigation_.set_map(map)) {
                        RCLCPP_WARN(
                            get_logger(),
                            "navigation map update skipped or rejected");
                    }
                });
            odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                "odom", 10,
                [this](nav_msgs::msg::Odometry::ConstSharedPtr input) {
                    if (input->header.frame_id != "map" ||
                        (input->header.stamp.sec == 0 &&
                         input->header.stamp.nanosec == 0) ||
                        input->header.stamp.sec < 0 ||
                        input->header.stamp.nanosec >= 1000000000u) {
                        return;
                    }
                    const double age_ms =
                        (get_clock()->now() -
                         rclcpp::Time(input->header.stamp,
                                      get_clock()->get_clock_type()))
                            .seconds() *
                        1000.0;
                    if (age_ms < 0.0 ||
                        age_ms > static_cast<double>(policy_.max_pose_age_ms)) {
                        return;
                    }
                    const auto &p = input->pose.pose.position;
                    const auto &q = input->pose.pose.orientation;
                    const double yaw =
                        std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                   1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                    const auto now_local = steady_ms();
                    const bool finite =
                        std::isfinite(p.x) && std::isfinite(p.y) &&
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
                });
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
        timer_ = create_wall_timer(std::chrono::milliseconds(period),
                                   [this] { step(); });
        RCLCPP_INFO(get_logger(), "M1 prototype runtime started: %s navigation",
                    backend.c_str());
    }

  private:
    void step()
    {
        const auto now_ms = steady_ms();
        const auto ros_now = get_clock()->now();
        auto age_ms = [&ros_now](const builtin_interfaces::msg::Time &stamp) {
            if (stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
                (stamp.sec == 0 && stamp.nanosec == 0)) {
                return -1.0;
            }
            return static_cast<double>(
                       (ros_now - rclcpp::Time(stamp, ros_now.get_clock_type()))
                           .nanoseconds()) /
                   1e6;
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
        // odom。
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
        world.emergency_stop = latest_.emergency_stop;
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
            diesel_navigation_.set_tunnel_enabled(!state_.tunnel_bypass_active);
        }
#endif

        const auto decision = run_decision(world, now_ms, state_, policy_);
        const auto mask = compute_action_mask(world, state_, now_ms, policy_);
        const auto dispatch = recovery_.filter(decision, now_ms);
        const auto execution = executor_->tick(dispatch, world, now_ms);
#ifdef DIESEL_HAS_NAV_ENGINE
        if (use_diesel_) {
            const auto velocity = diesel_navigation_.command();
            geometry_msgs::msg::Twist command;
            command.linear.x = velocity.vx;
            command.linear.y = velocity.vy;
            command.angular.z = velocity.omega;
            velocity_pub_->publish(command);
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
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
#endif
    std::unique_ptr<SkillExecutor> executor_;
    StateEstimator estimator_;
    DecisionConfig policy_;
    DecisionState state_;
    FailureRecovery recovery_;
    DecisionTraceLogger trace_logger_;
    bool tunnel_bypass_default_ = false;
    RobotLifeState prev_life_state_ = RobotLifeState::Unknown;
    PrototypeWorldMsg latest_;
    bool received_ = false;
    std::uint64_t received_ms_ = 0;
    rclcpp::Publisher<PrototypeDecisionMsg>::SharedPtr publisher_;
    rclcpp::Subscription<PrototypeWorldMsg>::SharedPtr subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // 命名空间 diesel::decision

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<diesel::decision::DecisionNode>());
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}

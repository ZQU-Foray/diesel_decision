#include "foray_decision/decision.hpp"
#include "foray_decision/failure_recovery.hpp"
#include "foray_decision/mock_navigation.hpp"
#include "foray_decision/msg/prototype_decision.hpp"
#include "foray_decision/msg/prototype_world.hpp"
#include "foray_decision/skill_executor.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#ifdef FORAY_HAS_DIESEL
#include "foray_decision/diesel_navigation_backend.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#endif

namespace foray_decision {
namespace {
std::uint64_t steady_ms()
{
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}
const char *skill_text(Skill skill)
{
    switch (skill) {
    case Skill::Hold:
        return "Hold";
    case Skill::Patrol:
        return "Patrol";
    case Skill::Retreat:
        return "Retreat";
    case Skill::Pursue:
        return "Pursue";
    case Skill::OpeningCapture:
        return "OpeningCapture";
    case Skill::DefendCentral:
        return "DefendCentral";
    case Skill::RecaptureCentral:
        return "RecaptureCentral";
    default:
        return "Invalid";
    }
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
    case msg::PrototypeWorld::MATCH_PHASE_PREPARATION:
        return MatchPhase::Preparation;
    case msg::PrototypeWorld::MATCH_PHASE_RUNNING:
        return MatchPhase::Running;
    case msg::PrototypeWorld::MATCH_PHASE_ENDED:
        return MatchPhase::Ended;
    default:
        return MatchPhase::Unknown;
    }
}

RobotLifeState robot_life_from_wire(std::uint8_t value)
{
    switch (value) {
    case msg::PrototypeWorld::ROBOT_LIFE_ALIVE:
        return RobotLifeState::Alive;
    case msg::PrototypeWorld::ROBOT_LIFE_DEAD:
        return RobotLifeState::Dead;
    case msg::PrototypeWorld::ROBOT_LIFE_WEAK:
        return RobotLifeState::Weak;
    default:
        return RobotLifeState::Unknown;
    }
}
} // 匿名命名空间

/// 单线程原型节点；默认模拟导航，可显式选用 diesel 核心适配器。
class DecisionNode : public rclcpp::Node {
  public:
    DecisionNode() : Node("foray_decision_node")
    {
        const auto backend = declare_parameter<std::string>("backend", "mock");
        if (backend != "mock" && backend != "diesel")
            throw std::invalid_argument("backend must be mock or diesel");
#ifndef FORAY_HAS_DIESEL
        if (backend == "diesel")
            throw std::invalid_argument("diesel backend was not built");
#else
        use_diesel_ = backend == "diesel";
        if (use_diesel_) {
            const auto params_file = declare_parameter<std::string>("nav_params_file", "");
            const auto robot_file = declare_parameter<std::string>("nav_robot_file", "");
            const auto regions_file = declare_parameter<std::string>("nav_regions_file", "");
            if (params_file.empty() || robot_file.empty() || regions_file.empty())
                throw std::invalid_argument("diesel backend requires navigation params, robot and regions files");
            diesel::nav::NavParams nav_params;
            std::vector<diesel::nav::RectRegion> regions;
            std::string nav_error;
            if (!diesel::nav::load_params(params_file, robot_file, &nav_params, &nav_error) ||
                !diesel::nav::load_regions_file(regions_file, &regions, &nav_error) ||
                !diesel_navigation_.configure(nav_params, regions))
                throw std::invalid_argument("invalid diesel navigation configuration: " + nav_error);
            velocity_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
            const auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
            map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
                "map", map_qos, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr input) {
                    diesel::nav::Costmap map;
                    std::string error;
                    const auto &info = input->info;
                    if (input->header.frame_id != "map" ||
                        info.width > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
                        info.height > static_cast<std::uint32_t>(std::numeric_limits<int>::max()) ||
                        !std::isfinite(info.origin.position.x) ||
                        !std::isfinite(info.origin.position.y) ||
                        std::abs(info.origin.orientation.x) > 1e-6 ||
                        std::abs(info.origin.orientation.y) > 1e-6 ||
                        std::abs(info.origin.orientation.z) > 1e-6 ||
                        std::abs(info.origin.orientation.w - 1.0) > 1e-6 ||
                        input->data.size() != static_cast<std::size_t>(info.width) * info.height ||
                        !map.init(static_cast<int>(info.width), static_cast<int>(info.height),
                                  info.resolution, {info.origin.position.x, info.origin.position.y},
                                  &error)) {
                        RCLCPP_ERROR(get_logger(), "invalid navigation map");
                        diesel_navigation_.invalidate_map();
                        return;
                    }
                    for (int y = 0; y < map.height(); ++y)
                        for (int x = 0; x < map.width(); ++x) {
                            const int value = input->data[static_cast<std::size_t>(y) * info.width + x];
                            map.set_cost(x, y, value < 0 ? diesel::nav::kCostUnknown :
                                         value >= 65 ? diesel::nav::kCostLethal : diesel::nav::kCostFree);
                        }
                    if (!diesel_navigation_.set_map(map))
                        RCLCPP_ERROR(get_logger(), "navigation map rejected");
                });
            odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
                "odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr input) {
                    if (input->header.frame_id != "map" ||
                        (input->header.stamp.sec == 0 && input->header.stamp.nanosec == 0) ||
                        input->header.stamp.sec < 0 ||
                        input->header.stamp.nanosec >= 1000000000u)
                        return;
                    const double age_ms =
                        (get_clock()->now() - rclcpp::Time(
                            input->header.stamp, get_clock()->get_clock_type())).seconds() * 1000.0;
                    if (age_ms < 0.0 || age_ms > 250.0)
                        return;
                    const auto &p = input->pose.pose.position;
                    const auto &q = input->pose.pose.orientation;
                    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                    diesel_navigation_.set_pose({p.x, p.y, yaw}, steady_ms());
                });
        }
#endif
        policy_.retreat_hp_ratio =
            declare_parameter("retreat_enter_hp_ratio", 0.30);
        policy_.retreat_exit_hp_ratio =
            declare_parameter("retreat_exit_hp_ratio", 0.50);
        policy_.opening_enabled = declare_parameter("opening_enabled", false);
        const auto age = declare_parameter("max_state_age_ms", 250);
        const auto period = declare_parameter("tick_period_ms", 50);
        const auto nav_timeout =
            declare_parameter("navigation_timeout_ms", 5000);
        const auto cancel_timeout =
            declare_parameter("cancel_timeout_ms", 1000);
        const auto recovery_timeout =
            declare_parameter("recovery_timeout_ms", 30000);
        if (age <= 0 || period <= 0 || nav_timeout <= 0 ||
            cancel_timeout <= 0 || recovery_timeout <= 0 ||
            !std::isfinite(policy_.retreat_hp_ratio) ||
            !std::isfinite(policy_.retreat_exit_hp_ratio) ||
            policy_.retreat_hp_ratio < 0 ||
            policy_.retreat_hp_ratio >= policy_.retreat_exit_hp_ratio ||
            policy_.retreat_exit_hp_ratio > 1)
            throw std::invalid_argument(
                "invalid timing or policy configuration");
        policy_.max_snapshot_age_ms = static_cast<std::uint64_t>(age);
        const auto retries = declare_parameter("failure_max_retries", 2);
        const auto cooldown = declare_parameter("failure_cooldown_ms", 2000);
        if (retries < 0 || cooldown <= 0)
            throw std::invalid_argument("invalid failure recovery parameters");
        recovery_ = FailureRecovery({static_cast<std::uint32_t>(retries),
                                     static_cast<std::uint64_t>(cooldown)});
        SkillExecutorConfig config;
        config.goal_frame = declare_parameter<std::string>("goal_frame", "map");
        config.navigation_timeout_ms = static_cast<std::uint64_t>(nav_timeout);
        config.cancel_timeout_ms = static_cast<std::uint64_t>(cancel_timeout);
        config.recovery_timeout_ms =
            static_cast<std::uint64_t>(recovery_timeout);
        config.target_max_age_ms = policy_.max_snapshot_age_ms;
        config.pursuit_replan_distance_m =
            declare_parameter("pursuit_replan_distance_m", 0.5);
        auto pose = [&config](const std::vector<double> &v) {
            if (v.size() != 3)
                throw std::invalid_argument("pose needs x, y, yaw");
            return NavigationGoal{config.goal_frame, v[0], v[1], v[2]};
        };
        const auto points = declare_parameter<std::vector<double>>(
            "patrol_points", {1., 0., 0., 2., 1., 0.});
        if (points.empty() || points.size() % 3 != 0)
            throw std::invalid_argument(
                "patrol_points must contain x,y,yaw triples");
        for (std::size_t i = 0; i < points.size(); i += 3)
            config.patrol_points.push_back(
                pose({points[i], points[i + 1], points[i + 2]}));
        config.retreat_point = pose(declare_parameter<std::vector<double>>(
            "retreat_point", {0., 0., 0.}));
        const auto opening = declare_parameter<std::vector<double>>(
            "opening_route", std::vector<double>{});
        if ((policy_.opening_enabled || !opening.empty()) && opening.size() != 9)
            throw std::invalid_argument("opening_route requires three x,y,yaw triples");
        for (std::size_t i = 0; i + 2 < opening.size(); i += 3)
            config.opening_route.push_back(
                pose({opening[i], opening[i + 1], opening[i + 2]}));
        const auto capture_timeout =
            declare_parameter("capture_timeout_ms", 30000);
        if (capture_timeout <= 0)
            throw std::invalid_argument("capture_timeout_ms must be positive");
        config.capture_timeout_ms =
            static_cast<std::uint64_t>(capture_timeout);
        const auto default_tree =
            ament_index_cpp::get_package_share_directory("foray_decision") +
            "/behavior_trees/patrol.xml";
        NavigationBackend &backend_ref =
#ifdef FORAY_HAS_DIESEL
            use_diesel_ ? static_cast<NavigationBackend &>(diesel_navigation_) :
#endif
                          static_cast<NavigationBackend &>(navigation_);
        executor_ = std::make_unique<SkillExecutor>(
            backend_ref, config,
            declare_parameter<std::string>("tree_file", default_tree), policy_);
        publisher_ = create_publisher<msg::PrototypeDecision>(
            "/decision/prototype_status", 10);
        subscriber_ = create_subscription<msg::PrototypeWorld>(
            "/decision/prototype_world", rclcpp::QoS(1),
            [this](msg::PrototypeWorld::ConstSharedPtr input) {
                latest_ = *input;
                received_ms_ = steady_ms();
                received_ = true;
            });
        timer_ = create_wall_timer(std::chrono::milliseconds(period),
                                   [this] { step(); });
        RCLCPP_INFO(get_logger(), "Prototype runtime started: %s navigation", backend.c_str());
    }

  private:
    void step()
    {
        const auto now_ms = steady_ms();
        const auto ros_now = get_clock()->now();
        auto age_ms = [&ros_now](const builtin_interfaces::msg::Time &stamp) {
            if (stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
                (stamp.sec == 0 && stamp.nanosec == 0))
                return -1.0;
            return static_cast<double>(
                       (ros_now - rclcpp::Time(stamp, ros_now.get_clock_type()))
                           .nanoseconds()) /
                   1e6;
        };
        WorldSnapshot world;
        world.timestamp_ms = received_ms_;
        const double age = received_ ? age_ms(latest_.header.stamp) : -1.;
        world.valid = received_ && latest_.valid && age >= 0 &&
                      age <= policy_.max_snapshot_age_ms;
        world.match_phase = match_phase_from_wire(latest_.match_phase);
        world.robot_life_state =
            robot_life_from_wire(latest_.robot_life_state);
        world.hp_ratio = latest_.hp_ratio;
        world.ammo = latest_.ammo;
        world.navigation_available = latest_.navigation_available;
#ifdef FORAY_HAS_DIESEL
        if (use_diesel_)
            world.navigation_available &= diesel_navigation_.ready(now_ms);
#endif
        world.main_zone_captured = latest_.main_zone_captured;
        const double zone_age = age_ms(latest_.central_zone_stamp);
        if (latest_.central_zone_valid && zone_age >= 0 &&
            zone_age <= policy_.max_snapshot_age_ms &&
            static_cast<double>(now_ms) >= zone_age) {
            auto &zone = world.central_zone;
            zone.valid = true;
            zone.timestamp_ms = now_ms - static_cast<std::uint64_t>(zone_age);
            zone.ally_progress = latest_.central_ally_progress;
            zone.enemy_progress = latest_.central_enemy_progress;
            zone.ally_activating = latest_.central_ally_activating;
            zone.enemy_activating = latest_.central_enemy_activating;
            zone.controlled_by_ally = latest_.central_zone_controlled_by_ally;
        }
        world.enemy_visible = latest_.enemy_visible;
        world.enemy_confirmed = latest_.enemy_confirmed;
        world.emergency_stop = latest_.emergency_stop;
        const double target_age = age_ms(latest_.target_stamp);
        if (latest_.target_valid && target_age >= 0 &&
            target_age <= policy_.max_snapshot_age_ms &&
            static_cast<double>(now_ms) >= target_age) {
            world.target_goal =
                NavigationGoal{latest_.target_frame, latest_.target_x,
                               latest_.target_y, latest_.target_yaw};
            world.target_timestamp_ms =
                now_ms - static_cast<std::uint64_t>(target_age);
        }
        const auto decision = run_decision(world, now_ms, state_, policy_);
        const auto dispatch = recovery_.filter(decision, now_ms);
        const auto execution = executor_->tick(dispatch, world, now_ms);
#ifdef FORAY_HAS_DIESEL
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
        msg::PrototypeDecision output;
        output.header.stamp = ros_now;
        output.skill = skill_text(decision.skill);
        output.effective_skill = skill_text(execution.requested);
        output.reason = decision_reason_name(decision.reason);
        output.dispatch_reason = decision_reason_name(dispatch.reason);
        output.skill_failures = recovery_.failures(decision.skill);
        output.active_skill = skill_text(execution.active);
        output.phase = phase_text(execution.phase);
        output.detail = execution.detail;
        output.retreat_active = state_.retreat_active;
        output.patrol_index =
            static_cast<std::uint32_t>(execution.patrol_index);
        publisher_->publish(output);
    }
    // 执行器先于后端析构；当前模拟器不产生硬件运动。
    MockNavigation navigation_;
#ifdef FORAY_HAS_DIESEL
    DieselNavigationBackend diesel_navigation_;
    bool use_diesel_ = false;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
#endif
    std::unique_ptr<SkillExecutor> executor_;
    DecisionConfig policy_;
    DecisionState state_;
    FailureRecovery recovery_;
    msg::PrototypeWorld latest_;
    bool received_ = false;
    std::uint64_t received_ms_ = 0;
    rclcpp::Publisher<msg::PrototypeDecision>::SharedPtr publisher_;
    rclcpp::Subscription<msg::PrototypeWorld>::SharedPtr subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;
};
} // 命名空间 foray_decision

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<foray_decision::DecisionNode>());
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}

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
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>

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
    case Skill::Resupply:
        return "Resupply";
    case Skill::Pursue:
        return "Pursue";
    case Skill::OpeningCapture:
        return "OpeningCapture";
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

/// 单线程原型节点，仅使用模拟导航，不下发任何硬件命令。
class DecisionNode : public rclcpp::Node {
  public:
    DecisionNode() : Node("foray_decision_node")
    {
        if (declare_parameter<std::string>("backend", "mock") != "mock")
            throw std::invalid_argument("only mock backend is implemented");
        policy_.retreat_hp_ratio =
            declare_parameter("retreat_enter_hp_ratio", 0.30);
        policy_.retreat_exit_hp_ratio =
            declare_parameter("retreat_exit_hp_ratio", 0.50);
        policy_.low_ammo_count = declare_parameter("low_ammo_count", 5);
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
            policy_.low_ammo_count < 0 ||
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
        config.supply_point = pose(declare_parameter<std::vector<double>>(
            "supply_point", {0., 1., 0.}));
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
        executor_ = std::make_unique<SkillExecutor>(
            navigation_, config,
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
        RCLCPP_INFO(get_logger(),
                    "Prototype runtime started: mock navigation only");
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
        world.supply_available = latest_.supply_available;
        world.supply_complete = latest_.supply_complete;
        world.main_zone_captured = latest_.main_zone_captured;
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

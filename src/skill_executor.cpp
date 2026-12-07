#include "diesel/decision/skill_executor.hpp"
#include "diesel/decision/state_estimator.hpp"

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/condition_node.h>

#include <cmath>
#include <filesystem>
#include <functional>
#include <stdexcept>
#include <string>
#include <utility>

namespace diesel::decision {
namespace {

constexpr double kFullHpEps = 1e-6;
// 开局断点续行时允许直接跳往出口/占领点的接近阈值（米，原型标定值）。
constexpr double kOpeningResumeProximityM = 1.5;

struct ExecutionContext {
    NavigationBackend &navigation;
    SkillExecutorConfig config;
    ExecutionContext(NavigationBackend &backend, SkillExecutorConfig settings)
        : navigation(backend), config(std::move(settings))
    {
    }
    std::uint64_t now_ms = 0;
    std::size_t index = 0;
    std::size_t opening_index = 0;
    std::size_t defend_index = 0;
    DefendPointScorer defend_scorer;
    std::optional<NavigationGoal> last_defend_canonical_goal;
    bool defend_force_shift = false;
    bool has_defend_shift_time = false;
    std::uint64_t last_defend_shift_ms = 0;
    NavigationGoal goal;
    WorldSnapshot world;
    DecisionConfig policy;
    bool available = false;
    bool cancel_requested = false;
    std::uint64_t cancel_started_ms = 0;

    NavigationGoal to_map_goal(const NavigationGoal &canonical_goal) const
    {
        return from_canonical_pose(canonical_goal, world.hardware.team_side,
                                   policy.field_length_m, policy.field_width_m);
    }

    void request_cancel()
    {
        if (!navigation_busy(navigation.status())) {
            return;
        }
        if (!cancel_requested) {
            cancel_requested = true;
            cancel_started_ms = now_ms;
            navigation.cancel(now_ms);
        }
    }

    bool cancel_expired() const
    {
        return cancel_requested && now_ms >= cancel_started_ms &&
               now_ms - cancel_started_ms >= config.cancel_timeout_ms;
    }
};

bool valid_goal(const NavigationGoal &goal, const std::string &frame)
{
    return goal.frame_id == frame && !frame.empty() && std::isfinite(goal.x) &&
           std::isfinite(goal.y) && std::isfinite(goal.yaw);
}

double distance_xy(const NavigationGoal &a, const NavigationGoal &b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}

std::size_t select_opening_resume_index(const ExecutionContext &c,
                                        DecisionReason reason)
{
    if (c.config.opening_route.size() != 3) {
        return 0;
    }
    // 隧道连续受阻切绕外路时，直接跳过隧道入口/出口，直达中央区占领点。
    if (reason == DecisionReason::TunnelBypassed) {
        return 2;
    }
    const bool pose_fresh = channel_fresh(
        c.world.pose_valid && c.world.robot_pose.has_value(),
        c.world.pose_timestamp_ms, c.now_ms, c.policy.max_pose_age_ms);
    if (!pose_fresh) {
        return 0;
    }
    const NavigationGoal canonical_pose =
        to_canonical_pose(*c.world.robot_pose, c.world.hardware.team_side,
                          c.policy.field_length_m, c.policy.field_width_m);
    const double d_entry =
        distance_xy(canonical_pose, c.config.opening_route[0]);
    const double d_exit =
        distance_xy(canonical_pose, c.config.opening_route[1]);
    const double d_zone =
        distance_xy(canonical_pose, c.config.opening_route[2]);

    // 已接近中央区或明显越过隧道出口：直接续跑到占领点，避免掉头回入口。
    if (d_zone <= d_exit || d_exit <= kOpeningResumeProximityM) {
        return d_zone <= d_exit ? 2 : 1;
    }
    if (d_exit < d_entry) {
        return 1;
    }
    return 0;
}

class RequestedSkillIs : public BT::ConditionNode {
  public:
    RequestedSkillIs(const std::string &name, const BT::NodeConfig &config)
        : BT::ConditionNode(name, config)
    {
    }
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::string>("expected"),
                BT::InputPort<std::string>("current")};
    }
    BT::NodeStatus tick() override
    {
        const auto expected = getInput<std::string>("expected");
        const auto current = getInput<std::string>("current");
        if (!expected || !current) {
            return BT::NodeStatus::FAILURE;
        }
        return *expected == *current ? BT::NodeStatus::SUCCESS
                                     : BT::NodeStatus::FAILURE;
    }
};

class OpeningStepDone : public BT::ConditionNode {
  public:
    OpeningStepDone(const std::string &name, const BT::NodeConfig &config,
                    ExecutionContext &context)
        : BT::ConditionNode(name, config), context_(context)
    {
    }
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("step")};
    }
    BT::NodeStatus tick() override
    {
        const auto step = getInput<int>("step");
        if (!step || *step < 0) {
            return BT::NodeStatus::FAILURE;
        }
        return context_.opening_index > static_cast<std::size_t>(*step)
                   ? BT::NodeStatus::SUCCESS
                   : BT::NodeStatus::FAILURE;
    }

  private:
    ExecutionContext &context_;
};

class SelectGoalBase : public BT::SyncActionNode {
  public:
    SelectGoalBase(const std::string &name, const BT::NodeConfig &config,
                   ExecutionContext &context)
        : BT::SyncActionNode(name, config), context_(context)
    {
    }
    static BT::PortsList providedPorts()
    {
        return {BT::OutputPort<std::string>("frame"),
                BT::OutputPort<double>("x"), BT::OutputPort<double>("y"),
                BT::OutputPort<double>("yaw")};
    }

  protected:
    BT::NodeStatus publish_goal(const NavigationGoal &map_goal)
    {
        context_.goal = map_goal;
        setOutput("frame", map_goal.frame_id);
        setOutput("x", map_goal.x);
        setOutput("y", map_goal.y);
        setOutput("yaw", map_goal.yaw);
        return BT::NodeStatus::SUCCESS;
    }

    ExecutionContext &context_;
};

class SelectPatrolGoal : public SelectGoalBase {
  public:
    using SelectGoalBase::SelectGoalBase;
    BT::NodeStatus tick() override
    {
        if (context_.config.patrol_points.empty()) {
            return BT::NodeStatus::FAILURE;
        }
        return publish_goal(context_.to_map_goal(
            context_.config.patrol_points.at(context_.index)));
    }
};

class SelectSupplyGoal : public SelectGoalBase {
  public:
    using SelectGoalBase::SelectGoalBase;
    BT::NodeStatus tick() override
    {
        if (!context_.config.retreat_point) {
            return BT::NodeStatus::FAILURE;
        }
        return publish_goal(
            context_.to_map_goal(*context_.config.retreat_point));
    }
};

class SelectOpeningGoal : public SelectGoalBase {
  public:
    using SelectGoalBase::SelectGoalBase;
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("step"),
                BT::OutputPort<std::string>("frame"),
                BT::OutputPort<double>("x"), BT::OutputPort<double>("y"),
                BT::OutputPort<double>("yaw")};
    }
    BT::NodeStatus tick() override
    {
        const auto step = getInput<int>("step");
        if (!step || *step < 0 ||
            static_cast<std::size_t>(*step) >=
                context_.config.opening_route.size()) {
            return BT::NodeStatus::FAILURE;
        }
        return publish_goal(context_.to_map_goal(
            context_.config.opening_route[static_cast<std::size_t>(*step)]));
    }
};

class SelectCentralGoal : public SelectGoalBase {
  public:
    using SelectGoalBase::SelectGoalBase;
    BT::NodeStatus tick() override
    {
        if (context_.config.opening_route.size() != 3) {
            return BT::NodeStatus::FAILURE;
        }
        return publish_goal(
            context_.to_map_goal(context_.config.opening_route.back()));
    }
};

class SelectCentralDefendGoal : public SelectGoalBase {
  public:
    using SelectGoalBase::SelectGoalBase;
    BT::NodeStatus tick() override
    {
        if (context_.config.dynamic_defend_scoring_enabled) {
            const CostQuery query = [this](double mx, double my) {
                MapCellCost cell;
                double cost = 0.0;
                bool lethal = false;
                if (context_.navigation.query_map_cost(mx, my, cost, lethal)) {
                    cell.valid = true;
                    cell.normalized_cost = cost;
                    cell.lethal = lethal;
                }
                return cell;
            };
            const auto best = context_.defend_scorer.select(
                context_.world, context_.policy,
                context_.config.central_defend_points,
                context_.last_defend_canonical_goal,
                context_.defend_force_shift, query,
                context_.config.defend_scorer);
            context_.defend_force_shift = false;
            if (best.valid) {
                context_.last_defend_canonical_goal = best.canonical_goal;
                return publish_goal(best.map_goal);
            }
        }
        if (!context_.config.central_defend_points.empty()) {
            const std::size_t idx =
                context_.defend_index %
                context_.config.central_defend_points.size();
            context_.last_defend_canonical_goal =
                context_.config.central_defend_points[idx];
            return publish_goal(context_.to_map_goal(
                context_.config.central_defend_points[idx]));
        }
        if (context_.config.opening_route.size() != 3) {
            return BT::NodeStatus::FAILURE;
        }
        context_.last_defend_canonical_goal =
            context_.config.opening_route.back();
        return publish_goal(
            context_.to_map_goal(context_.config.opening_route.back()));
    }
};

class SelectPursuitGoal : public SelectGoalBase {
  public:
    using SelectGoalBase::SelectGoalBase;
    BT::NodeStatus tick() override
    {
        if (!context_.world.target_goal) {
            return BT::NodeStatus::FAILURE;
        }
        // 视觉/定位提供的目标位置已处于真实 map 坐标系，不做镜像。
        return publish_goal(*context_.world.target_goal);
    }
};

class AdvanceOpeningGoal : public BT::SyncActionNode {
  public:
    AdvanceOpeningGoal(const std::string &name, const BT::NodeConfig &config,
                       ExecutionContext &context)
        : BT::SyncActionNode(name, config), context_(context)
    {
    }
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("step")};
    }
    BT::NodeStatus tick() override
    {
        const auto step = getInput<int>("step");
        if (!step || *step < 0) {
            return BT::NodeStatus::FAILURE;
        }
        const std::size_t next = static_cast<std::size_t>(*step) + 1;
        if (context_.opening_index < next) {
            context_.opening_index = next;
        }
        return BT::NodeStatus::SUCCESS;
    }

  private:
    ExecutionContext &context_;
};

class WaitForRecovery : public BT::StatefulActionNode {
  public:
    WaitForRecovery(const std::string &name, const BT::NodeConfig &config,
                    ExecutionContext &context)
        : BT::StatefulActionNode(name, config), context_(context)
    {
    }
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus onStart() override
    {
        started_ = context_.now_ms;
        return onRunning();
    }
    BT::NodeStatus onRunning() override
    {
        if (context_.world.hp_ratio + kFullHpEps >=
            context_.policy.retreat_exit_hp_ratio) {
            return BT::NodeStatus::SUCCESS;
        }
        if (context_.now_ms >= started_ &&
            context_.now_ms - started_ >= context_.config.recovery_timeout_ms) {
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }
    void onHalted() override {}

  private:
    ExecutionContext &context_;
    std::uint64_t started_ = 0;
};

class WaitForWeaknessCleared : public BT::StatefulActionNode {
  public:
    WaitForWeaknessCleared(const std::string &name,
                           const BT::NodeConfig &config,
                           ExecutionContext &context)
        : BT::StatefulActionNode(name, config), context_(context)
    {
    }
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus onStart() override
    {
        started_ = context_.now_ms;
        return onRunning();
    }
    BT::NodeStatus onRunning() override
    {
        // 必须由独立状态确认虚弱已解除（Alive）且血量回满再出山（§3.3.2.2）。
        if (context_.world.robot_life_state == RobotLifeState::Alive &&
            context_.world.hp_ratio + kFullHpEps >=
                context_.policy.retreat_exit_hp_ratio) {
            return BT::NodeStatus::SUCCESS;
        }
        if (context_.now_ms >= started_ &&
            context_.now_ms - started_ >= context_.config.recovery_timeout_ms) {
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }
    void onHalted() override {}

  private:
    ExecutionContext &context_;
    std::uint64_t started_ = 0;
};

class WaitForCapture : public BT::StatefulActionNode {
  public:
    WaitForCapture(const std::string &name, const BT::NodeConfig &config,
                   ExecutionContext &context)
        : BT::StatefulActionNode(name, config), context_(context)
    {
    }
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus onStart() override
    {
        started_ = context_.now_ms;
        return onRunning();
    }
    BT::NodeStatus onRunning() override
    {
        const bool rfid_fresh =
            channel_fresh(context_.world.hardware.rfid_valid,
                          context_.world.hardware.rfid_timestamp_ms,
                          context_.now_ms, context_.policy.max_medium_age_ms);
        const bool capture_confirmed =
            context_.world.main_zone_captured ||
            (rfid_fresh && context_.world.hardware.rfid_central_zone);
        if (capture_confirmed &&
            central_zone_usable(context_.world.central_zone, context_.now_ms,
                                context_.policy.max_event_age_ms) &&
            context_.world.central_zone.controlled_by_ally) {
            return BT::NodeStatus::SUCCESS;
        }
        if (context_.now_ms >= started_ &&
            context_.now_ms - started_ >= context_.config.capture_timeout_ms) {
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }
    void onHalted() override {}

  private:
    ExecutionContext &context_;
    std::uint64_t started_ = 0;
};

class WaitForCentralControl : public BT::StatefulActionNode {
  public:
    WaitForCentralControl(const std::string &name, const BT::NodeConfig &config,
                          ExecutionContext &context, bool remain)
        : BT::StatefulActionNode(name, config), context_(context),
          remain_(remain)
    {
    }
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus onStart() override
    {
        started_ = context_.now_ms;
        if (remain_) {
            context_.last_defend_shift_ms = context_.now_ms;
            context_.has_defend_shift_time = true;
        }
        return onRunning();
    }
    BT::NodeStatus onRunning() override
    {
        const auto &zone = context_.world.central_zone;
        if (central_zone_corrupted(zone, context_.now_ms)) {
            return BT::NodeStatus::FAILURE;
        }
        const bool zone_usable = central_zone_usable(
            zone, context_.now_ms, context_.policy.max_event_age_ms);
        if (!remain_ && !zone_usable) {
            return BT::NodeStatus::FAILURE;
        }
        // 驻守模式在 0x0101 单通道断流时保持降级保圈与拉回/躲弹，直到观测恢复。
        const bool hold_defend =
            remain_ && (!zone_usable || zone.controlled_by_ally);
        if (hold_defend || (!remain_ && zone.controlled_by_ally)) {
            if (!remain_) {
                return BT::NodeStatus::SUCCESS;
            }
            // 离区自动拉回：被敌方撞出中央区范围时返回
            // SUCCESS，下一周期立刻回点。
            const bool pose_fresh =
                channel_fresh(context_.world.pose_valid &&
                                  context_.world.robot_pose.has_value(),
                              context_.world.pose_timestamp_ms, context_.now_ms,
                              context_.policy.max_pose_age_ms);
            if (pose_fresh) {
                const NavigationGoal canonical =
                    to_canonical_pose(*context_.world.robot_pose,
                                      context_.world.hardware.team_side,
                                      context_.policy.field_length_m,
                                      context_.policy.field_width_m);
                if (distance_xy(canonical,
                                context_.policy.central_zone_center) >
                    context_.policy.central_zone_radius_m) {
                    context_.last_defend_shift_ms = context_.now_ms;
                    context_.has_defend_shift_time = true;
                    return BT::NodeStatus::SUCCESS;
                }
            }
            // 中央区多点轮换/动态重评躲
            // 42mm：使用上下文独立计时并在触发时刷新，
            // 杜绝跨周期陈旧计时或每拍重复触发 force_shift。
            const bool can_shift =
                context_.config.dynamic_defend_scoring_enabled ||
                context_.config.central_defend_points.size() > 1;
            const std::uint64_t shift_base = context_.has_defend_shift_time
                                                 ? context_.last_defend_shift_ms
                                                 : started_;
            if (can_shift && context_.now_ms >= shift_base) {
                const auto elapsed = context_.now_ms - shift_base;
                const bool periodic_shift =
                    elapsed >= context_.config.defend_reposition_interval_ms;
                const bool hurt_shift =
                    context_.world.derived.under_fire &&
                    elapsed >= context_.config.defend_hurt_reposition_min_ms;
                if (periodic_shift || hurt_shift) {
                    context_.defend_force_shift = true;
                    context_.last_defend_shift_ms = context_.now_ms;
                    context_.has_defend_shift_time = true;
                    if (!context_.config.central_defend_points.empty()) {
                        context_.defend_index =
                            (context_.defend_index + 1) %
                            context_.config.central_defend_points.size();
                    }
                    return BT::NodeStatus::SUCCESS;
                }
            }
            return BT::NodeStatus::RUNNING;
        }
        if (remain_ || (context_.now_ms >= started_ &&
                        context_.now_ms - started_ >=
                            context_.config.capture_timeout_ms)) {
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
    }
    void onHalted() override {}

  private:
    ExecutionContext &context_;
    bool remain_;
    std::uint64_t started_ = 0;
};

class NavigateToGoal : public BT::StatefulActionNode {
  public:
    NavigateToGoal(const std::string &name, const BT::NodeConfig &config,
                   ExecutionContext &context)
        : BT::StatefulActionNode(name, config), context_(context)
    {
    }
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::string>("frame"), BT::InputPort<double>("x"),
                BT::InputPort<double>("y"), BT::InputPort<double>("yaw")};
    }

    BT::NodeStatus onStart() override
    {
        // 旧目标仍在运行或取消时，绝不能开始新目标。
        if (navigation_busy(context_.navigation.status())) {
            return BT::NodeStatus::FAILURE;
        }
        const auto frame = getInput<std::string>("frame");
        const auto x = getInput<double>("x");
        const auto y = getInput<double>("y");
        const auto yaw = getInput<double>("yaw");
        if (!frame || !x || !y || !yaw) {
            return BT::NodeStatus::FAILURE;
        }
        const NavigationGoal target{*frame, *x, *y, *yaw};
        if (!valid_goal(target, context_.config.goal_frame)) {
            return BT::NodeStatus::FAILURE;
        }
        context_.goal = target;
        context_.cancel_requested = false;
        timing_out_ = false;
        started_ms_ = context_.now_ms;
        return context_.navigation.start(target, context_.now_ms)
                   ? BT::NodeStatus::RUNNING
                   : BT::NodeStatus::FAILURE;
    }

    BT::NodeStatus onRunning() override
    {
        const auto status = context_.navigation.status();
        if (timing_out_) {
            if (!navigation_busy(status) || context_.cancel_expired()) {
                return BT::NodeStatus::FAILURE;
            }
            return BT::NodeStatus::RUNNING;
        }
        if (status == NavigationStatus::Succeeded) {
            return BT::NodeStatus::SUCCESS;
        }
        if (status != NavigationStatus::Running) {
            return BT::NodeStatus::FAILURE;
        }
        if (context_.now_ms >= started_ms_ &&
            context_.now_ms - started_ms_ >=
                context_.config.navigation_timeout_ms) {
            timing_out_ = true;
            context_.request_cancel();
        }
        return BT::NodeStatus::RUNNING;
    }

    void onHalted() override { context_.request_cancel(); }

  private:
    ExecutionContext &context_;
    std::uint64_t started_ms_ = 0;
    bool timing_out_ = false;
};

std::string resolve_main_tree_path(const std::string &tree_file)
{
    const std::filesystem::path input(tree_file);
    if (std::filesystem::exists(input)) {
        return input.string();
    }
    const auto candidate = input.parent_path() / "sentry_main.xml";
    if (std::filesystem::exists(candidate)) {
        return candidate.string();
    }
    return tree_file;
}

} // 匿名命名空间

struct SkillExecutor::Impl {
    ExecutionContext context;
    DecisionConfig decision_config;
    BT::BehaviorTreeFactory factory;
    BT::Tree main_tree;
    Skill active = Skill::Hold;
    Skill previous_request = Skill::Hold;
    bool stopping = false;
    bool failed = false;
    bool completed = false;
    bool seen_time = false;
    std::uint64_t last_ms = 0;

    Impl(NavigationBackend &navigation, SkillExecutorConfig config,
         const std::string &tree_file, DecisionConfig policy_config)
        : context{navigation, std::move(config)}, decision_config(policy_config)
    {
        context.policy = policy_config;
        if (!std::isfinite(policy_config.retreat_hp_ratio) ||
            !std::isfinite(policy_config.retreat_exit_hp_ratio) ||
            policy_config.retreat_hp_ratio < 0.0 ||
            policy_config.retreat_hp_ratio >=
                policy_config.retreat_exit_hp_ratio ||
            policy_config.retreat_exit_hp_ratio > 1.0) {
            throw std::invalid_argument("invalid skill policy configuration");
        }
        if (context.config.patrol_points.empty() ||
            context.config.navigation_timeout_ms == 0 ||
            context.config.cancel_timeout_ms == 0 ||
            context.config.recovery_timeout_ms == 0 ||
            context.config.capture_timeout_ms == 0 ||
            context.config.defend_reposition_interval_ms == 0 ||
            context.config.goal_frame.empty() ||
            !std::isfinite(context.config.pursuit_replan_distance_m) ||
            context.config.pursuit_replan_distance_m <= 0.0) {
            throw std::invalid_argument(
                "patrol points and positive timeouts are required");
        }
        if (navigation_busy(navigation.status())) {
            throw std::invalid_argument(
                "navigation backend must be idle before ownership transfer");
        }
        for (const auto &point : context.config.patrol_points) {
            if (!valid_goal(point, context.config.goal_frame)) {
                throw std::invalid_argument("invalid patrol pose");
            }
        }
        if (policy_config.opening_enabled &&
            context.config.opening_route.size() != 3) {
            throw std::invalid_argument(
                "opening route requires entry, exit and zone poses");
        }
        for (const auto &point : context.config.opening_route) {
            if (!valid_goal(point, context.config.goal_frame)) {
                throw std::invalid_argument("invalid opening route pose");
            }
        }
        for (const auto &point : context.config.central_defend_points) {
            if (!valid_goal(point, context.config.goal_frame)) {
                throw std::invalid_argument("invalid central defend pose");
            }
        }
        if (context.config.retreat_point &&
            !valid_goal(*context.config.retreat_point,
                        context.config.goal_frame)) {
            throw std::invalid_argument("invalid retreat pose");
        }

        factory.registerNodeType<RequestedSkillIs>("RequestedSkillIs");
        factory.registerNodeType<OpeningStepDone>("OpeningStepDone",
                                                  std::ref(context));
        factory.registerSimpleCondition(
            "NavigationAvailable", [this](BT::TreeNode &) {
                return context.available ? BT::NodeStatus::SUCCESS
                                         : BT::NodeStatus::FAILURE;
            });
        factory.registerNodeType<SelectPatrolGoal>("SelectPatrolGoal",
                                                   std::ref(context));
        factory.registerNodeType<SelectSupplyGoal>("SelectSupplyGoal",
                                                   std::ref(context));
        factory.registerNodeType<SelectOpeningGoal>("SelectOpeningGoal",
                                                    std::ref(context));
        factory.registerNodeType<SelectCentralGoal>("SelectCentralGoal",
                                                    std::ref(context));
        factory.registerNodeType<SelectCentralDefendGoal>(
            "SelectCentralDefendGoal", std::ref(context));
        factory.registerNodeType<SelectPursuitGoal>("SelectPursuitGoal",
                                                    std::ref(context));
        factory.registerNodeType<AdvanceOpeningGoal>("AdvanceOpeningGoal",
                                                     std::ref(context));
        factory.registerSimpleAction(
            "AdvancePatrolGoal", [this](BT::TreeNode &) {
                context.index =
                    (context.index + 1) % context.config.patrol_points.size();
                return BT::NodeStatus::SUCCESS;
            });
        factory.registerNodeType<WaitForRecovery>("WaitForRecovery",
                                                  std::ref(context));
        factory.registerNodeType<WaitForWeaknessCleared>(
            "WaitForWeaknessCleared", std::ref(context));
        factory.registerNodeType<WaitForCapture>("WaitForCapture",
                                                 std::ref(context));
        factory.registerNodeType<WaitForCentralControl>(
            "MaintainCentralControl", std::ref(context), true);
        factory.registerNodeType<WaitForCentralControl>(
            "WaitForCentralRecapture", std::ref(context), false);
        factory.registerNodeType<NavigateToGoal>("NavigateToGoal",
                                                 std::ref(context));

        main_tree =
            factory.createTreeFromFile(resolve_main_tree_path(tree_file));
        main_tree.rootBlackboard()->set("requested_skill", std::string("Hold"));
    }

    ExecutionReport report(Skill requested, ExecutionPhase phase,
                           const std::string &detail)
    {
        return {requested, active, phase, detail, context.index};
    }

    void stop()
    {
        main_tree.haltTree();
        context.request_cancel();
        stopping = navigation_busy(context.navigation.status());
        if (!stopping) {
            active = Skill::Hold;
        }
    }
};

SkillExecutor::SkillExecutor(NavigationBackend &navigation,
                             SkillExecutorConfig config,
                             const std::string &tree_file,
                             DecisionConfig decision_config)
    : impl_(std::make_unique<Impl>(navigation, std::move(config), tree_file,
                                   decision_config))
{
}

SkillExecutor::~SkillExecutor()
{
    if (impl_) {
        impl_->stop();
    }
}

ExecutionReport SkillExecutor::tick(const Decision &intent,
                                    const WorldSnapshot &world,
                                    std::uint64_t now_ms)
{
    auto &p = *impl_;
    auto &c = p.context;
    c.now_ms = now_ms;
    c.available = world.navigation_available;
    c.world = world;
    c.navigation.poll(now_ms);

    const auto mask = compute_action_mask(world, now_ms, p.decision_config);
    Decision checked =
        enforce_safety(world, mask, intent, now_ms, p.decision_config);
    std::string blocked;
    if (checked.skill == Skill::Pursue &&
        (!world.target_goal ||
         !valid_goal(*world.target_goal, c.config.goal_frame) ||
         now_ms < world.target_timestamp_ms ||
         now_ms - world.target_timestamp_ms > c.config.target_max_age_ms)) {
        checked = {Skill::Hold, DecisionReason::InvalidWorld};
        blocked = "target_invalid_or_stale";
    }
    if (p.seen_time && now_ms < p.last_ms) {
        checked = {Skill::Hold, DecisionReason::StaleWorld};
    }
    p.last_ms = now_ms;
    p.seen_time = true;

    const Skill requested = checked.skill;
    if (requested != p.previous_request) {
        p.failed = false;
        p.completed = false;
        c.defend_force_shift = false;
        c.has_defend_shift_time = false;
        if (requested == Skill::OpeningCapture) {
            // 开局被中断后按定位断点续行（绕外路则直接跳过隧道，无定位回退入口）。
            c.opening_index = select_opening_resume_index(c, checked.reason);
        }
        p.previous_request = requested;
    }

    // 追击位置显著变化时，沿用同一套取消确认机制，不能直接覆盖正在运行的目标。
    if (requested == Skill::Pursue && p.active == Skill::Pursue &&
        world.target_goal &&
        std::hypot(world.target_goal->x - c.goal.x,
                   world.target_goal->y - c.goal.y) >=
            c.config.pursuit_replan_distance_m &&
        !p.stopping) {
        p.completed = false;
        p.stop();
    }

    if (p.active != requested && p.active != Skill::Hold) {
        p.stop();
    }
    if (p.stopping) {
        if (navigation_busy(c.navigation.status())) {
            if (c.cancel_expired()) {
                p.failed = true;
                return p.report(requested, ExecutionPhase::Failed,
                                "cancel_timeout");
            }
            return p.report(requested, ExecutionPhase::Canceling,
                            "waiting_for_cancel");
        }
        p.stopping = false;
        p.active = Skill::Hold;
        c.cancel_requested = false;
    }

    p.main_tree.rootBlackboard()->set("requested_skill",
                                      std::string(skill_name(requested)));

    if (requested == Skill::Hold) {
        p.main_tree.tickExactlyOnce();
        return p.report(requested, ExecutionPhase::Idle,
                        blocked.empty() ? decision_reason_name(checked.reason)
                                        : blocked);
    }
    if (p.failed) {
        return p.report(requested, ExecutionPhase::Failed,
                        "reset_intent_before_retry");
    }
    const bool cyclic_skill =
        requested == Skill::Patrol || requested == Skill::DefendCentral;
    if (p.completed && !cyclic_skill) {
        return p.report(requested, ExecutionPhase::Succeeded,
                        "skill_completed");
    }

    p.active = requested;
    const auto result = p.main_tree.tickExactlyOnce();
    if (result == BT::NodeStatus::FAILURE) {
        p.failed = true;
        p.stop();
        return p.report(requested,
                        p.stopping ? ExecutionPhase::Canceling
                                   : ExecutionPhase::Failed,
                        "skill_failed");
    }
    if (result == BT::NodeStatus::SUCCESS && !cyclic_skill) {
        p.completed = true;
    }
    return p.report(requested,
                    result == BT::NodeStatus::SUCCESS
                        ? ExecutionPhase::Succeeded
                        : ExecutionPhase::Running,
                    result == BT::NodeStatus::SUCCESS ? "skill_completed"
                                                      : "skill_running");
}

} // 命名空间 diesel::decision

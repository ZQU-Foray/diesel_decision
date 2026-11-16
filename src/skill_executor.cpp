#include "foray_decision/skill_executor.hpp"

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>

#include <cmath>
#include <filesystem>
#include <functional>
#include <map>
#include <stdexcept>
#include <utility>

namespace foray_decision {
namespace {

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
    NavigationGoal goal;
    WorldSnapshot world;
    DecisionConfig policy;
    bool available = false;
    bool cancel_requested = false;
    std::uint64_t cancel_started_ms = 0;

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

class WaitForState : public BT::StatefulActionNode {
  public:
    WaitForState(const std::string &name, const BT::NodeConfig &config,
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
        const bool complete = context_.world.hp_ratio >=
                              context_.policy.retreat_exit_hp_ratio;
        if (complete)
            return BT::NodeStatus::SUCCESS;
        if (context_.now_ms >= started_ &&
            context_.now_ms - started_ >= context_.config.recovery_timeout_ms)
            return BT::NodeStatus::FAILURE;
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
        : BT::StatefulActionNode(name, config), context_(context) {}
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus onStart() override
    {
        started_ = context_.now_ms;
        return onRunning();
    }
    BT::NodeStatus onRunning() override
    {
        if (context_.world.main_zone_captured &&
            central_zone_usable(context_.world.central_zone, context_.now_ms,
                                context_.policy.max_snapshot_age_ms) &&
            context_.world.central_zone.controlled_by_ally)
            return BT::NodeStatus::SUCCESS;
        if (context_.now_ms >= started_ &&
            context_.now_ms - started_ >= context_.config.capture_timeout_ms)
            return BT::NodeStatus::FAILURE;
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
        : BT::StatefulActionNode(name, config), context_(context), remain_(remain) {}
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus onStart() override
    {
        started_ = context_.now_ms;
        return onRunning();
    }
    BT::NodeStatus onRunning() override
    {
        const auto &zone = context_.world.central_zone;
        if (!central_zone_usable(zone, context_.now_ms,
                                 context_.policy.max_snapshot_age_ms))
            return BT::NodeStatus::FAILURE;
        if (zone.controlled_by_ally)
            return remain_ ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
        if (remain_ || (context_.now_ms >= started_ &&
                        context_.now_ms - started_ >= context_.config.capture_timeout_ms))
            return BT::NodeStatus::FAILURE;
        return BT::NodeStatus::RUNNING;
    }
    void onHalted() override {}

  private:
    ExecutionContext &context_;
    bool remain_;
    std::uint64_t started_ = 0;
};

class NavigatePatrolGoal : public BT::StatefulActionNode {
  public:
    NavigatePatrolGoal(const std::string &name, const BT::NodeConfig &config,
                       ExecutionContext &context)
        : BT::StatefulActionNode(name, config), context_(context)
    {
    }

    static BT::PortsList providedPorts() { return {}; }

    BT::NodeStatus onStart() override
    {
        // 旧目标仍在运行或取消时，绝不能开始新目标。
        if (navigation_busy(context_.navigation.status())) {
            return BT::NodeStatus::FAILURE;
        }
        context_.cancel_requested = false;
        timing_out_ = false;
        started_ms_ = context_.now_ms;
        return context_.navigation.start(context_.goal, context_.now_ms)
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

} // 匿名命名空间

struct SkillExecutor::Impl {
    ExecutionContext context;
    DecisionConfig decision_config;
    BT::BehaviorTreeFactory factory;
    BT::Tree tree;
    std::map<Skill, BT::Tree> other_trees;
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
            policy_config.retreat_exit_hp_ratio > 1.0)
            throw std::invalid_argument("invalid skill policy configuration");
        if (context.config.patrol_points.empty() ||
            context.config.navigation_timeout_ms == 0 ||
            context.config.cancel_timeout_ms == 0 ||
            context.config.recovery_timeout_ms == 0 ||
            context.config.capture_timeout_ms == 0 ||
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
            context.config.opening_route.size() != 3)
            throw std::invalid_argument("opening route requires entry, exit and zone poses");
        for (const auto &point : context.config.opening_route)
            if (!valid_goal(point, context.config.goal_frame))
                throw std::invalid_argument("invalid opening route pose");
        if (context.config.retreat_point &&
            !valid_goal(*context.config.retreat_point, context.config.goal_frame))
            throw std::invalid_argument("invalid retreat pose");
        factory.registerSimpleCondition(
            "NavigationAvailable", [this](BT::TreeNode &) {
                return context.available ? BT::NodeStatus::SUCCESS
                                         : BT::NodeStatus::FAILURE;
            });
        factory.registerSimpleAction(
            "SelectPatrolGoal", [this](BT::TreeNode &) {
                context.goal = context.config.patrol_points.at(context.index);
                return BT::NodeStatus::SUCCESS;
            });
        factory.registerSimpleAction(
            "SelectOpeningGoal", [this](BT::TreeNode &) {
                if (context.opening_index >= context.config.opening_route.size())
                    return BT::NodeStatus::FAILURE;
                context.goal = context.config.opening_route[context.opening_index];
                return BT::NodeStatus::SUCCESS;
            });
        factory.registerSimpleAction(
            "AdvanceOpeningGoal", [this](BT::TreeNode &) {
                ++context.opening_index;
                return BT::NodeStatus::SUCCESS;
            });
        factory.registerNodeType<WaitForCapture>("WaitForCapture", std::ref(context));
        factory.registerNodeType<WaitForCentralControl>(
            "MaintainCentralControl", std::ref(context), true);
        factory.registerNodeType<WaitForCentralControl>(
            "WaitForCentralRecapture", std::ref(context), false);
        factory.registerNodeType<NavigatePatrolGoal>("NavigatePatrolGoal",
                                                     std::ref(context));
        factory.registerSimpleAction(
            "SelectRetreatGoal", [this](BT::TreeNode &) {
                if (!context.config.retreat_point)
                    return BT::NodeStatus::FAILURE;
                context.goal = *context.config.retreat_point;
                return BT::NodeStatus::SUCCESS;
            });
        factory.registerSimpleAction(
            "SelectCentralGoal", [this](BT::TreeNode &) {
                if (context.config.opening_route.size() != 3)
                    return BT::NodeStatus::FAILURE;
                context.goal = context.config.opening_route.back();
                return BT::NodeStatus::SUCCESS;
            });
        factory.registerSimpleAction(
            "SelectPursuitGoal", [this](BT::TreeNode &) {
                if (!context.world.target_goal)
                    return BT::NodeStatus::FAILURE;
                context.goal = *context.world.target_goal;
                return BT::NodeStatus::SUCCESS;
            });
        factory.registerNodeType<WaitForState>("WaitForRecovery",
                                               std::ref(context));
        factory.registerSimpleAction(
            "AdvancePatrolGoal", [this](BT::TreeNode &) {
                context.index =
                    (context.index + 1) % context.config.patrol_points.size();
                return BT::NodeStatus::SUCCESS;
            });
        tree = factory.createTreeFromFile(tree_file);
        const auto directory = std::filesystem::path(tree_file).parent_path();
        for (const auto &item : {std::pair{Skill::Hold, "hold.xml"},
                                 std::pair{Skill::Retreat, "retreat.xml"},
                                 std::pair{Skill::Pursue, "pursue.xml"},
                                 std::pair{Skill::OpeningCapture, "opening_capture.xml"},
                                 std::pair{Skill::DefendCentral, "defend_central.xml"},
                                 std::pair{Skill::RecaptureCentral, "recapture_central.xml"}}) {
            other_trees.emplace(
                item.first,
                factory.createTreeFromFile((directory / item.second).string()));
        }
    }

    ExecutionReport report(Skill requested, ExecutionPhase phase,
                           const std::string &detail)
    {
        return {requested, active, phase, detail, context.index};
    }

    void stop()
    {
        tree.haltTree();
        for (auto &item : other_trees)
            item.second.haltTree();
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
        // 被安全状态或恢复冷却打断后，下一次从隧道入口重新执行整条路线。
        if (requested == Skill::OpeningCapture ||
            p.previous_request == Skill::OpeningCapture)
            c.opening_index = 0;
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
    if (requested == Skill::Hold) {
        p.other_trees.at(Skill::Hold).tickExactlyOnce();
        return p.report(requested, ExecutionPhase::Idle,
                        blocked.empty() ? decision_reason_name(checked.reason)
                                        : blocked);
    }
    if (p.failed) {
        return p.report(requested, ExecutionPhase::Failed,
                        "reset_intent_before_retry");
    }
    if (p.completed && requested != Skill::Patrol)
        return p.report(requested, ExecutionPhase::Succeeded,
                        "skill_completed");

    p.active = requested;
    auto &selected_tree =
        requested == Skill::Patrol ? p.tree : p.other_trees.at(requested);
    const auto result = selected_tree.tickExactlyOnce();
    if (result == BT::NodeStatus::FAILURE) {
        p.failed = true;
        p.stop();
        return p.report(requested,
                        p.stopping ? ExecutionPhase::Canceling
                                   : ExecutionPhase::Failed,
                        "skill_failed");
    }
    if (result == BT::NodeStatus::SUCCESS && requested != Skill::Patrol)
        p.completed = true;
    return p.report(requested,
                    result == BT::NodeStatus::SUCCESS
                        ? ExecutionPhase::Succeeded
                        : ExecutionPhase::Running,
                    result == BT::NodeStatus::SUCCESS ? "skill_completed"
                                                      : "skill_running");
}

} // 命名空间 foray_decision

#pragma once

#include "foray_decision/decision.hpp"
#include "foray_decision/navigation.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace foray_decision {

enum class ExecutionPhase {
    Idle,
    Running,
    Succeeded,
    Canceling,
    Failed,
    Unsupported
};

struct ExecutionReport {
    Skill requested = Skill::Hold;
    Skill active = Skill::Hold;
    ExecutionPhase phase = ExecutionPhase::Idle;
    std::string detail = "idle";
    std::size_t patrol_index = 0;
};

struct SkillExecutorConfig {
    std::vector<NavigationGoal> patrol_points;
    std::optional<NavigationGoal> retreat_point;
    std::optional<NavigationGoal> supply_point;
    std::vector<NavigationGoal> opening_route; // 入口、出口、占领点，按顺序。
    std::uint64_t capture_timeout_ms = 30000; // 模拟等待值，需按赛场反馈调参。
    std::string goal_frame = "map";
    double pursuit_replan_distance_m = 0.5; // 原型重规划距离，不是实车标定值。
    std::uint64_t recovery_timeout_ms = 30000;
    std::uint64_t target_max_age_ms = 250;
    std::uint64_t navigation_timeout_ms =
        5000; // 离线演示超时，不代表实车参数。
    std::uint64_t cancel_timeout_ms =
        1000; // 演示取消确认上限，超时后禁止新目标。
};

/// 非阻塞技能调度器；后端须比执行器活得更久，并由执行器独占。
/// 每周期传入最终意图与新鲜世界状态，技能通过各自 XML 执行。
/// 析构会请求停止但不能等待确认；宿主退出前应 tick Hold 直到后端停止。
class SkillExecutor {
  public:
    SkillExecutor(NavigationBackend &navigation, SkillExecutorConfig config,
                  const std::string &tree_file,
                  DecisionConfig decision_config = {});
    ~SkillExecutor();
    SkillExecutor(const SkillExecutor &) = delete;
    SkillExecutor &operator=(const SkillExecutor &) = delete;

    ExecutionReport tick(const Decision &intent, const WorldSnapshot &world,
                         std::uint64_t now_ms);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // 命名空间 foray_decision

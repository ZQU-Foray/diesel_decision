#pragma once

#include "diesel/decision/decision.hpp"
#include "diesel/decision/defend_point_scorer.hpp"
#include "diesel/decision/navigation.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace diesel::decision {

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
    // 以下点位均以红方标准坐标系配置；蓝方（robot_id=107）由执行器自动 180°
    // 镜像。
    std::vector<NavigationGoal> patrol_points;
    std::optional<NavigationGoal> retreat_point;
    std::vector<NavigationGoal> opening_route; // 入口、出口、占领点，按顺序。
    // 中央区驻守躲 42mm 候选点（静态备选；为空则回落 opening_route.back()）。
    std::vector<NavigationGoal> central_defend_points;
    // M2 中央区动态候选点评分开关（默认关闭以保持既有测试兼容，YAML
    // 默认启用）。
    bool dynamic_defend_scoring_enabled = false;
    DefendScorerConfig defend_scorer;
    // 多点防守轮换周期（毫秒）：用于打乱敌方重装 42mm 弹道预测。
    std::uint64_t defend_reposition_interval_ms = 2000;
    // 受击时触发立即换点的最小间隔（毫秒），防止高频抖动。
    std::uint64_t defend_hurt_reposition_min_ms = 500;
    std::uint64_t capture_timeout_ms = 30000; // 模拟等待值，需按赛场反馈调参。
    std::string goal_frame = "map";
    double pursuit_replan_distance_m = 0.5; // 原型重规划距离，不是实车标定值。
    std::uint64_t recovery_timeout_ms = 30000;
    std::uint64_t target_max_age_ms = 250;
    // 单段导航超时：跨半场机动放宽至 15 s（底层 NavEngine 自带 2 s 停滞检测）。
    std::uint64_t navigation_timeout_ms = 15000;
    std::uint64_t cancel_timeout_ms =
        1000; // 演示取消确认上限，超时后禁止新目标。
};

/// 非阻塞技能调度器；后端须比执行器活得更久，并由执行器独占。
/// 每周期传入 4 通道意图与世界状态，通过单一 ReactiveFallback 主树与黑板执行。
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

} // 命名空间 diesel::decision

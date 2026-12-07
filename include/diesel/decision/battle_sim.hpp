#pragma once

#include "diesel/decision/decision.hpp"
#include "diesel/decision/defend_point_scorer.hpp"
#include "diesel/decision/state_estimator.hpp"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace diesel::decision {

/// 2027 RMUL 3V3 轻量对局仿真内置标准化场景。
enum class SimScenarioKind {
    StandardMatch,
    Heavy42mmPressure,
    TunnelBlocked,
    EndgameSprint,
    FaultInjection,
    RespawnWeaknessCycle
};

/// 将仿真场景枚举转为稳定文本。
const char *sim_scenario_name(SimScenarioKind kind);

/// 单局轻量 2D 仿真配置（无物理引擎，固定随机种子 100% 可复现）。
struct BattleSimConfig {
    std::uint64_t seed = 202701;
    TeamSide team_side = TeamSide::Red;
    SimScenarioKind scenario = SimScenarioKind::StandardMatch;
    // RMUL 3V3 单局比赛时长 5 分钟 = 300 s（赛规 §3 第 16 页）。
    std::uint32_t match_duration_s = 300;
    // 默认 20 Hz 决策周期（50 ms），与 config/decision.yaml 对齐。
    std::uint64_t step_ms = 50;
    bool enable_dynamic_defend = true;
    bool enable_opening_tunnel = true;
    DecisionConfig policy{};
    DefendScorerConfig defend_scorer{};
};

/// 单帧仿真观测回调载荷（供黑匣子记录器与离线回放断言挂载）。
struct SimTickRecord {
    std::uint64_t now_ms = 0;
    WorldSnapshot world;
    ActionMask mask;
    Decision decision;
    DecisionState state;
    NavigationGoal active_goal;
};

using SimTickCallback = std::function<void(const SimTickRecord &)>;

/// 单局量化战报与安全不变量核验结果。
struct BattleSimMetrics {
    std::uint64_t seed = 0;
    TeamSide team_side = TeamSide::Red;
    SimScenarioKind scenario = SimScenarioKind::StandardMatch;
    std::uint32_t total_ticks = 0;
    std::uint16_t final_ally_control_degree = 600;
    std::uint16_t final_enemy_control_degree = 600;
    int control_degree_diff = 0;
    bool ally_won = false;
    double central_control_time_s = 0.0;
    double first_capture_time_s = -1.0;
    std::uint32_t retreat_count = 0;
    std::uint32_t weakness_recoveries = 0;
    std::uint32_t death_count = 0;
    std::uint32_t dodge_reposition_count = 0;
    std::uint32_t tunnel_corridor_ticks = 0;
    bool tunnel_bypass_triggered = false;
    bool tunnel_buff_acquired = false;
    double endgame_central_ratio = 0.0;
    std::uint32_t safety_violations = 0;
    std::vector<std::string> violation_samples;
    double mean_decision_us = 0.0;
    double p99_decision_us = 0.0;
    double wall_time_ms = 0.0;
};

/// 多局固定种子蒙特卡洛汇总基线指标。
struct BattleSimBatchSummary {
    SimScenarioKind scenario = SimScenarioKind::StandardMatch;
    std::uint32_t matches = 0;
    double win_rate = 0.0;
    double mean_control_diff = 0.0;
    double mean_central_control_s = 0.0;
    double mean_deaths = 0.0;
    double survival_rate = 0.0;
    std::uint32_t total_safety_violations = 0;
    double mean_decision_us = 0.0;
    double max_p99_decision_us = 0.0;
    double total_wall_time_ms = 0.0;
};

/// 2027 RMUL 3V3 轻量 2D
/// 区域对局仿真器（状态机、看门狗与独立安全不变量回归台）： 直接驱动本仓真实
/// StateEstimator、run_decision 与 DefendPointScorer， 按 1 Hz / 3 Hz / 10 Hz
/// 真实协议周期更新分通道观测；不包含 FailureRecovery、 SkillExecutor
/// 行为树或真实栅格 A*（全栈实图闭环见 diesel_real_map_integration_test）。
class BattleSimulator {
  public:
    BattleSimMetrics run(const BattleSimConfig &config,
                         const SimTickCallback &on_tick = {}) const;

    BattleSimBatchSummary run_batch(const BattleSimConfig &base_config,
                                    std::uint32_t num_matches) const;
};

} // 命名空间 diesel::decision

#pragma once

#include "diesel/decision/types.hpp"

#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

namespace diesel::decision {

/// 单点地图代价查询结果（归一化至 [0, 1]，与具体导航库解耦）。
/// 默认 fail-closed（valid=false,
/// lethal=true）：地图缺失或查询失败时绝不视作自由格。
struct MapCellCost {
    bool valid = false;
    double normalized_cost = 1.0; // 0.0=自由通行，1.0=致死/未知。
    bool lethal = true;           // true 表示占据、禁行、未知或越界。
};

/// 地图代价查询回调：输入为真实 map 坐标系 (map_x, map_y)（单位米）。
using CostQuery = std::function<MapCellCost(double map_x, double map_y)>;

/// 中央控制区动态防守候选点评分参数（原型标定值，需按实测地图与对抗微调）。
struct DefendScorerConfig {
    bool enable_ring_sampling = true;
    // 在中央区半径 55% 处均匀采样，留出车体半宽余量避免贴边被挤出激活区。
    double ring_radius_ratio = 0.55;
    std::size_t ring_samples = 8;
    // 换点躲 42mm 时的最小位移期望（车宽 593 mm，至少移动 > 半车宽）。
    double min_shift_distance_m = 0.35;
    // 17mm 舒适交战距离与防冲撞安全半径（赛规 §6.2.2 非冲撞约束）。
    double preferred_enemy_distance_m = 3.0;
    double min_safe_enemy_distance_m = 1.2;
    // 代价高于此阈值的膨胀贴墙点硬过滤。
    double max_acceptable_cost = 0.75;
    // 敌方目标水平速度短时提前量（秒）：对齐 42mm 典型弹道飞行/响应延迟 0.35
    // s， 设为 0.0 可关闭速度预测；非有限速度自动安全回落至当前目标位置。
    double enemy_velocity_lookahead_s = 0.35;

    // 各项评分权重（原型标定值，无量纲）。
    double weight_clearance = 40.0;
    double weight_center_margin = 20.0;
    double weight_dodge_shift = 30.0;
    double weight_lateral_evasion = 25.0;
    double weight_engagement_range = 15.0;
    double weight_switch_penalty = 12.0;
};

/// 单个中央区防守候选点评分明细（供执行器选点与黑匣子诊断使用）。
struct ScoredDefendCandidate {
    NavigationGoal canonical_goal;
    NavigationGoal map_goal;
    double total_score = 0.0;
    double clearance_score = 0.0;
    double dodge_score = 0.0;
    double center_score = 0.0;
    double engagement_score = 0.0;
    double map_cost = 0.0;
    bool valid = false;
};

/// 中央区动态候选点评分器：
/// 1. 在中央区可驻守半径内融合静态候选点与极坐标环形采样点；
/// 2. 通过 CostQuery 硬过滤致死/未知/越界格点，并对高膨胀代价扣分；
/// 3. 结合受击方向/敌方位置奖励切向横移，打乱敌方重装 42mm 弹道预测；
/// 4. 坐标统一按红方标准系评分，查询地图与输出目标按 robot_id 自动镜像。
class DefendPointScorer {
  public:
    /// 评估全部可行候选点，按 total_score 降序返回。
    std::vector<ScoredDefendCandidate>
    score_all(const WorldSnapshot &world, const DecisionConfig &policy,
              const std::vector<NavigationGoal> &static_candidates,
              const std::optional<NavigationGoal> &previous_canonical_goal,
              bool force_shift, const CostQuery &cost_query = {},
              const DefendScorerConfig &scorer_config = {}) const;

    /// 选择当前最优中央区驻守点；若全部候选点不可行则返回 valid=false。
    ScoredDefendCandidate
    select(const WorldSnapshot &world, const DecisionConfig &policy,
           const std::vector<NavigationGoal> &static_candidates,
           const std::optional<NavigationGoal> &previous_canonical_goal,
           bool force_shift, const CostQuery &cost_query = {},
           const DefendScorerConfig &scorer_config = {}) const;
};

} // 命名空间 diesel::decision

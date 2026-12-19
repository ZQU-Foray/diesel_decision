#include "diesel/decision/defend_point_scorer.hpp"
#include "diesel/decision/state_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace diesel::decision {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDedupRadiusM = 0.08;
constexpr double kEpsilon = 1e-6;

double distance_xy(double ax, double ay, double bx, double by)
{
    return std::hypot(ax - bx, ay - by);
}

bool finite_goal(const NavigationGoal &goal)
{
    return !goal.frame_id.empty() && std::isfinite(goal.x) &&
           std::isfinite(goal.y) && std::isfinite(goal.yaw);
}

bool valid_config(const DefendScorerConfig &cfg)
{
    return std::isfinite(cfg.ring_radius_ratio) &&
           cfg.ring_radius_ratio > 0.0 && cfg.ring_radius_ratio <= 1.0 &&
           std::isfinite(cfg.min_shift_distance_m) &&
           cfg.min_shift_distance_m >= 0.0 &&
           std::isfinite(cfg.preferred_enemy_distance_m) &&
           cfg.preferred_enemy_distance_m > 0.0 &&
           std::isfinite(cfg.min_safe_enemy_distance_m) &&
           cfg.min_safe_enemy_distance_m >= 0.0 &&
           std::isfinite(cfg.max_acceptable_cost) &&
           cfg.max_acceptable_cost >= 0.0 && cfg.max_acceptable_cost <= 1.0 &&
           std::isfinite(cfg.enemy_velocity_lookahead_s) &&
           cfg.enemy_velocity_lookahead_s >= 0.0 &&
           cfg.enemy_velocity_lookahead_s <= 2.0;
}

std::optional<double>
compute_threat_bearing_rad(const WorldSnapshot &world,
                           const DecisionConfig &policy,
                           const std::optional<NavigationGoal> &canonical_robot,
                           const std::optional<NavigationGoal> &canonical_enemy)
{
    if (canonical_enemy) {
        const double ox =
            canonical_robot ? canonical_robot->x : policy.central_zone_center.x;
        const double oy =
            canonical_robot ? canonical_robot->y : policy.central_zone_center.y;
        const double dx = canonical_enemy->x - ox;
        const double dy = canonical_enemy->y - oy;
        if (std::hypot(dx, dy) > kEpsilon) {
            return std::atan2(dy, dx);
        }
    }
    // 无可见目标但近 2 s 弹丸受击时，按 0x0206
    // armor_id（0前/1左/2后/3右）估算来袭角。
    if (world.derived.under_fire && canonical_robot) {
        const double armor_offset =
            static_cast<double>(world.derived.last_hurt_armor_id % 4) *
            (kPi * 0.5);
        return wrap_angle_rad(canonical_robot->yaw + armor_offset);
    }
    return std::nullopt;
}

} // 匿名命名空间

std::vector<ScoredDefendCandidate> DefendPointScorer::score_all(
    const WorldSnapshot &world, const DecisionConfig &policy,
    const std::vector<NavigationGoal> &static_candidates,
    const std::optional<NavigationGoal> &previous_canonical_goal,
    bool force_shift, const CostQuery &cost_query,
    const DefendScorerConfig &scorer_config) const
{
    std::vector<ScoredDefendCandidate> scored;
    if (!valid_config(scorer_config) ||
        !std::isfinite(policy.central_zone_radius_m) ||
        policy.central_zone_radius_m <= kEpsilon ||
        !finite_goal(policy.central_zone_center)) {
        return scored;
    }

    const TeamSide side = world.hardware.team_side;
    const NavigationGoal &center = policy.central_zone_center;
    const double zone_radius = policy.central_zone_radius_m;

    // 收集候选点（红方标准系）：先放配置静态点，再补极坐标环形采样点与圆心。
    std::vector<NavigationGoal> candidates;
    auto push_unique = [&](const NavigationGoal &goal) {
        if (!finite_goal(goal)) {
            return;
        }
        const double d_center = distance_xy(goal.x, goal.y, center.x, center.y);
        if (d_center > zone_radius + kEpsilon) {
            return;
        }
        for (const auto &existing : candidates) {
            if (distance_xy(existing.x, existing.y, goal.x, goal.y) <
                kDedupRadiusM) {
                return;
            }
        }
        candidates.push_back(goal);
    };

    for (const auto &pt : static_candidates) {
        push_unique(pt);
    }
    if (scorer_config.enable_ring_sampling && scorer_config.ring_samples > 0) {
        const double ring_r = zone_radius * scorer_config.ring_radius_ratio;
        for (std::size_t i = 0; i < scorer_config.ring_samples; ++i) {
            const double angle =
                (2.0 * kPi * static_cast<double>(i)) /
                static_cast<double>(scorer_config.ring_samples);
            push_unique(NavigationGoal{
                center.frame_id, center.x + ring_r * std::cos(angle),
                center.y + ring_r * std::sin(angle), center.yaw});
        }
    }
    push_unique(center);

    std::optional<NavigationGoal> canonical_robot;
    if (world.pose_valid && world.robot_pose &&
        finite_goal(*world.robot_pose)) {
        canonical_robot =
            to_canonical_pose(*world.robot_pose, side, policy.field_length_m,
                              policy.field_width_m);
    }
    std::optional<NavigationGoal> canonical_enemy;
    if (world.enemy_visible && world.enemy_confirmed && world.target_goal &&
        finite_goal(*world.target_goal)) {
        NavigationGoal predicted_map_enemy = *world.target_goal;
        // 若视觉提供有限 map 系水平速度，则在镜像前先叠加短时提前量（默认 0.35
        // s， 对齐 42mm 弹道飞行/响应窗）；经 to_canonical_pose
        // 后蓝方速度天然保持 180° 反向对称。
        if (scorer_config.enemy_velocity_lookahead_s > 0.0 &&
            std::isfinite(world.target_vx_mps) &&
            std::isfinite(world.target_vy_mps)) {
            // 物理速度钳位上限（6.0 m/s，远高于 RMUL 机器人 3.5–4.5 m/s
            // 极速），防脏观测甩飞。
            constexpr double kMaxPlausibleEnemySpeedMps = 6.0;
            const double speed =
                std::hypot(world.target_vx_mps, world.target_vy_mps);
            const double scale = speed > kMaxPlausibleEnemySpeedMps
                                     ? (kMaxPlausibleEnemySpeedMps / speed)
                                     : 1.0;
            predicted_map_enemy.x += world.target_vx_mps * scale *
                                     scorer_config.enemy_velocity_lookahead_s;
            predicted_map_enemy.y += world.target_vy_mps * scale *
                                     scorer_config.enemy_velocity_lookahead_s;
        }
        canonical_enemy =
            to_canonical_pose(predicted_map_enemy, side, policy.field_length_m,
                              policy.field_width_m);
    }
    const auto threat_bearing = compute_threat_bearing_rad(
        world, policy, canonical_robot, canonical_enemy);
    const std::optional<NavigationGoal> anchor =
        previous_canonical_goal ? previous_canonical_goal : canonical_robot;

    for (const auto &canonical : candidates) {
        // 硬围栏：任何候选点不得落入对方补给禁区（赛规 R45 第 59 页）。
        if (policy.enemy_supply_forbidden.contains(canonical.x, canonical.y)) {
            continue;
        }
        const NavigationGoal map_goal = from_canonical_pose(
            canonical, side, policy.field_length_m, policy.field_width_m);
        double normalized_cost = 0.0;
        if (cost_query) {
            const MapCellCost cell = cost_query(map_goal.x, map_goal.y);
            if (!cell.valid || cell.lethal ||
                !std::isfinite(cell.normalized_cost) ||
                cell.normalized_cost < 0.0 ||
                cell.normalized_cost > scorer_config.max_acceptable_cost) {
                continue;
            }
            normalized_cost = std::clamp(cell.normalized_cost, 0.0, 1.0);
        }

        ScoredDefendCandidate item;
        item.canonical_goal = canonical;
        item.map_goal = map_goal;
        item.map_cost = normalized_cost;
        item.valid = true;

        // 1. 地图开阔度 / 障碍安全余量分。
        item.clearance_score =
            scorer_config.weight_clearance * (1.0 - normalized_cost);

        // 2. 离中央区中心安全余量分（防贴边被挤出圈掉激活）。
        const double d_center =
            distance_xy(canonical.x, canonical.y, center.x, center.y);
        const double margin_ratio =
            std::clamp(1.0 - d_center / zone_radius, 0.0, 1.0);
        item.center_score = scorer_config.weight_center_margin * margin_ratio;

        // 3. 42mm 弹道规避分：位移幅度 + 相对来袭方向的切向横移分量。
        if (anchor) {
            const double dx = canonical.x - anchor->x;
            const double dy = canonical.y - anchor->y;
            const double shift_dist = std::hypot(dx, dy);
            if (force_shift || world.derived.under_fire) {
                const double shift_norm =
                    scorer_config.min_shift_distance_m > kEpsilon
                        ? std::clamp(
                              shift_dist /
                                  (2.0 * scorer_config.min_shift_distance_m),
                              0.0, 1.0)
                        : 1.0;
                item.dodge_score +=
                    scorer_config.weight_dodge_shift * shift_norm;
                if (shift_dist < scorer_config.min_shift_distance_m) {
                    // 要求换点躲弹时，原地不动点给明显扣分以打破停滞。
                    item.dodge_score -= scorer_config.weight_dodge_shift;
                }
                if (threat_bearing && shift_dist > kEpsilon) {
                    // 切向单位向量垂直于来袭方向：|sin(delta_angle)| 越接近 1
                    // 越能打乱敌方 42mm 线性提前量预测。
                    const double move_angle = std::atan2(dy, dx);
                    const double lateral =
                        std::abs(std::sin(move_angle - *threat_bearing));
                    item.dodge_score +=
                        scorer_config.weight_lateral_evasion * lateral;
                }
            } else if (shift_dist > kDedupRadiusM) {
                // 非换点期保持点位稳定，抑制无意义高频重规划。
                item.dodge_score -= scorer_config.weight_switch_penalty;
            }
        }

        // 4. 敌方安全交战距离分（兼顾视野输出与赛规 §6.2.2 非冲撞红线）。
        if (canonical_enemy) {
            const double d_enemy =
                distance_xy(canonical.x, canonical.y, canonical_enemy->x,
                            canonical_enemy->y);
            if (d_enemy < scorer_config.min_safe_enemy_distance_m) {
                item.engagement_score -=
                    scorer_config.weight_engagement_range * 2.0;
            } else {
                const double diff = std::abs(
                    d_enemy - scorer_config.preferred_enemy_distance_m);
                const double prox = std::clamp(
                    1.0 - diff /
                              std::max(scorer_config.preferred_enemy_distance_m,
                                       1.0),
                    0.0, 1.0);
                item.engagement_score +=
                    scorer_config.weight_engagement_range * prox;
            }
        }

        item.total_score = item.clearance_score + item.center_score +
                           item.dodge_score + item.engagement_score;
        scored.push_back(item);
    }

    std::stable_sort(
        scored.begin(), scored.end(),
        [](const ScoredDefendCandidate &a, const ScoredDefendCandidate &b) {
            return a.total_score > b.total_score;
        });
    return scored;
}

ScoredDefendCandidate DefendPointScorer::select(
    const WorldSnapshot &world, const DecisionConfig &policy,
    const std::vector<NavigationGoal> &static_candidates,
    const std::optional<NavigationGoal> &previous_canonical_goal,
    bool force_shift, const CostQuery &cost_query,
    const DefendScorerConfig &scorer_config) const
{
    const auto all =
        score_all(world, policy, static_candidates, previous_canonical_goal,
                  force_shift, cost_query, scorer_config);
    if (all.empty()) {
        return {};
    }
    return all.front();
}

} // 命名空间 diesel::decision

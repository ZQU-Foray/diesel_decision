#include "diesel/decision/diesel_navigation_backend.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

namespace diesel::decision {

void DieselNavigationBackend::apply_active_regions()
{
    active_regions_.clear();
    active_regions_.reserve(all_regions_.size());
    for (const auto &region : all_regions_) {
        if (tunnel_enabled_ || !region.force_open) {
            active_regions_.push_back(region);
        }
    }
    engine_.set_preferred_regions(active_regions_);
}

bool DieselNavigationBackend::rebuild_maps()
{
    if (!has_map_) {
        return false;
    }
    std::string error;
    if (active_map_.width() != static_map_.width() ||
        active_map_.height() != static_map_.height() ||
        active_map_.resolution() != static_map_.resolution()) {
        if (!active_map_.init(static_map_.width(), static_map_.height(),
                              static_map_.resolution(), static_map_.origin(),
                              &error)) {
            return false;
        }
    }
    // 每次从不可变静态底图重建，避免 Costmap::stamp_obstacles 的 save_base()
    // 导致历史动态障碍残留。
    if (!active_map_.set_static_layer(static_map_, &error)) {
        return false;
    }
    if (!dynamic_obstacles_.empty()) {
        active_map_.stamp_obstacles(dynamic_obstacles_);
    }

    if (query_map_.width() != active_map_.width() ||
        query_map_.height() != active_map_.height() ||
        query_map_.resolution() != active_map_.resolution()) {
        if (!query_map_.init(active_map_.width(), active_map_.height(),
                             active_map_.resolution(), active_map_.origin(),
                             &error)) {
            return false;
        }
    }
    if (!query_map_.set_static_layer(active_map_, &error)) {
        return false;
    }
    // 与 NavEngine::build_safe_map()
    // 同源：按车体半径膨胀，再按隧道开关回刷偏好区， 确保 DefendPointScorer
    // 看到的障碍余量与规划器一致。
    const double radius = std::max(0.0, engine_.options().robot_radius);
    if (radius > 0.0) {
        const double span = std::max(1.0, engine_.options().inflation_span);
        query_map_.inflate(radius, radius * span, 3.0);
    }
    diesel::nav::apply_preferred_regions(query_map_, active_map_,
                                         active_regions_);
    return true;
}

bool DieselNavigationBackend::configure(
    const diesel::nav::NavParams &params,
    const std::vector<diesel::nav::RectRegion> &regions)
{
    if (navigation_busy(status_))
        return false;
    engine_ = diesel::nav::NavEngine(params.astar, params.pursuit);
    engine_.options() = params.engine;
    all_regions_ = regions;
    apply_active_regions();
    if (has_map_ && !rebuild_maps()) {
        return false;
    }
    status_ = NavigationStatus::Idle;
    command_ = {};
    return true;
}

bool DieselNavigationBackend::set_map(const diesel::nav::CostmapView &map)
{
    if (map.width() <= 0 || map.height() <= 0) {
        return false;
    }
    // 运行中收到地图重发时不强行打断正在执行的导航，避免静态图重发触发故障风暴。
    if (navigation_busy(status_)) {
        return false;
    }
    diesel::nav::Costmap copy;
    std::string error;
    if (!copy.init(map.width(), map.height(), map.resolution(), map.origin(),
                   &error) ||
        !copy.set_static_layer(map, &error)) {
        return false;
    }
    const auto previous = status_;
    static_map_ = std::move(copy);
    has_map_ = true;
    if (!rebuild_maps()) {
        has_map_ = false;
        return false;
    }
    engine_.reset();
    status_ = previous == NavigationStatus::Canceled
                  ? NavigationStatus::Canceled
                  : NavigationStatus::Idle;
    command_ = {};
    return true;
}

bool DieselNavigationBackend::set_dynamic_obstacles(
    const std::vector<diesel::nav::DynamicObstacle> &obstacles)
{
    dynamic_obstacles_ = obstacles;
    if (!has_map_) {
        return true;
    }
    return rebuild_maps();
}

void DieselNavigationBackend::set_tunnel_enabled(bool enabled)
{
    if (tunnel_enabled_ == enabled) {
        return;
    }
    tunnel_enabled_ = enabled;
    apply_active_regions();
    if (has_map_) {
        (void)rebuild_maps();
    }
}

void DieselNavigationBackend::invalidate_map()
{
    engine_.reset();
    has_map_ = false;
    command_ = {};
    error_ = diesel::nav::NavError::kInvalidInput;
    status_ = NavigationStatus::Failed;
}

void DieselNavigationBackend::set_pose(const diesel::nav::Pose2 &pose,
                                       std::uint64_t now_ms)
{
    const bool finite = std::isfinite(pose.x) && std::isfinite(pose.y) &&
                        std::isfinite(pose.yaw);
    if (!finite) {
        has_pose_ = false;
        return;
    }
    // 忽略时间戳倒退的乱序旧位姿，避免回退新定位时间线。
    if (has_pose_ && now_ms < pose_ms_) {
        return;
    }
    has_pose_ = true;
    pose_ = pose;
    pose_ms_ = now_ms;
}

bool DieselNavigationBackend::ready(std::uint64_t now_ms) const
{
    return has_map_ && has_pose_ && now_ms >= pose_ms_ &&
           now_ms - pose_ms_ <= pose_max_age_ms_;
}

bool DieselNavigationBackend::start(const NavigationGoal &goal,
                                    std::uint64_t now_ms)
{
    if (navigation_busy(status_) || !ready(now_ms) || goal.frame_id != "map" ||
        !std::isfinite(goal.x) || !std::isfinite(goal.y) ||
        !std::isfinite(goal.yaw))
        return false;
    error_ = engine_.set_goal(active_map_, {{goal.x, goal.y, goal.yaw}}, pose_);
    command_ = {};
    if (error_ != diesel::nav::NavError::kNone) {
        status_ = NavigationStatus::Failed;
        return false;
    }
    last_poll_ms_ = now_ms;
    status_ = NavigationStatus::Running;
    return true;
}

void DieselNavigationBackend::poll(std::uint64_t now_ms)
{
    if (status_ != NavigationStatus::Running)
        return;
    if (!ready(now_ms) || now_ms <= last_poll_ms_) {
        // 没有新鲜位姿或时钟倒退时立即归零，禁止沿旧指令行驶。
        command_ = {};
        if (!ready(now_ms)) {
            error_ = diesel::nav::NavError::kInvalidInput;
            status_ = NavigationStatus::Failed;
        }
        return;
    }
    error_ = engine_.step(active_map_, pose_, (now_ms - last_poll_ms_) / 1000.0,
                          &command_);
    last_poll_ms_ = now_ms;
    if (engine_.status() == diesel::nav::NavStatus::kReached) {
        status_ = NavigationStatus::Succeeded;
        command_ = {};
    } else if (error_ != diesel::nav::NavError::kNone ||
               engine_.status() == diesel::nav::NavStatus::kFailed) {
        status_ = NavigationStatus::Failed;
        command_ = {};
    }
}

void DieselNavigationBackend::cancel(std::uint64_t)
{
    if (status_ != NavigationStatus::Running)
        return;
    engine_.reset();
    command_ = {};
    status_ = NavigationStatus::Canceled;
}

bool DieselNavigationBackend::query_map_cost(double map_x, double map_y,
                                             double &normalized_cost,
                                             bool &lethal) const
{
    if (!has_map_ || !std::isfinite(map_x) || !std::isfinite(map_y)) {
        return false;
    }
    int ix = 0;
    int iy = 0;
    if (!query_map_.world_to_grid({map_x, map_y}, &ix, &iy) ||
        !query_map_.passable(ix, iy)) {
        normalized_cost = 1.0;
        lethal = true;
        return true;
    }
    const std::uint8_t cost = query_map_.cost_at(ix, iy);
    // costmap_view.hpp：kCostPreferred(0)/kCostFree(1) 自由，2..252
    // 膨胀衰减带。
    normalized_cost =
        cost <= diesel::nav::kCostFree
            ? 0.0
            : static_cast<double>(cost - diesel::nav::kCostFree) / 251.0;
    lethal = false;
    return true;
}

} // 命名空间 diesel::decision

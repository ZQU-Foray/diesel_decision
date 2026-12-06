#include "diesel/decision/diesel_navigation_backend.hpp"

#include <cmath>
#include <string>
#include <utility>

namespace diesel::decision {

bool DieselNavigationBackend::configure(
    const diesel::nav::NavParams &params,
    const std::vector<diesel::nav::RectRegion> &regions)
{
    if (navigation_busy(status_))
        return false;
    engine_ = diesel::nav::NavEngine(params.astar, params.pursuit);
    engine_.options() = params.engine;
    engine_.set_preferred_regions(regions);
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
    map_ = std::move(copy);
    has_map_ = true;
    engine_.reset();
    status_ = previous == NavigationStatus::Canceled
                  ? NavigationStatus::Canceled
                  : NavigationStatus::Idle;
    command_ = {};
    return true;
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
    has_pose_ = std::isfinite(pose.x) && std::isfinite(pose.y) &&
                std::isfinite(pose.yaw);
    if (has_pose_) {
        pose_ = pose;
        pose_ms_ = now_ms;
    }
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
    error_ = engine_.set_goal(map_, {{goal.x, goal.y, goal.yaw}}, pose_);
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
    error_ =
        engine_.step(map_, pose_, (now_ms - last_poll_ms_) / 1000.0, &command_);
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
    if (!map_.world_to_grid({map_x, map_y}, &ix, &iy) ||
        !map_.passable(ix, iy)) {
        normalized_cost = 1.0;
        lethal = true;
        return true;
    }
    const std::uint8_t cost = map_.cost_at(ix, iy);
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

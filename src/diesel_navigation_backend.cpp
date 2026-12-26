#include "diesel/decision/diesel_navigation_backend.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace diesel::decision {
namespace {

constexpr double kPi = 3.14159265358979323846;
// 动态障碍侵入走廊时重规划的最小节流间隔（毫秒，防止 10 Hz 障碍抖动反复重算）。
constexpr std::uint64_t kDynamicReplanMinIntervalMs = 200;
// 动态障碍前视走廊碰撞检查长度（米）。
constexpr double kDynamicObstacleLookaheadM = 6.0;
// 单调滑窗向后/向前局部投影搜索范围（米），防止 S 弯或往返路径跨腿跳点。
constexpr double kLocalProjectionBackM = 0.5;
constexpr double kLocalProjectionForwardM = 2.5;

double dist2d(double ax, double ay, double bx, double by)
{
    return std::hypot(ax - bx, ay - by);
}

void clear_inflated_disc(diesel::nav::Costmap &map,
                         const diesel::nav::CostmapView &source,
                         const diesel::nav::Vec2 &center, double radius)
{
    int cx = 0;
    int cy = 0;
    if (!map.world_to_grid(center, &cx, &cy)) {
        return;
    }
    const int span = static_cast<int>(std::ceil(radius / map.resolution()));
    for (int dy = -span; dy <= span; ++dy) {
        for (int dx = -span; dx <= span; ++dx) {
            // 原图本身为实体墙或未知格时绝不清通，仅撤销膨胀外圈。
            const std::uint8_t original = source.cost_at(cx + dx, cy + dy);
            if (original == diesel::nav::kCostLethal ||
                original == diesel::nav::kCostUnknown) {
                continue;
            }
            map.force_cost(cx + dx, cy + dy, diesel::nav::kCostFree);
        }
    }
}

bool segment_clear_on_map(const diesel::nav::CostmapView &map,
                          const diesel::nav::Vec2 &a,
                          const diesel::nav::Vec2 &b)
{
    const double length = dist2d(a.x, a.y, b.x, b.y);
    const double step = std::max(0.01, map.resolution() * 0.5);
    const int samples = std::max(1, static_cast<int>(std::ceil(length / step)));
    for (int i = 0; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        const diesel::nav::Vec2 p{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
        int ix = 0;
        int iy = 0;
        if (!map.world_to_grid(p, &ix, &iy)) {
            return false;
        }
        const std::uint8_t cost = map.cost_at(ix, iy);
        if (cost == diesel::nav::kCostLethal ||
            cost == diesel::nav::kCostUnknown ||
            cost == diesel::nav::kCostReserved) {
            return false;
        }
    }
    return true;
}

double local_clearance_on_map(const diesel::nav::CostmapView &map,
                              const diesel::nav::Vec2 &point,
                              double search_radius)
{
    int cx = 0;
    int cy = 0;
    if (!map.world_to_grid(point, &cx, &cy)) {
        return 0.0;
    }
    const int span =
        static_cast<int>(std::ceil(search_radius / map.resolution()));
    double best = std::numeric_limits<double>::max();
    for (int dy = -span; dy <= span; ++dy) {
        for (int dx = -span; dx <= span; ++dx) {
            if (map.cost_at(cx + dx, cy + dy) != diesel::nav::kCostLethal) {
                continue;
            }
            diesel::nav::Vec2 lethal{};
            if (!map.grid_to_world(cx + dx, cy + dy, &lethal)) {
                continue;
            }
            best = std::min(best, dist2d(point.x, point.y, lethal.x, lethal.y));
        }
    }
    return best == std::numeric_limits<double>::max() ? search_radius : best;
}

diesel::nav::Pose2 sample_path_at_s(const diesel::nav::Path &path,
                                    const std::vector<double> &cum_s, double s)
{
    if (path.empty()) {
        return {};
    }
    if (path.size() == 1 || s <= 0.0) {
        return path.front();
    }
    if (s >= cum_s.back()) {
        return path.back();
    }
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        if (cum_s[i + 1] >= s) {
            const double seg = cum_s[i + 1] - cum_s[i];
            const double t = seg > 1e-12 ? (s - cum_s[i]) / seg : 0.0;
            return {path[i].x + (path[i + 1].x - path[i].x) * t,
                    path[i].y + (path[i + 1].y - path[i].y) * t,
                    path[i].yaw + (path[i + 1].yaw - path[i].yaw) * t};
        }
    }
    return path.back();
}

bool valid_route_options(const RouteOptions &options)
{
    return std::isfinite(options.waypoint_pass_radius_m) &&
           options.waypoint_pass_radius_m > 0.0 &&
           std::isfinite(options.goal_tolerance_m) &&
           options.goal_tolerance_m > 0.0 &&
           std::isfinite(options.window_length_m) &&
           options.window_length_m > 0.5 &&
           std::isfinite(options.replan_deviation_m) &&
           options.replan_deviation_m > 0.0 &&
           std::isfinite(options.stall_window_s) &&
           options.stall_window_s > 0.0 &&
           std::isfinite(options.stall_progress_m) &&
           options.stall_progress_m >= 0.0 && options.max_replans >= 0;
}

} // 匿名命名空间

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
    // 同源：按车体半径膨胀，再按隧道开关回刷偏好区，确保 DefendPointScorer、
    // 连续路线规划与 RViz2 可视化看到的障碍余量完全一致。
    const double radius = std::max(0.0, engine_.options().robot_radius);
    if (radius > 0.0) {
        const double span = std::max(1.0, engine_.options().inflation_span);
        query_map_.inflate(radius, radius * span, 3.0);
    }
    diesel::nav::apply_preferred_regions(query_map_, active_map_,
                                         active_regions_);
    ++map_revision_;
    return true;
}

bool DieselNavigationBackend::configure(
    const diesel::nav::NavParams &params,
    const std::vector<diesel::nav::RectRegion> &regions)
{
    if (navigation_busy(status_) || route_active_)
        return false;
    nav_params_ = params;
    engine_ = diesel::nav::NavEngine(params.astar, params.pursuit);
    engine_.options() = params.engine;
    route_planner_ = diesel::nav::AstarPlanner(params.astar);
    route_controller_ = diesel::nav::PursuitController(params.pursuit);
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
    if (navigation_busy(status_) || route_active_) {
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
    // 障碍集未发生显著变化（含连续空列表）时跳过整图重膨胀，降低 7840HS CPU
    // 占用。
    if (dynamic_obstacles_.size() == obstacles.size()) {
        bool same = true;
        for (std::size_t i = 0; i < obstacles.size(); ++i) {
            if (dist2d(dynamic_obstacles_[i].center.x,
                       dynamic_obstacles_[i].center.y, obstacles[i].center.x,
                       obstacles[i].center.y) > 0.01 ||
                std::abs(dynamic_obstacles_[i].radius - obstacles[i].radius) >
                    0.01) {
                same = false;
                break;
            }
        }
        if (same) {
            return true;
        }
    }
    dynamic_obstacles_ = obstacles;
    if (!has_map_) {
        return true;
    }
    const bool ok = rebuild_maps();
    if (ok && route_active_) {
        route_map_dirty_ = true;
    }
    return ok;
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
        if (route_active_) {
            route_map_dirty_ = true;
        }
    }
}

void DieselNavigationBackend::invalidate_map()
{
    engine_.reset();
    has_map_ = false;
    command_ = {};
    error_ = diesel::nav::NavError::kInvalidInput;
    status_ = NavigationStatus::Failed;
    if (route_active_) {
        route_active_ = false;
        route_controller_.reset();
        route_state_.status = NavigationStatus::Failed;
        route_state_.last_error = diesel::nav::NavError::kInvalidInput;
    }
}

void DieselNavigationBackend::invalidate_pose()
{
    has_pose_ = false;
    command_ = {};
}

void DieselNavigationBackend::set_pose(const diesel::nav::Pose2 &pose,
                                       std::uint64_t now_ms)
{
    const bool finite = std::isfinite(pose.x) && std::isfinite(pose.y) &&
                        std::isfinite(pose.yaw);
    if (!finite) {
        invalidate_pose();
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

bool DieselNavigationBackend::has_valid_pose(std::uint64_t now_ms) const
{
    return has_pose_ && now_ms >= pose_ms_ &&
           now_ms - pose_ms_ <= pose_max_age_ms_;
}

bool DieselNavigationBackend::ready(std::uint64_t now_ms) const
{
    return has_map_ && has_valid_pose(now_ms);
}

bool DieselNavigationBackend::start(const NavigationGoal &goal,
                                    std::uint64_t now_ms)
{
    if (navigation_busy(status_) || route_active_ || !ready(now_ms) ||
        goal.frame_id != "map" || !std::isfinite(goal.x) ||
        !std::isfinite(goal.y) || !std::isfinite(goal.yaw))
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

void DieselNavigationBackend::build_route_guard_map(double radius)
{
    // 仅在底层地图/动态障碍版本变化或护栏半径漂移 > 1.5 cm 时重建护栏膨胀图，
    // 避免 2.5 cm 高密图（512x352）下 20 Hz 反复全图膨胀拖垮 7840HS CPU。
    if (route_guard_revision_ == map_revision_ && route_guard_radius_ >= 0.0 &&
        std::abs(route_guard_radius_ - radius) <= 0.015) {
        return;
    }
    std::string error;
    if (route_guard_.width() != active_map_.width() ||
        route_guard_.height() != active_map_.height() ||
        route_guard_.resolution() != active_map_.resolution()) {
        if (!route_guard_.init(active_map_.width(), active_map_.height(),
                               active_map_.resolution(), active_map_.origin(),
                               &error)) {
            return;
        }
    }
    (void)route_guard_.set_static_layer(active_map_, &error);
    if (radius > 0.0) {
        route_guard_.inflate(radius, radius * 1.2, 3.0);
    }
    diesel::nav::apply_preferred_regions(route_guard_, active_map_,
                                         active_regions_);
    route_guard_revision_ = map_revision_;
    route_guard_radius_ = radius;
}

bool DieselNavigationBackend::plan_route_segments(std::size_t from_waypoint,
                                                  bool reset_controller)
{
    if (!has_map_ || from_waypoint >= route_waypoints_.size()) {
        route_state_.last_error = diesel::nav::NavError::kInvalidInput;
        return false;
    }

    const double radius = std::max(0.0, engine_.options().robot_radius);
    diesel::nav::Costmap plan_map;
    std::string map_err;
    if (!plan_map.init(query_map_.width(), query_map_.height(),
                       query_map_.resolution(), query_map_.origin(),
                       &map_err) ||
        !plan_map.set_static_layer(query_map_, &map_err)) {
        route_state_.last_error = diesel::nav::NavError::kInvalidInput;
        return false;
    }

    // 预先在规划副本中对各剩余航点撤销膨胀外圈（保留原图实体障碍/动态障碍）。
    for (std::size_t i = from_waypoint; i < route_waypoints_.size(); ++i) {
        const auto &wp = route_waypoints_[i];
        int gx = 0;
        int gy = 0;
        if (!active_map_.world_to_grid({wp.x, wp.y}, &gx, &gy)) {
            route_state_.last_error = diesel::nav::NavError::kStartOutsideMap;
            return false;
        }
        const std::uint8_t raw_cost = active_map_.cost_at(gx, gy);
        if (raw_cost == diesel::nav::kCostLethal ||
            raw_cost == diesel::nav::kCostUnknown) {
            route_state_.last_error = diesel::nav::NavError::kGoalInLethal;
            return false;
        }
        clear_inflated_disc(plan_map, active_map_, {wp.x, wp.y}, radius * 1.2);
    }

    diesel::nav::Path stitched;
    std::vector<double> waypoint_s(route_waypoints_.size(), 0.0);
    diesel::nav::Pose2 anchor = pose_;
    double cumulative_s = 0.0;
    const diesel::nav::PlanningOptions plan_opts{};

    for (std::size_t i = from_waypoint; i < route_waypoints_.size(); ++i) {
        const diesel::nav::Pose2 target{route_waypoints_[i].x,
                                        route_waypoints_[i].y,
                                        route_waypoints_[i].yaw};
        if (dist2d(anchor.x, anchor.y, target.x, target.y) <= 1e-3) {
            if (stitched.empty()) {
                stitched.push_back(anchor);
            }
            waypoint_s[i] = cumulative_s;
            anchor = target;
            continue;
        }

        diesel::nav::Path seg;
        diesel::nav::NavError err =
            route_planner_.plan(plan_map, anchor, target, plan_opts, &seg);
        if (err != diesel::nav::NavError::kNone && i == from_waypoint) {
            // 车体起始位于膨胀边缘时撤销起点周围膨胀外圈后重试一次。
            clear_inflated_disc(plan_map, active_map_, {anchor.x, anchor.y},
                                radius * 1.3);
            seg.clear();
            err =
                route_planner_.plan(plan_map, anchor, target, plan_opts, &seg);
        }
        if (err != diesel::nav::NavError::kNone || seg.empty()) {
            route_state_.last_error = err == diesel::nav::NavError::kNone
                                          ? diesel::nav::NavError::kNoPath
                                          : err;
            return false;
        }

        for (std::size_t k = 0; k < seg.size(); ++k) {
            if (!stitched.empty() &&
                dist2d(stitched.back().x, stitched.back().y, seg[k].x,
                       seg[k].y) <= 1e-6) {
                continue;
            }
            if (!stitched.empty()) {
                cumulative_s += dist2d(stitched.back().x, stitched.back().y,
                                       seg[k].x, seg[k].y);
            }
            stitched.push_back(seg[k]);
        }
        waypoint_s[i] = cumulative_s;
        anchor = target;
    }

    if (stitched.size() < 2) {
        stitched.clear();
        stitched.push_back(pose_);
        const auto &last_wp = route_waypoints_.back();
        stitched.push_back({last_wp.x, last_wp.y, last_wp.yaw});
        cumulative_s = dist2d(pose_.x, pose_.y, last_wp.x, last_wp.y);
        waypoint_s.back() = cumulative_s;
    }

    route_path_ = std::move(stitched);
    route_cum_s_.assign(route_path_.size(), 0.0);
    for (std::size_t i = 1; i < route_path_.size(); ++i) {
        route_cum_s_[i] = route_cum_s_[i - 1] +
                          dist2d(route_path_[i - 1].x, route_path_[i - 1].y,
                                 route_path_[i].x, route_path_[i].y);
    }
    route_waypoint_s_ = std::move(waypoint_s);
    route_s_ = 0.0;
    route_best_s_ = 0.0;
    route_stall_timer_s_ = 0.0;
    route_state_.last_error = diesel::nav::NavError::kNone;
    route_state_.remaining_distance_m = route_cum_s_.back();

    // 停车容差须小于最终到达判定容差（同 NavEngine 约束，防到点前收油停死）。
    diesel::nav::PursuitParams pursuit = nav_params_.pursuit;
    if (pursuit.stop_tolerance >= route_options_.goal_tolerance_m) {
        pursuit.stop_tolerance = route_options_.goal_tolerance_m * 0.75;
    }
    if (reset_controller) {
        route_controller_ = diesel::nav::PursuitController(pursuit);
        route_controller_.reset();
    }
    update_remaining_path();
    return true;
}

bool DieselNavigationBackend::route_path_blocked_ahead(double lookahead_m) const
{
    if (route_path_.size() < 2 || route_cum_s_.empty()) {
        return false;
    }
    const double s_end = std::min(route_cum_s_.back(), route_s_ + lookahead_m);
    const double step = std::max(0.05, query_map_.resolution() * 2.0);
    for (double s = route_s_; s <= s_end; s += step) {
        const auto p = sample_path_at_s(route_path_, route_cum_s_, s);
        int ix = 0;
        int iy = 0;
        if (!query_map_.world_to_grid({p.x, p.y}, &ix, &iy) ||
            !query_map_.passable(ix, iy)) {
            return true;
        }
    }
    return false;
}

diesel::nav::Path
DieselNavigationBackend::extract_window_path(double s_start,
                                             double window_len) const
{
    diesel::nav::Path window;
    if (route_path_.size() < 2 || route_cum_s_.empty()) {
        return window;
    }
    const double total = route_cum_s_.back();
    const double s0 = std::max(0.0, std::min(s_start, total));
    const double s1 = std::max(s0, std::min(s0 + window_len, total));

    window.push_back(sample_path_at_s(route_path_, route_cum_s_, s0));
    for (std::size_t i = 0; i < route_path_.size(); ++i) {
        if (route_cum_s_[i] > s0 + 1e-4 && route_cum_s_[i] < s1 - 1e-4) {
            window.push_back(route_path_[i]);
        }
    }
    const auto tail = sample_path_at_s(route_path_, route_cum_s_, s1);
    if (dist2d(window.back().x, window.back().y, tail.x, tail.y) > 1e-4) {
        window.push_back(tail);
    }
    if (window.size() < 2) {
        window.clear();
        window.push_back(pose_);
        window.push_back(route_path_.back());
    }
    return window;
}

void DieselNavigationBackend::update_remaining_path()
{
    if (route_path_.empty() || route_cum_s_.empty()) {
        route_remaining_path_.clear();
        return;
    }
    route_remaining_path_ = extract_window_path(route_s_, route_cum_s_.back());
}

bool DieselNavigationBackend::start_route(
    const std::vector<NavigationGoal> &waypoints, std::uint64_t now_ms,
    const RouteOptions &options)
{
    if (navigation_busy(status_) || route_active_ || !ready(now_ms) ||
        waypoints.empty() || !valid_route_options(options)) {
        return false;
    }
    for (const auto &wp : waypoints) {
        if (wp.frame_id != "map" || !std::isfinite(wp.x) ||
            !std::isfinite(wp.y) || !std::isfinite(wp.yaw)) {
            return false;
        }
    }

    route_waypoints_ = waypoints;
    route_options_ = options;
    route_state_ = RouteState{};
    route_state_.waypoint_count = waypoints.size();
    route_state_.current_waypoint = 0;
    route_stall_replans_ = 0;
    route_map_dirty_ = false;
    route_start_ms_ = now_ms;
    route_last_poll_ms_ = now_ms;
    route_last_dynamic_replan_ms_ = 0;
    route_has_prev_pose_ = true;
    route_prev_pose_ = pose_;
    command_ = {};

    if (!plan_route_segments(0, true)) {
        route_state_.status = NavigationStatus::Failed;
        error_ = route_state_.last_error;
        route_active_ = false;
        return false;
    }

    route_active_ = true;
    route_state_.status = NavigationStatus::Running;
    error_ = diesel::nav::NavError::kNone;
    return true;
}

void DieselNavigationBackend::cancel_route(std::uint64_t)
{
    if (!route_active_) {
        command_ = {};
        return;
    }
    route_active_ = false;
    route_controller_.reset();
    command_ = {};
    route_state_.status = NavigationStatus::Canceled;
}

void DieselNavigationBackend::poll_route(std::uint64_t now_ms)
{
    if (!route_active_) {
        return;
    }
    if (!ready(now_ms) || now_ms <= route_last_poll_ms_) {
        command_ = {};
        if (!ready(now_ms)) {
            route_active_ = false;
            route_controller_.reset();
            route_state_.status = NavigationStatus::Failed;
            route_state_.last_error = diesel::nav::NavError::kInvalidInput;
            error_ = route_state_.last_error;
        }
        return;
    }

    const double dt =
        static_cast<double>(now_ms - route_last_poll_ms_) / 1000.0;
    route_last_poll_ms_ = now_ms;
    route_state_.elapsed_s =
        static_cast<double>(now_ms - route_start_ms_) / 1000.0;

    if (route_has_prev_pose_) {
        route_state_.total_distance_m +=
            dist2d(route_prev_pose_.x, route_prev_pose_.y, pose_.x, pose_.y);
    }
    route_prev_pose_ = pose_;
    route_has_prev_pose_ = true;

    // 1) 在单调局部弧长窗内投影当前位姿，绝不跨 S 弯腿跳点。
    double best_dist = std::numeric_limits<double>::max();
    double best_s = route_s_;
    const double s_lo = std::max(0.0, route_s_ - kLocalProjectionBackM);
    const double s_hi =
        std::min(route_cum_s_.back(), route_s_ + kLocalProjectionForwardM);
    for (std::size_t i = 0; i + 1 < route_path_.size(); ++i) {
        if (route_cum_s_[i + 1] < s_lo || route_cum_s_[i] > s_hi) {
            continue;
        }
        const double ax = route_path_[i].x;
        const double ay = route_path_[i].y;
        const double bx = route_path_[i + 1].x;
        const double by = route_path_[i + 1].y;
        const double dx = bx - ax;
        const double dy = by - ay;
        const double len2 = dx * dx + dy * dy;
        double t = 0.0;
        if (len2 > 1e-18) {
            t = std::max(
                0.0, std::min(1.0, ((pose_.x - ax) * dx + (pose_.y - ay) * dy) /
                                       len2));
        }
        const double qx = ax + dx * t;
        const double qy = ay + dy * t;
        const double d = dist2d(pose_.x, pose_.y, qx, qy);
        if (d < best_dist) {
            best_dist = d;
            best_s = route_cum_s_[i] + t * std::sqrt(len2);
        }
    }
    if (best_s > route_s_) {
        route_s_ = best_s;
    }

    // 2) 严格按顺序推进已通过的中间航点。
    while (route_state_.current_waypoint + 1 < route_waypoints_.size()) {
        const std::size_t idx = route_state_.current_waypoint;
        const double d_wp = dist2d(pose_.x, pose_.y, route_waypoints_[idx].x,
                                   route_waypoints_[idx].y);
        const bool reached_by_dist =
            d_wp <= route_options_.waypoint_pass_radius_m;
        const bool reached_by_arc =
            idx < route_waypoint_s_.size() &&
            route_s_ >= route_waypoint_s_[idx] -
                            route_options_.waypoint_pass_radius_m &&
            d_wp <= route_options_.waypoint_pass_radius_m * 1.8;
        if (!reached_by_dist && !reached_by_arc) {
            break;
        }
        ++route_state_.current_waypoint;
    }

    // 3) 最终终点到达判定（单趟自动停机 / 循环平滑续跑下一圈）。
    if (route_state_.current_waypoint + 1 == route_waypoints_.size()) {
        const auto &final_wp = route_waypoints_.back();
        const double d_final = dist2d(pose_.x, pose_.y, final_wp.x, final_wp.y);
        const double finish_tol = route_options_.loop
                                      ? route_options_.waypoint_pass_radius_m
                                      : route_options_.goal_tolerance_m;
        if (d_final <= finish_tol) {
            ++route_state_.completed_laps;
            if (!route_options_.loop) {
                route_state_.current_waypoint = route_waypoints_.size();
                route_state_.remaining_distance_m = 0.0;
                route_state_.status = NavigationStatus::Succeeded;
                route_state_.last_error = diesel::nav::NavError::kNone;
                route_active_ = false;
                route_controller_.reset();
                route_remaining_path_.clear();
                command_ = {};
                error_ = diesel::nav::NavError::kNone;
                return;
            }
            route_state_.current_waypoint = 0;
            if (!plan_route_segments(0, false)) {
                route_active_ = false;
                route_controller_.reset();
                route_state_.status = NavigationStatus::Failed;
                error_ = route_state_.last_error;
                command_ = {};
                return;
            }
        }
    }

    route_state_.remaining_distance_m =
        std::max(0.0, route_cum_s_.back() - route_s_);

    // 4) 动态障碍侵入前方路径：节流增量重规划，不消耗停滞失败预算。
    if (route_map_dirty_) {
        route_map_dirty_ = false;
        if (route_path_blocked_ahead(kDynamicObstacleLookaheadM) &&
            (route_last_dynamic_replan_ms_ == 0 ||
             now_ms - route_last_dynamic_replan_ms_ >=
                 kDynamicReplanMinIntervalMs)) {
            route_last_dynamic_replan_ms_ = now_ms;
            if (plan_route_segments(route_state_.current_waypoint, false)) {
                ++route_state_.replan_count;
            } else {
                // 前方被动态障碍暂时堵死：先零速停住，待停滞计时或障碍移开后重试。
                command_ = {};
                route_controller_.reset();
                update_remaining_path();
                return;
            }
        }
    }

    // 5) 路径偏离或停滞重规划（受 max_replans 预算约束）。
    bool need_recovery_replan = best_dist > route_options_.replan_deviation_m;
    if (route_s_ > route_best_s_ + route_options_.stall_progress_m) {
        route_best_s_ = route_s_;
        route_stall_timer_s_ = 0.0;
    } else {
        route_stall_timer_s_ += dt;
        if (route_stall_timer_s_ >= route_options_.stall_window_s) {
            need_recovery_replan = true;
        }
    }
    if (need_recovery_replan) {
        if (route_stall_replans_ >= route_options_.max_replans) {
            route_active_ = false;
            route_controller_.reset();
            route_state_.status = NavigationStatus::Failed;
            route_state_.last_error = diesel::nav::NavError::kRecoveryExhausted;
            error_ = route_state_.last_error;
            command_ = {};
            return;
        }
        ++route_stall_replans_;
        if (!plan_route_segments(route_state_.current_waypoint, true)) {
            route_active_ = false;
            route_controller_.reset();
            route_state_.status = NavigationStatus::Failed;
            error_ = route_state_.last_error;
            command_ = {};
            return;
        }
        ++route_state_.replan_count;
    }

    // 6)
    // 提取前向单调滑窗并做护栏碰撞预判，拷贝控制器试算防止失败分支污染速度历史。
    const auto window_path =
        extract_window_path(route_s_, route_options_.window_length_m);
    const auto &eng_opt = engine_.options();
    const double here_clear = local_clearance_on_map(
        active_map_, {pose_.x, pose_.y}, eng_opt.robot_radius * 2.0);
    // 连续高速绕桩时护栏半径贴近完整车体半径（0.95*r），防止纯追踪切发卡弯内圈蹭桩；
    // 若起点已贴墙则按实测净空自适应退让但不低于 guard_floor_ratio。
    const double guard_radius =
        std::min(eng_opt.robot_radius * 0.95,
                 std::max(eng_opt.robot_radius * eng_opt.guard_floor_ratio,
                          here_clear * 0.85));
    build_route_guard_map(guard_radius);

    const double scales[4] = {1.0, 0.65, 0.4, 0.2};
    diesel::nav::VelocityCommand chosen{};
    diesel::nav::PursuitController chosen_controller = route_controller_;
    bool safe_found = false;
    for (double scale : scales) {
        diesel::nav::PursuitController trial = route_controller_;
        trial.set_lookahead_scale(scale);
        diesel::nav::VelocityCommand candidate{};
        const auto err = trial.compute(pose_, window_path, dt, &candidate);
        if (err != diesel::nav::NavError::kNone) {
            continue;
        }
        const diesel::nav::Vec2 here{pose_.x, pose_.y};
        const double v = std::hypot(candidate.vx, candidate.vy);
        const double horizon =
            std::max(0.18, v * std::max(0.20, eng_opt.preview_time_s));
        const double scale_dir = v > 1e-9 ? horizon / v : 0.0;
        const diesel::nav::Vec2 ahead{pose_.x + candidate.vx * scale_dir,
                                      pose_.y + candidate.vy * scale_dir};
        if (segment_clear_on_map(route_guard_, here, ahead)) {
            chosen = candidate;
            chosen_controller = trial;
            safe_found = true;
            break;
        }
    }

    if (safe_found) {
        route_controller_ = chosen_controller;
        route_controller_.set_lookahead_scale(1.0);
        command_ = chosen;
        error_ = diesel::nav::NavError::kNone;
        update_remaining_path();
        return;
    }

    // 所有前视均判前方有碰险：尝试 8
    // 方向局部脱困，若无净空增长则停车等待重规划。
    const diesel::nav::Vec2 here{pose_.x, pose_.y};
    const double probe = std::max(0.3, eng_opt.robot_radius * 1.2);
    double best_clear = here_clear;
    diesel::nav::Vec2 best_dir{0.0, 0.0};
    for (int k = 0; k < 8; ++k) {
        const double angle = 2.0 * kPi * static_cast<double>(k) / 8.0;
        const diesel::nav::Vec2 dir{std::cos(angle), std::sin(angle)};
        const diesel::nav::Vec2 ahead{here.x + dir.x * probe,
                                      here.y + dir.y * probe};
        if (!segment_clear_on_map(active_map_, here, ahead)) {
            continue;
        }
        const double clear = local_clearance_on_map(active_map_, ahead,
                                                    eng_opt.robot_radius * 2.0);
        if (clear > best_clear + 0.01) {
            best_clear = clear;
            best_dir = dir;
        }
    }
    if (best_dir.x != 0.0 || best_dir.y != 0.0) {
        const double speed = route_controller_.params().max_linear * 0.3;
        command_ = {best_dir.x * speed, best_dir.y * speed, 0.0};
        error_ = diesel::nav::NavError::kNone;
    } else {
        route_controller_.reset();
        command_ = {};
        error_ = diesel::nav::NavError::kProgressStalled;
    }
    update_remaining_path();
}

} // 命名空间 diesel::decision

#pragma once

#include "diesel/decision/navigation.hpp"
#include "diesel/nav/astar_planner.hpp"
#include "diesel/nav/costmap.hpp"
#include "diesel/nav/nav_engine.hpp"
#include "diesel/nav/params.hpp"
#include "diesel/nav/pursuit_controller.hpp"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace diesel::decision {

/// 连续多航点路线跟踪参数（面向 2027.1.6 全自动绕桩与场地演示）。
struct RouteOptions {
    /// false：单趟到达最终终点自动停机（必做绕桩计时）；true：循环巡航（选做场地演示）。
    bool loop = false;
    /// 中间航点顺滑通过半径（米）：到达该半径内即推进下一航点，不停顿。
    double waypoint_pass_radius_m = 0.45;
    /// 最终终点停机判定容差（米）。
    double goal_tolerance_m = 0.18;
    /// 前向单调滑窗长度（米）：防 S 弯/往返路径跨腿跳点且不触发中途减速。
    double window_length_m = 4.5;
    /// 偏离规划路径超过该阈值触发重规划（米）。
    double replan_deviation_m = 0.60;
    /// 停滞判定窗口（秒）与最小推进量（米）。
    double stall_window_s = 2.5;
    double stall_progress_m = 0.05;
    /// 偏离/停滞重规划预算上限（动态障碍增量重规划单列不占此预算）。
    int max_replans = 6;
};

/// 连续多航点路线运行状态（供 ROS 节点、RViz2 HUD 与考核计时消费）。
struct RouteState {
    NavigationStatus status = NavigationStatus::Idle;
    std::size_t current_waypoint = 0;
    std::size_t completed_laps = 0;
    std::size_t waypoint_count = 0;
    double elapsed_s = 0.0;
    double total_distance_m = 0.0;
    double remaining_distance_m = 0.0;
    int replan_count = 0;
    diesel::nav::NavError last_error = diesel::nav::NavError::kNone;
};

/// diesel_navigation 核心库的单线程适配器；地图与位姿由宿主提供。
/// 每次 poll / poll_route 后读取 command()，由宿主决定是否送到底盘。
class DieselNavigationBackend final : public NavigationBackend {
  public:
    /// 装入导航参数与隧道区域；仅能在任务启动前调用。
    bool configure(const diesel::nav::NavParams &params,
                   const std::vector<diesel::nav::RectRegion> &regions);
    /// 复制静态地图快照并重建实时工作图与膨胀查询图；运行中的任务不允许换图。
    bool set_map(const diesel::nav::CostmapView &map);
    /// 在静态底图之上叠画当前帧动态障碍（空列表清除全部动态障碍）。
    bool set_dynamic_obstacles(
        const std::vector<diesel::nav::DynamicObstacle> &obstacles);
    /// 运行时开关隧道强制通行区域（用于 tunnel_bypass_active / no_tunnel）。
    void set_tunnel_enabled(bool enabled);
    /// 当前是否允许规划器使用 force_open 隧道区域。
    bool tunnel_enabled() const { return tunnel_enabled_; }
    /// 地图无效时停止当前任务并清零指令。
    void invalidate_map();
    /// 定位失锁/无效时立即使位姿失效并归零指令（fail-closed，无需等看门狗超时）。
    void invalidate_pose();
    /// 位姿与时间戳使用同一单调时钟域；单位为毫秒。
    void set_pose(const diesel::nav::Pose2 &pose, std::uint64_t now_ms);
    /// 设置位姿看门狗超时（毫秒），与配置参数联动，禁止硬编码。
    void set_pose_max_age_ms(std::uint64_t max_age_ms)
    {
        if (max_age_ms > 0) {
            pose_max_age_ms_ = max_age_ms;
        }
    }
    bool ready(std::uint64_t now_ms) const;
    bool has_map() const { return has_map_; }
    bool has_valid_pose(std::uint64_t now_ms) const;
    diesel::nav::Pose2 last_pose() const { return pose_; }
    double robot_radius_m() const { return engine_.options().robot_radius; }
    /// 只读访问与规划器同源的膨胀代价图（供 RViz2 实时可视化发布）。
    const diesel::nav::Costmap &query_map() const { return query_map_; }
    /// 只读访问当前已叠画的动态障碍列表。
    const std::vector<diesel::nav::DynamicObstacle> &dynamic_obstacles() const
    {
        return dynamic_obstacles_;
    }

    bool start(const NavigationGoal &goal, std::uint64_t now_ms) override;
    void poll(std::uint64_t now_ms) override;
    void cancel(std::uint64_t now_ms) override;
    NavigationStatus status() const override { return status_; }
    bool query_map_cost(double map_x, double map_y, double &normalized_cost,
                        bool &lethal) const override;
    diesel::nav::VelocityCommand command() const { return command_; }
    diesel::nav::NavError last_error() const { return error_; }
    /// 返回最近一次单目标规划路径，用于测试与轨迹诊断。
    const diesel::nav::Path &current_path() const { return engine_.path(); }
    /// 返回当前生效路径（连续路线模式返回剩余拼接路径，常规模式返回单目标路径）。
    const diesel::nav::Path &active_path() const
    {
        if (route_active_ ||
            route_state_.status == NavigationStatus::Succeeded) {
            return route_remaining_path_;
        }
        return engine_.path();
    }

    /// 启动连续多航点路线跟踪（单趟或循环）；与单目标 start() 互斥。
    bool start_route(const std::vector<NavigationGoal> &waypoints,
                     std::uint64_t now_ms, const RouteOptions &options = {});
    /// 推进连续多航点路线一个控制周期，更新 command() 与 route_state()。
    void poll_route(std::uint64_t now_ms);
    /// 立即取消连续多航点路线并归零速度指令。
    void cancel_route(std::uint64_t now_ms);
    bool route_active() const { return route_active_; }
    const RouteState &route_state() const { return route_state_; }
    const std::vector<NavigationGoal> &route_waypoints() const
    {
        return route_waypoints_;
    }

  private:
    void apply_active_regions();
    bool rebuild_maps();
    bool plan_route_segments(std::size_t from_waypoint, bool reset_controller);
    bool route_path_blocked_ahead(double lookahead_m) const;
    diesel::nav::Path extract_window_path(double s_start,
                                          double window_len) const;
    void update_remaining_path();
    void build_route_guard_map(double radius);

    diesel::nav::NavParams nav_params_{};
    diesel::nav::NavEngine engine_;
    diesel::nav::Costmap static_map_;
    diesel::nav::Costmap active_map_;
    diesel::nav::Costmap query_map_;
    std::vector<diesel::nav::RectRegion> all_regions_;
    std::vector<diesel::nav::RectRegion> active_regions_;
    std::vector<diesel::nav::DynamicObstacle> dynamic_obstacles_;
    bool tunnel_enabled_{true};
    diesel::nav::Pose2 pose_{};
    diesel::nav::VelocityCommand command_{};
    diesel::nav::NavError error_{diesel::nav::NavError::kNone};
    NavigationStatus status_{NavigationStatus::Idle};
    std::uint64_t pose_ms_{0};
    std::uint64_t pose_max_age_ms_{250};
    std::uint64_t last_poll_ms_{0};
    bool has_map_{false};
    bool has_pose_{false};
    std::uint64_t map_revision_{0};

    // 连续多航点路线运行状态。
    diesel::nav::AstarPlanner route_planner_{};
    diesel::nav::PursuitController route_controller_{};
    diesel::nav::Costmap route_guard_{};
    std::uint64_t route_guard_revision_{0};
    double route_guard_radius_{-1.0};
    RouteOptions route_options_{};
    RouteState route_state_{};
    std::vector<NavigationGoal> route_waypoints_;
    diesel::nav::Path route_path_;
    diesel::nav::Path route_remaining_path_;
    std::vector<double> route_cum_s_;
    std::vector<double> route_waypoint_s_;
    double route_s_{0.0};
    double route_best_s_{0.0};
    double route_stall_timer_s_{0.0};
    int route_stall_replans_{0};
    bool route_active_{false};
    bool route_map_dirty_{false};
    bool route_has_prev_pose_{false};
    diesel::nav::Pose2 route_prev_pose_{};
    std::uint64_t route_start_ms_{0};
    std::uint64_t route_last_poll_ms_{0};
    std::uint64_t route_last_dynamic_replan_ms_{0};
};

} // 命名空间 diesel::decision

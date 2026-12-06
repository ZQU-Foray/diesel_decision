#pragma once

#include "diesel/decision/navigation.hpp"
#include "diesel/nav/costmap.hpp"
#include "diesel/nav/nav_engine.hpp"
#include "diesel/nav/params.hpp"
#include <vector>

namespace diesel::decision {

/// diesel_navigation 核心库的单线程适配器；地图与位姿由宿主提供。
/// 每次 poll 后读取 command()，由宿主决定是否送到底盘。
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
    bool start(const NavigationGoal &goal, std::uint64_t now_ms) override;
    void poll(std::uint64_t now_ms) override;
    void cancel(std::uint64_t now_ms) override;
    NavigationStatus status() const override { return status_; }
    bool query_map_cost(double map_x, double map_y, double &normalized_cost,
                        bool &lethal) const override;
    diesel::nav::VelocityCommand command() const { return command_; }
    diesel::nav::NavError last_error() const { return error_; }
    /// 返回最近一次规划出的路径，用于测试与轨迹诊断。
    const diesel::nav::Path &current_path() const { return engine_.path(); }

  private:
    void apply_active_regions();
    bool rebuild_maps();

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
};

} // 命名空间 diesel::decision

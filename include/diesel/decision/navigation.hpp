#pragma once

#include <cstdint>
#include <string>

namespace diesel::decision {

/// 地图导航目标；坐标单位为米，偏航角单位为弧度。
struct NavigationGoal {
    std::string frame_id = "map";
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

enum class NavigationStatus {
    Idle,
    Running,
    Succeeded,
    Failed,
    Canceling,
    Canceled
};

/// 单机器人独占的非阻塞导航接口；调用者和后端须由同一线程串行调用。
/// 后端负责目标标识与迟到反馈隔离，status 只能反映最后接受的目标。
/// start 返回 false 表示目标未接受且未启动；取消后须等待终态才能重新 start。
class NavigationBackend {
  public:
    virtual ~NavigationBackend() = default;
    virtual bool start(const NavigationGoal &goal, std::uint64_t now_ms) = 0;
    virtual void poll(std::uint64_t now_ms) = 0;
    virtual void cancel(std::uint64_t now_ms) = 0;
    virtual NavigationStatus status() const = 0;
    /// 可选地图代价查询（真实 map 坐标，单位米）；返回 false 表示无地图信息，
    /// 调用方将退化为纯几何评分。
    virtual bool query_map_cost(double /*map_x*/, double /*map_y*/,
                                double & /*normalized_cost*/,
                                bool & /*lethal*/) const
    {
        return false;
    }
};

inline bool navigation_busy(NavigationStatus status)
{
    return status == NavigationStatus::Running ||
           status == NavigationStatus::Canceling;
}

} // 命名空间 diesel::decision

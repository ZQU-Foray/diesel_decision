#pragma once

#include "diesel/decision/defend_point_scorer.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace diesel::decision {

/// 2D 静态占据栅格（与 ROS nav_msgs/OccupancyGrid 语义一致，零外部依赖）。
/// 栅格值：-1 表示未知区域（按 fail-closed 处理并参与静态膨胀），0..100
/// 表示占据概率。
struct OccupancyGrid2D {
    int width = 0;              // 栅格列数（X 轴，须 > 0）。
    int height = 0;             // 栅格行数（Y 轴，须 > 0）。
    double resolution_m = 0.05; // 栅格分辨率（米/格，须 > 0）。
    double origin_x_m = 0.0;    // 栅格 (0, 0) 左下角在 map 系的 X（米）。
    double origin_y_m = 0.0;    // 栅格 (0, 0) 左下角在 map 系的 Y（米）。
    std::vector<std::int8_t>
        cells; // 行优先（y * width + x），size == width * height。
};

/// 动态障碍物圆形近似（对应 localization/dynamic_obstacles 单条障碍）。
struct DynamicObstacleCircle {
    double x_m = 0.0;      // map 坐标系中心 X（米）。
    double y_m = 0.0;      // map 坐标系中心 Y（米）。
    double radius_m = 0.0; // 外接圆半径（米，须 >= 0）。

    /// 由定位障碍盒中心与尺寸 (size_x_m, size_y_m) 构造保守外接半宽圆形障碍。
    /// 若输入非有限或尺寸为负，返回含 NaN 的无效对象以触发调用侧整帧
    /// fail-closed 拒收。
    static DynamicObstacleCircle from_box(double cx_m, double cy_m,
                                          double size_x_m, double size_y_m);
};

/// 局部 2D 代价查询器配置（默认参数对齐 diesel_navigation shared.yaml 2027
/// 哨兵标定）。
struct LocalCostmapConfig {
    // 车体安全膨胀半径（米）：593 mm 哨兵外包络半宽 0.2965 m +
    // 裕量（shared.yaml）。
    double robot_radius_m = 0.32;
    // 膨胀衰减外半径（米）：约 robot_radius_m * 1.8，提供离墙梯度供
    // DefendPointScorer 选点。
    double inflation_radius_m = 0.58;
    // 指数衰减系数（与 diesel_navigation Costmap::inflate
    // 一致，原型经验值 3.0）。
    double cost_scaling_factor = 3.0;
    // 静态占据栅格致死阈值（0..100，ROS OccupancyGrid 常规 65 阈值）。
    std::int8_t lethal_occupancy_threshold = 65;
    // 动态障碍快照最大有效时长（毫秒）：对齐 diesel_interfaces#20 定位 500 ms
    // TTL 共识。
    std::uint64_t dynamic_obstacle_ttl_ms = 500;
    // 动态障碍额外安全裕量（米）：叠加在 robot_radius_m + obstacle.radius_m
    // 上。
    double dynamic_padding_m = 0.0;
};

/// 纯 C++17 轻量 2D 局部代价查询器（零 ROS 与零导航库依赖）。
///
/// 适用场景：当导航独立运行在跨进程 NavigateToGoal.action
/// 节点中、决策节点不再内嵌 NavEngine 时，向 DefendPointScorer
/// 提供静态占据图膨胀代价与实时动态障碍避障查询。
///
/// 契约保证：
/// - 静态层：采用 O(W * H)
/// 精确二维平方欧氏距离变换预计算静态致死区与指数膨胀带，
///   未知格（cell < 0）严格 fail-closed 且同步作为膨胀距离起点；
/// - 动态层：整帧快照覆盖，空数组立即清空无历史残留；过期（> TTL）自动清除并在
///   dynamic_obstacles_fresh(now_ms)
///   显式标记失鲜；重复或乱序旧时间戳直接拒绝且不延长 TTL；
/// - 查询安全：未加载地图、非法配置、越界或 NaN/Inf 查询坐标一律返回
/// fail-closed MapCellCost{}。
class LocalCostmapQuery {
  public:
    explicit LocalCostmapQuery(LocalCostmapConfig config = {});

    /// 更新配置；若已加载静态栅格则立即重算静态膨胀场。非法配置返回 false
    /// 且不破坏原状态。
    bool set_config(const LocalCostmapConfig &config);
    const LocalCostmapConfig &config() const { return config_; }
    bool config_valid() const { return config_valid_; }

    /// 加载静态占据栅格并预计算静态膨胀场；输入非法时返回 false
    /// 且保留原有效地图。
    bool set_static_grid(const OccupancyGrid2D &grid);
    /// 主动失效静态地图，后续查询统一 fail-closed 返回默认 MapCellCost{}。
    void invalidate_static_grid();
    bool has_static_grid() const { return config_valid_ && has_static_grid_; }

    /// 接入整帧动态障碍快照（单调时钟 stamp_ms，毫秒）。
    /// - 任一障碍坐标/半径非有限或半径 < 0：整帧拒绝返回
    /// false，不修改已有快照；
    /// - stamp_ms <= 上一次已接收时间戳：拒绝乱序或重复帧返回 false，不延长
    /// TTL；
    /// - 空列表且时间戳严格递增：立即清空当前动态障碍并刷新新鲜时间戳，返回
    /// true。
    bool update_dynamic_obstacles(
        const std::vector<DynamicObstacleCircle> &obstacles,
        std::uint64_t stamp_ms);
    /// 会话复位：清空动态障碍快照与时间戳记录。
    void clear_dynamic_obstacles();

    /// 返回动态障碍快照在 now_ms 时刻是否处于有效 TTL 窗口内（诊断用途）。
    bool dynamic_obstacles_fresh(std::uint64_t now_ms) const;
    /// 返回 now_ms 时刻当前生效（新鲜未过期）的动态障碍数量。
    std::size_t active_dynamic_obstacle_count(std::uint64_t now_ms) const;

    /// 查询真实 map 坐标系 (map_x, map_y) 在 now_ms 时刻的静态+动态膨胀代价。
    MapCellCost query(double map_x, double map_y, std::uint64_t now_ms) const;

    /// 构造供 DefendPointScorer 使用的 CostQuery 回调；
    /// 调用方须保证返回的回调执行期间当前 LocalCostmapQuery 实例保持有效。
    CostQuery make_cost_query(std::uint64_t now_ms) const;

  private:
    static bool is_valid_config(const LocalCostmapConfig &config);
    bool rebuild_static_inflation();

    LocalCostmapConfig config_{};
    bool config_valid_ = true;

    bool has_static_grid_ = false;
    OccupancyGrid2D static_grid_{};
    std::vector<std::uint8_t> static_state_;
    std::vector<double> static_cost_;

    bool has_dynamic_snapshot_ = false;
    std::uint64_t last_dynamic_stamp_ms_ = 0;
    std::vector<DynamicObstacleCircle> dynamic_obstacles_;
};

} // 命名空间 diesel::decision

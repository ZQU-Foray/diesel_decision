#include "diesel/decision/local_costmap_query.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace diesel::decision {
namespace {

constexpr std::uint8_t kCellFree = 0;
constexpr std::uint8_t kCellLethal = 1;
constexpr std::uint8_t kCellUnknown = 2;

// 防止异常超大尺寸导致乘法溢出或内存耗尽（400 万格 ≈ 100 m × 100 m @ 5 cm）。
constexpr std::size_t kMaxGridCells = 4000000u;
constexpr double kEdtInf = 1e20;
constexpr double kEpsilon = 1e-9;

/// 一维精确平方欧氏距离变换（Felzenszwalb & Huttenlocher, 2012），O(n)
/// 线性时间。
void edt_1d(const std::vector<double> &f, int n, std::vector<double> &out,
            std::vector<int> &v, std::vector<double> &z)
{
    int k = -1;
    for (int q = 0; q < n; ++q) {
        const double fq = f[static_cast<std::size_t>(q)];
        if (fq >= kEdtInf * 0.5) {
            continue;
        }
        if (k < 0) {
            k = 0;
            v[0] = q;
            z[0] = -kEdtInf;
            z[1] = kEdtInf;
            continue;
        }
        const double qd = static_cast<double>(q);
        double s = 0.0;
        while (true) {
            const int vk = v[static_cast<std::size_t>(k)];
            const double vkd = static_cast<double>(vk);
            s = ((fq + qd * qd) -
                 (f[static_cast<std::size_t>(vk)] + vkd * vkd)) /
                (2.0 * (qd - vkd));
            if (s <= z[static_cast<std::size_t>(k)]) {
                --k;
            } else {
                break;
            }
        }
        ++k;
        v[static_cast<std::size_t>(k)] = q;
        z[static_cast<std::size_t>(k)] = s;
        z[static_cast<std::size_t>(k + 1)] = kEdtInf;
    }

    if (k < 0) {
        std::fill(out.begin(), out.begin() + n, kEdtInf);
        return;
    }

    int idx = 0;
    for (int q = 0; q < n; ++q) {
        const double qd = static_cast<double>(q);
        while (z[static_cast<std::size_t>(idx + 1)] < qd) {
            ++idx;
        }
        const int vidx = v[static_cast<std::size_t>(idx)];
        const double diff = qd - static_cast<double>(vidx);
        out[static_cast<std::size_t>(q)] =
            diff * diff + f[static_cast<std::size_t>(vidx)];
    }
}

double compute_decay_cost(double dist_m, const LocalCostmapConfig &config)
{
    const double decay_span = config.inflation_radius_m - config.robot_radius_m;
    if (decay_span <= kEpsilon) {
        return 0.0;
    }
    const double ratio =
        std::clamp((dist_m - config.robot_radius_m) / decay_span, 0.0, 1.0);
    return std::clamp(std::exp(-config.cost_scaling_factor * ratio), 0.0, 1.0);
}

} // 匿名命名空间

DynamicObstacleCircle DynamicObstacleCircle::from_box(double cx_m, double cy_m,
                                                      double size_x_m,
                                                      double size_y_m)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    if (!std::isfinite(cx_m) || !std::isfinite(cy_m) ||
        !std::isfinite(size_x_m) || !std::isfinite(size_y_m) ||
        size_x_m < 0.0 || size_y_m < 0.0) {
        return {nan, nan, nan};
    }
    return {cx_m, cy_m, 0.5 * std::max(size_x_m, size_y_m)};
}

LocalCostmapQuery::LocalCostmapQuery(LocalCostmapConfig config)
    : config_(config), config_valid_(is_valid_config(config))
{
}

bool LocalCostmapQuery::is_valid_config(const LocalCostmapConfig &config)
{
    return std::isfinite(config.robot_radius_m) &&
           config.robot_radius_m >= 0.0 &&
           std::isfinite(config.inflation_radius_m) &&
           config.inflation_radius_m >= config.robot_radius_m &&
           std::isfinite(config.cost_scaling_factor) &&
           config.cost_scaling_factor > 0.0 &&
           config.lethal_occupancy_threshold >= 1 &&
           config.lethal_occupancy_threshold <= 100 &&
           config.dynamic_obstacle_ttl_ms > 0 &&
           std::isfinite(config.dynamic_padding_m) &&
           config.dynamic_padding_m >= 0.0;
}

bool LocalCostmapQuery::set_config(const LocalCostmapConfig &config)
{
    if (!is_valid_config(config)) {
        return false;
    }
    config_ = config;
    config_valid_ = true;
    if (has_static_grid_) {
        return rebuild_static_inflation();
    }
    return true;
}

bool LocalCostmapQuery::set_static_grid(const OccupancyGrid2D &grid)
{
    if (!config_valid_ || grid.width <= 0 || grid.height <= 0 ||
        !std::isfinite(grid.resolution_m) || grid.resolution_m <= 0.0 ||
        !std::isfinite(grid.origin_x_m) || !std::isfinite(grid.origin_y_m)) {
        return false;
    }
    const std::size_t w = static_cast<std::size_t>(grid.width);
    const std::size_t h = static_cast<std::size_t>(grid.height);
    if (w > kMaxGridCells / h) {
        return false;
    }
    const std::size_t total = w * h;
    if (grid.cells.size() != total) {
        return false;
    }

    static_grid_ = grid;
    has_static_grid_ = true;
    if (!rebuild_static_inflation()) {
        invalidate_static_grid();
        return false;
    }
    return true;
}

void LocalCostmapQuery::invalidate_static_grid()
{
    has_static_grid_ = false;
    static_grid_ = {};
    static_state_.clear();
    static_cost_.clear();
}

bool LocalCostmapQuery::rebuild_static_inflation()
{
    if (!config_valid_ || !has_static_grid_) {
        return false;
    }
    const int width = static_grid_.width;
    const int height = static_grid_.height;
    const std::size_t w = static_cast<std::size_t>(width);
    const std::size_t h = static_cast<std::size_t>(height);
    const std::size_t total = w * h;

    static_state_.assign(total, kCellFree);
    static_cost_.assign(total, 0.0);

    // 静态占据格与未知格（cell < 0）均作为距离变换起点（对齐 diesel_navigation
    // Costmap 审计 CM-5：避免紧贴未知边界被当成开阔自由格）。
    std::vector<double> col_sq(total, kEdtInf);
    const int max_dim = std::max(width, height);
    std::vector<double> line_in(static_cast<std::size_t>(max_dim), kEdtInf);
    std::vector<double> line_out(static_cast<std::size_t>(max_dim), kEdtInf);
    std::vector<int> v(static_cast<std::size_t>(max_dim), 0);
    std::vector<double> z(static_cast<std::size_t>(max_dim) + 1u, 0.0);

    // 第一遍：沿列方向（Y 轴）做一维精确平方距离变换。
    for (int ix = 0; ix < width; ++ix) {
        for (int iy = 0; iy < height; ++iy) {
            const std::size_t idx =
                static_cast<std::size_t>(iy) * w + static_cast<std::size_t>(ix);
            const std::int8_t cell = static_grid_.cells[idx];
            const bool is_seed =
                cell < 0 || cell >= config_.lethal_occupancy_threshold;
            line_in[static_cast<std::size_t>(iy)] = is_seed ? 0.0 : kEdtInf;
        }
        edt_1d(line_in, height, line_out, v, z);
        for (int iy = 0; iy < height; ++iy) {
            const std::size_t idx =
                static_cast<std::size_t>(iy) * w + static_cast<std::size_t>(ix);
            col_sq[idx] = line_out[static_cast<std::size_t>(iy)];
        }
    }

    // 第二遍：沿行方向（X 轴）完成二维精确平方欧氏距离变换并映射膨胀代价。
    const double res = static_grid_.resolution_m;
    for (int iy = 0; iy < height; ++iy) {
        const std::size_t row_offset = static_cast<std::size_t>(iy) * w;
        for (int ix = 0; ix < width; ++ix) {
            line_in[static_cast<std::size_t>(ix)] =
                col_sq[row_offset + static_cast<std::size_t>(ix)];
        }
        edt_1d(line_in, width, line_out, v, z);

        for (int ix = 0; ix < width; ++ix) {
            const std::size_t idx = row_offset + static_cast<std::size_t>(ix);
            const std::int8_t cell = static_grid_.cells[idx];
            if (cell < 0) {
                static_state_[idx] = kCellUnknown;
                static_cost_[idx] = 1.0;
                continue;
            }
            if (cell >= config_.lethal_occupancy_threshold) {
                static_state_[idx] = kCellLethal;
                static_cost_[idx] = 1.0;
                continue;
            }
            const double sq = line_out[static_cast<std::size_t>(ix)];
            if (sq >= kEdtInf * 0.5) {
                static_state_[idx] = kCellFree;
                static_cost_[idx] = 0.0;
                continue;
            }
            const double dist_m = std::sqrt(sq) * res;
            if (dist_m <= config_.robot_radius_m + kEpsilon) {
                static_state_[idx] = kCellLethal;
                static_cost_[idx] = 1.0;
            } else if (dist_m < config_.inflation_radius_m) {
                static_state_[idx] = kCellFree;
                static_cost_[idx] = compute_decay_cost(dist_m, config_);
            } else {
                static_state_[idx] = kCellFree;
                static_cost_[idx] = 0.0;
            }
        }
    }
    return true;
}

bool LocalCostmapQuery::update_dynamic_obstacles(
    const std::vector<DynamicObstacleCircle> &obstacles, std::uint64_t stamp_ms)
{
    if (!config_valid_) {
        return false;
    }
    for (const auto &obs : obstacles) {
        if (!std::isfinite(obs.x_m) || !std::isfinite(obs.y_m) ||
            !std::isfinite(obs.radius_m) || obs.radius_m < 0.0) {
            return false;
        }
    }
    // 严格单调：忽略乱序旧帧与重复时间戳帧，防止重复投递变相续命 TTL。
    if (has_dynamic_snapshot_ && stamp_ms <= last_dynamic_stamp_ms_) {
        return false;
    }
    dynamic_obstacles_ = obstacles;
    has_dynamic_snapshot_ = true;
    last_dynamic_stamp_ms_ = stamp_ms;
    return true;
}

void LocalCostmapQuery::clear_dynamic_obstacles()
{
    has_dynamic_snapshot_ = false;
    last_dynamic_stamp_ms_ = 0;
    dynamic_obstacles_.clear();
}

bool LocalCostmapQuery::dynamic_obstacles_fresh(std::uint64_t now_ms) const
{
    return config_valid_ && has_dynamic_snapshot_ &&
           now_ms >= last_dynamic_stamp_ms_ &&
           (now_ms - last_dynamic_stamp_ms_) <= config_.dynamic_obstacle_ttl_ms;
}

std::size_t
LocalCostmapQuery::active_dynamic_obstacle_count(std::uint64_t now_ms) const
{
    return dynamic_obstacles_fresh(now_ms) ? dynamic_obstacles_.size() : 0u;
}

MapCellCost LocalCostmapQuery::query(double map_x, double map_y,
                                     std::uint64_t now_ms) const
{
    if (!config_valid_ || !has_static_grid_ || !std::isfinite(map_x) ||
        !std::isfinite(map_y)) {
        return {};
    }
    const double gx =
        (map_x - static_grid_.origin_x_m) / static_grid_.resolution_m;
    const double gy =
        (map_y - static_grid_.origin_y_m) / static_grid_.resolution_m;
    if (!std::isfinite(gx) || !std::isfinite(gy) || gx < 0.0 || gy < 0.0 ||
        gx >= static_cast<double>(static_grid_.width) ||
        gy >= static_cast<double>(static_grid_.height)) {
        return {};
    }
    const int ix = static_cast<int>(std::floor(gx));
    const int iy = static_cast<int>(std::floor(gy));
    if (ix < 0 || ix >= static_grid_.width || iy < 0 ||
        iy >= static_grid_.height) {
        return {};
    }

    const std::size_t idx = static_cast<std::size_t>(iy) *
                                static_cast<std::size_t>(static_grid_.width) +
                            static_cast<std::size_t>(ix);
    const std::uint8_t state = static_state_[idx];
    if (state == kCellUnknown) {
        // 未知格严格 fail-closed（valid=false, lethal=true）。
        return {};
    }
    if (state == kCellLethal) {
        return MapCellCost{true, 1.0, true};
    }

    double cost = static_cost_[idx];
    if (dynamic_obstacles_fresh(now_ms)) {
        for (const auto &obs : dynamic_obstacles_) {
            const double dist_surface =
                std::hypot(map_x - obs.x_m, map_y - obs.y_m) - obs.radius_m -
                config_.dynamic_padding_m;
            if (dist_surface <= config_.robot_radius_m + kEpsilon) {
                return MapCellCost{true, 1.0, true};
            }
            if (dist_surface < config_.inflation_radius_m) {
                cost =
                    std::max(cost, compute_decay_cost(dist_surface, config_));
            }
        }
    }
    return MapCellCost{true, cost, false};
}

CostQuery LocalCostmapQuery::make_cost_query(std::uint64_t now_ms) const
{
    return [this, now_ms](double map_x, double map_y) {
        return this->query(map_x, map_y, now_ms);
    };
}

} // 命名空间 diesel::decision

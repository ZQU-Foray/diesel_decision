#pragma once

#include "diesel/decision/types.hpp"

#include <cstdint>
#include <vector>

namespace diesel::decision {

/// 根据 2027 通信协议附录二（79 页）识别红蓝方：7=红哨兵，107=蓝哨兵。
TeamSide team_side_from_robot_id(std::uint8_t robot_id);

/// 将角度归一化至 (-pi, pi]。
double wrap_angle_rad(double yaw);

/// 围绕 12m x 8m 场地中心做 180° 中心对称坐标变换（赛规 §3.2.1 第 21 页）。
NavigationGoal mirror_pose_180(const NavigationGoal &pose,
                               double field_length_m, double field_width_m);

/// 围绕场地中心做 180° 中心对称矩形变换。
RectZone mirror_rect_180(const RectZone &box, double field_length_m,
                         double field_width_m);

/// 将真实地图位姿转为红方标准视角坐标（红方或未知阵营保持不变，蓝方镜像）。
NavigationGoal to_canonical_pose(const NavigationGoal &map_pose, TeamSide side,
                                 double field_length_m, double field_width_m);

/// 将红方标准视角位姿还原为真实地图坐标（与 to_canonical_pose 自反）。
NavigationGoal from_canonical_pose(const NavigationGoal &canonical_pose,
                                   TeamSide side, double field_length_m,
                                   double field_width_m);

/// 单机器人态势估计器：填平 2027 通信协议与决策需求之间的派生状态缺口。
/// 1. 根据 0x0201 / 0x0209 推导复活虚弱状态与 30s 无敌倒计时（§3.3.2.2）；
/// 2. 根据 0x0101 2-bit 激活与控制状态积分估计中央区 0～5 进度（§3.3.4.1）；
/// 3. 根据 0x0206 事件统计近 2s 掉血速率（DPS）与 42mm 高危打击；
/// 4. 识别自身是否位于隧道走廊及是否持有隧道冷却增益。
/// 须由同一线程按单调时钟串行调用；新比赛进入非 Running 阶段自动重置局内记忆。
class StateEstimator {
  public:
    /// 原地更新快照中的派生字段与规范化后的红蓝方信息。
    void update(WorldSnapshot &world, std::uint64_t now_ms,
                const DecisionConfig &config = {});

    /// 显式重置全部历史估计状态（新会话调用）。
    void reset();

    /// 判断当前估计器是否处于复活虚弱锁存态。
    bool weakness_latched() const { return weakness_latched_; }

  private:
    struct HurtRecord {
        std::uint64_t timestamp_ms = 0;
        std::uint16_t damage_hp = 0;
        std::uint8_t armor_id = 0;
    };

    void update_lifecycle(WorldSnapshot &world, std::uint64_t now_ms,
                          const DecisionConfig &config);
    void update_central_progress(WorldSnapshot &world, std::uint64_t now_ms,
                                 const DecisionConfig &config);
    void update_hurt_pressure(WorldSnapshot &world, std::uint64_t now_ms);
    void update_geometry_and_buffs(WorldSnapshot &world, std::uint64_t now_ms,
                                   const DecisionConfig &config);
    void update_target_semantics(WorldSnapshot &world, std::uint64_t now_ms,
                                 const DecisionConfig &config);

    bool has_seen_status_ = false;
    bool seen_dead_ = false;
    bool weakness_latched_ = false;
    std::uint64_t weakness_started_ms_ = 0;

    bool has_zone_time_ = false;
    std::uint64_t last_zone_ms_ = 0;
    double ally_progress_est_ = 0.0;
    double enemy_progress_est_ = 0.0;
    ZoneControl prev_control_ = ZoneControl::Neutral;

    bool has_hurt_seq_ = false;
    std::uint16_t last_hurt_seq_ = 0;
    std::uint64_t last_hurt_stamp_ms_ = 0;
    std::uint8_t last_hurt_armor_id_ = 0;
    std::vector<HurtRecord> hurt_window_;
};

} // 命名空间 diesel::decision

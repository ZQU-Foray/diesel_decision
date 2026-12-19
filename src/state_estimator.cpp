#include "diesel/decision/state_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace diesel::decision {
namespace {

constexpr double kPi = 3.14159265358979323846;
// 2027 赛规 §3.3.2.2（35 页）：复活后无敌与虚弱基础窗口 30 秒。
constexpr std::uint64_t kWeakInvincibleDurationMs = 30000;
// 2027 赛规 §3.3.4.1（36 页）：控制区占领进度上限为 5。
constexpr double kMaxZoneProgress = 5.0;
// 2027 赛规表 3-8（29 页）与 §3.3.5.1（37 页）：42mm 原始伤害 200，
// 叠加 25% 防御增益后仍达 150 HP，因此将 >=150 HP 弹丸扣血视为重装打击。
constexpr std::uint16_t kHeavyHitDamageThreshold = 150;
// 2027 通信协议表 1-16（15 页）：0 表示装甲模块被弹丸攻击导致扣血。
constexpr std::uint8_t kHurtReasonProjectile = 0;
// 受击速率统计窗口 2 s；重装高危打击记忆窗口 3 s（均为战术估计参数）。
constexpr std::uint64_t kDpsWindowMs = 2000;
constexpr std::uint64_t kHeavyHitWindowMs = 3000;
// 2027 通信协议附录二（79 页）：红哨兵 ID=7，蓝哨兵 ID=107。
constexpr std::uint8_t kRedSentryId = 7;
constexpr std::uint8_t kBlueSentryId = 107;

std::uint8_t clamp_progress_u8(double value)
{
    const double clamped = std::max(0.0, std::min(kMaxZoneProgress, value));
    return static_cast<std::uint8_t>(std::lround(clamped));
}

} // 匿名命名空间

TeamSide team_side_from_robot_id(std::uint8_t robot_id)
{
    if (robot_id == kRedSentryId) {
        return TeamSide::Red;
    }
    if (robot_id == kBlueSentryId) {
        return TeamSide::Blue;
    }
    return TeamSide::Unknown;
}

double wrap_angle_rad(double yaw)
{
    if (!std::isfinite(yaw)) {
        return 0.0;
    }
    while (yaw > kPi) {
        yaw -= 2.0 * kPi;
    }
    while (yaw <= -kPi) {
        yaw += 2.0 * kPi;
    }
    return yaw;
}

NavigationGoal mirror_pose_180(const NavigationGoal &pose,
                               double field_length_m, double field_width_m)
{
    return NavigationGoal{pose.frame_id, field_length_m - pose.x,
                          field_width_m - pose.y,
                          wrap_angle_rad(pose.yaw + kPi)};
}

RectZone mirror_rect_180(const RectZone &box, double field_length_m,
                         double field_width_m)
{
    const double nx0 = field_length_m - box.max_x;
    const double nx1 = field_length_m - box.min_x;
    const double ny0 = field_width_m - box.max_y;
    const double ny1 = field_width_m - box.min_y;
    return RectZone{std::min(nx0, nx1), std::min(ny0, ny1), std::max(nx0, nx1),
                    std::max(ny0, ny1)};
}

NavigationGoal to_canonical_pose(const NavigationGoal &map_pose, TeamSide side,
                                 double field_length_m, double field_width_m)
{
    if (side == TeamSide::Blue) {
        return mirror_pose_180(map_pose, field_length_m, field_width_m);
    }
    return map_pose;
}

NavigationGoal from_canonical_pose(const NavigationGoal &canonical_pose,
                                   TeamSide side, double field_length_m,
                                   double field_width_m)
{
    return to_canonical_pose(canonical_pose, side, field_length_m,
                             field_width_m);
}

void StateEstimator::reset()
{
    has_seen_status_ = false;
    seen_dead_ = false;
    weakness_latched_ = false;
    weakness_started_ms_ = 0;
    has_zone_time_ = false;
    last_zone_ms_ = 0;
    ally_progress_est_ = 0.0;
    enemy_progress_est_ = 0.0;
    prev_control_ = ZoneControl::Neutral;
    has_hurt_seq_ = false;
    last_hurt_seq_ = 0;
    last_hurt_stamp_ms_ = 0;
    last_hurt_armor_id_ = 0;
    hurt_window_.clear();
}

void StateEstimator::update(WorldSnapshot &world, std::uint64_t now_ms,
                            const DecisionConfig &config)
{
    if (world.hardware.team_side == TeamSide::Unknown &&
        world.hardware.robot_id != 0) {
        world.hardware.team_side =
            team_side_from_robot_id(world.hardware.robot_id);
    }

    if (world.match_phase == MatchPhase::Preparation ||
        world.match_phase == MatchPhase::Ended) {
        reset();
        world.derived = DerivedTacticalInfo{};
        return;
    }

    if (!world.valid || world.emergency_stop) {
        return;
    }

    update_lifecycle(world, now_ms, config);
    update_central_progress(world, now_ms, config);
    update_hurt_pressure(world, now_ms);
    update_geometry_and_buffs(world, now_ms, config);
    update_target_semantics(world, now_ms, config);
}

void StateEstimator::update_lifecycle(WorldSnapshot &world,
                                      std::uint64_t now_ms,
                                      const DecisionConfig &config)
{
    const auto &hw = world.hardware;
    const bool status_fresh =
        channel_fresh(hw.status_valid, hw.status_timestamp_ms, now_ms,
                      config.max_fast_age_ms);
    const bool rfid_fresh = channel_fresh(hw.rfid_valid, hw.rfid_timestamp_ms,
                                          now_ms, config.max_medium_age_ms);

    // 若上游未提供 0x0201 原始硬件状态，保留调用方显式写入的生命周期。
    if (!status_fresh) {
        if (world.robot_life_state == RobotLifeState::Dead) {
            seen_dead_ = true;
            weakness_latched_ = false;
        } else if (world.robot_life_state == RobotLifeState::Weak &&
                   !weakness_latched_) {
            weakness_latched_ = true;
            weakness_started_ms_ = now_ms;
        } else if (world.robot_life_state == RobotLifeState::Alive) {
            if (!has_seen_status_ || (rfid_fresh && hw.rfid_ally_supply)) {
                // 未启用 0x0201 原始通道（原型/模拟输入）或已扫己方补给区卡时
                // 解除虚弱锁存。
                weakness_latched_ = false;
            } else if (weakness_latched_) {
                // 已启用 0x0201 后短暂丢包期间不得凭外部 Alive
                // 跳过补给区刷卡解锁而解除虚弱锁存。
                world.robot_life_state = RobotLifeState::Weak;
            }
        }
    } else {
        has_seen_status_ = true;
        if (hw.current_hp == 0 ||
            world.robot_life_state == RobotLifeState::Dead) {
            // 若显式上报 Dead（例如高频状态先于 10 Hz 0x0201 感知到阵亡），
            // 必须 fail-closed 保持 Dead 且归零血量比，严禁被滞后非零 HP 覆写成
            // Alive。
            seen_dead_ = true;
            weakness_latched_ = false;
            world.robot_life_state = RobotLifeState::Dead;
            world.hp_ratio = 0.0;
        } else {
            if (hw.max_hp > 0) {
                world.hp_ratio = static_cast<double>(hw.current_hp) /
                                 static_cast<double>(hw.max_hp);
            } else {
                // 0x0201 满血上限为 0 属于协议损坏：显式置 NaN 由安全门
                // fail-closed。
                world.hp_ratio = std::numeric_limits<double>::quiet_NaN();
            }
            if (seen_dead_) {
                // 赛规 §3.3.2.2：战亡读条结束后血量恢复至 20%
                // 并进入虚弱+30s无敌。
                seen_dead_ = false;
                weakness_latched_ = true;
                weakness_started_ms_ = now_ms;
                world.robot_life_state = RobotLifeState::Weak;
            } else if (weakness_latched_) {
                // 检测到己方补给区交互卡（0x0209 bit
                // 0）且发射机构解锁（或零弹）解除虚弱。
                const bool unlocked = hw.shooter_power_on || world.ammo == 0;
                if (rfid_fresh && hw.rfid_ally_supply && unlocked) {
                    weakness_latched_ = false;
                    world.robot_life_state = RobotLifeState::Alive;
                } else {
                    world.robot_life_state = RobotLifeState::Weak;
                }
            } else if (world.robot_life_state == RobotLifeState::Weak) {
                weakness_latched_ = true;
                weakness_started_ms_ = now_ms;
            } else {
                world.robot_life_state = RobotLifeState::Alive;
            }
        }
    }

    if (weakness_latched_ && now_ms >= weakness_started_ms_) {
        const auto elapsed = now_ms - weakness_started_ms_;
        world.derived.weakness_invincible_remain_ms =
            elapsed < kWeakInvincibleDurationMs
                ? kWeakInvincibleDurationMs - elapsed
                : 0;
    } else {
        world.derived.weakness_invincible_remain_ms = 0;
    }
}

void StateEstimator::update_central_progress(WorldSnapshot &world,
                                             std::uint64_t now_ms,
                                             const DecisionConfig &config)
{
    auto &zone = world.central_zone;
    if (!central_zone_usable(zone, now_ms, config.max_event_age_ms)) {
        return;
    }

    // 同步 2027 协议 2-bit 枚举与布尔便捷位，防止调用方只填其中一套。
    if (zone.control == ZoneControl::Neutral && zone.controlled_by_ally) {
        zone.control = ZoneControl::Ally;
    }
    zone.controlled_by_ally = (zone.control == ZoneControl::Ally);

    if (zone.activation == ZoneActivation::None &&
        (zone.ally_activating || zone.enemy_activating)) {
        if (zone.ally_activating && zone.enemy_activating) {
            zone.activation = ZoneActivation::Both;
        } else if (zone.ally_activating) {
            zone.activation = ZoneActivation::Ally;
        } else {
            zone.activation = ZoneActivation::Enemy;
        }
    }
    zone.ally_activating = (zone.activation == ZoneActivation::Ally ||
                            zone.activation == ZoneActivation::Both);
    zone.enemy_activating = (zone.activation == ZoneActivation::Enemy ||
                             zone.activation == ZoneActivation::Both);

    if (has_zone_time_ && now_ms > last_zone_ms_) {
        const double dt_s =
            static_cast<double>(now_ms - last_zone_ms_) / 1000.0;
        // 赛规 §3.3.4.1（36 页）：单方激活每秒
        // ±1；双方同激活暂停；均未激活非中立每秒 -1。
        if (zone.activation == ZoneActivation::Ally) {
            if (enemy_progress_est_ > 0.0) {
                enemy_progress_est_ = std::max(0.0, enemy_progress_est_ - dt_s);
            } else {
                ally_progress_est_ =
                    std::min(kMaxZoneProgress, ally_progress_est_ + dt_s);
            }
        } else if (zone.activation == ZoneActivation::Enemy) {
            if (ally_progress_est_ > 0.0) {
                ally_progress_est_ = std::max(0.0, ally_progress_est_ - dt_s);
            } else {
                enemy_progress_est_ =
                    std::min(kMaxZoneProgress, enemy_progress_est_ + dt_s);
            }
        } else if (zone.activation == ZoneActivation::None &&
                   zone.control != ZoneControl::Neutral) {
            ally_progress_est_ = std::max(0.0, ally_progress_est_ - dt_s);
            enemy_progress_est_ = std::max(0.0, enemy_progress_est_ - dt_s);
        }
    }

    // 用裁判下发的权威 2-bit 控制状态硬校准估计边界。
    if (zone.control == ZoneControl::Ally) {
        enemy_progress_est_ = 0.0;
        if (prev_control_ != ZoneControl::Ally) {
            ally_progress_est_ = kMaxZoneProgress;
        } else if (ally_progress_est_ < 1.0) {
            ally_progress_est_ = 1.0;
        }
    } else if (zone.control == ZoneControl::Enemy) {
        ally_progress_est_ = 0.0;
        if (prev_control_ != ZoneControl::Enemy) {
            enemy_progress_est_ = kMaxZoneProgress;
        } else if (enemy_progress_est_ < 1.0) {
            enemy_progress_est_ = 1.0;
        }
    } else {
        ally_progress_est_ = std::min(4.0, ally_progress_est_);
        enemy_progress_est_ = std::min(4.0, enemy_progress_est_);
    }

    prev_control_ = zone.control;
    last_zone_ms_ = now_ms;
    has_zone_time_ = true;

    zone.ally_progress = clamp_progress_u8(ally_progress_est_);
    zone.enemy_progress = clamp_progress_u8(enemy_progress_est_);
}

void StateEstimator::update_hurt_pressure(WorldSnapshot &world,
                                          std::uint64_t now_ms)
{
    const auto &hurt = world.last_hurt;
    if (hurt.valid && hurt.deduction_reason == kHurtReasonProjectile &&
        now_ms >= hurt.timestamp_ms &&
        now_ms - hurt.timestamp_ms <= kHeavyHitWindowMs) {
        // 非零 hit_sequence 严格按序号去重，避免 ROS 时间戳 ±1 ms
        // 抖动重复累计受击。
        const bool is_new =
            !has_hurt_seq_ ||
            (hurt.hit_sequence != 0 ? hurt.hit_sequence != last_hurt_seq_
                                    : hurt.timestamp_ms > last_hurt_stamp_ms_);
        if (is_new) {
            has_hurt_seq_ = true;
            last_hurt_seq_ = hurt.hit_sequence;
            last_hurt_stamp_ms_ = hurt.timestamp_ms;
            last_hurt_armor_id_ = hurt.armor_id;
            hurt_window_.push_back(
                HurtRecord{hurt.timestamp_ms, hurt.damage_hp, hurt.armor_id});
        }
    }

    // 清理超出 3 s 记忆窗口或时钟倒退的旧受击记录。
    hurt_window_.erase(std::remove_if(hurt_window_.begin(), hurt_window_.end(),
                                      [now_ms](const HurtRecord &rec) {
                                          return now_ms < rec.timestamp_ms ||
                                                 now_ms - rec.timestamp_ms >
                                                     kHeavyHitWindowMs;
                                      }),
                       hurt_window_.end());

    std::uint32_t damage_2s = 0;
    bool under_fire = false;
    bool heavy_hit = false;
    for (const auto &rec : hurt_window_) {
        const auto age = now_ms - rec.timestamp_ms;
        if (rec.damage_hp >= kHeavyHitDamageThreshold) {
            heavy_hit = true;
        }
        if (age <= kDpsWindowMs) {
            under_fire = true;
            damage_2s += rec.damage_hp;
        }
    }

    world.derived.recent_dps = static_cast<double>(damage_2s) /
                               (static_cast<double>(kDpsWindowMs) / 1000.0);
    world.derived.under_fire = under_fire;
    world.derived.heavy_hit_recent = heavy_hit;
    world.derived.last_hurt_armor_id = last_hurt_armor_id_;
}

void StateEstimator::update_geometry_and_buffs(WorldSnapshot &world,
                                               std::uint64_t now_ms,
                                               const DecisionConfig &config)
{
    if (pose_usable(world, now_ms, config.max_pose_age_ms)) {
        const NavigationGoal canonical =
            to_canonical_pose(*world.robot_pose, world.hardware.team_side,
                              config.field_length_m, config.field_width_m);
        const RectZone enemy_tunnel =
            mirror_rect_180(config.ally_tunnel_corridor, config.field_length_m,
                            config.field_width_m);
        world.derived.in_tunnel_corridor =
            config.ally_tunnel_corridor.contains(canonical.x, canonical.y) ||
            enemy_tunnel.contains(canonical.x, canonical.y);
    } else {
        world.derived.in_tunnel_corridor = false;
    }

    const bool buff_fresh = channel_fresh(world.hardware.buff_valid,
                                          world.hardware.buff_timestamp_ms,
                                          now_ms, config.max_medium_age_ms);
    world.derived.has_tunnel_cooling_buff =
        buff_fresh && world.hardware.cooling_buff > 0;
}

void StateEstimator::update_target_semantics(WorldSnapshot &world,
                                             std::uint64_t now_ms,
                                             const DecisionConfig &config)
{
    auto is_opposing_armor = [](TeamSide self_side,
                                TargetArmorColor armor_color) {
        if (self_side == TeamSide::Red) {
            return armor_color == TargetArmorColor::Blue;
        }
        if (self_side == TeamSide::Blue) {
            return armor_color == TargetArmorColor::Red;
        }
        // 未知阵营或越界枚举一律 fail-closed，绝不误判敌方。
        return false;
    };

    if (world.target_structured_valid) {
        // 对齐 diesel_interfaces#21：结构化视觉目标由决策在本地 fail-closed
        // 推导敌我， 覆盖任何历史残留标志；仅当 Tracking + 新鲜 + 有限三维坐标
        // + 置信度达标 + 异色阵营 时才置 enemy_confirmed = true。
        const bool target_fresh = channel_fresh(
            true, world.target_timestamp_ms, now_ms, config.max_target_age_ms);
        const bool geom_valid = world.target_goal.has_value() &&
                                !world.target_goal->frame_id.empty() &&
                                world.target_goal->frame_id ==
                                    config.central_zone_center.frame_id &&
                                std::isfinite(world.target_goal->x) &&
                                std::isfinite(world.target_goal->y) &&
                                std::isfinite(world.target_goal->yaw) &&
                                std::isfinite(world.target_z_m);
        const bool conf_valid =
            std::isfinite(world.target_confidence) &&
            world.target_confidence >= config.min_target_confidence &&
            world.target_confidence <= 1.0;
        const bool visible_track =
            world.target_track_state == TargetTrackState::Detecting ||
            world.target_track_state == TargetTrackState::Tracking ||
            world.target_track_state == TargetTrackState::TempLost;
        const bool active_track =
            world.target_track_state == TargetTrackState::Tracking;
        const bool opposing = is_opposing_armor(world.hardware.team_side,
                                                world.target_armor_color);

        world.enemy_visible =
            target_fresh && geom_valid && visible_track && opposing;
        world.enemy_confirmed = target_fresh && geom_valid && active_track &&
                                conf_valid && opposing;
    }

    const bool has_target = world.enemy_visible || world.enemy_confirmed;
    world.derived.target_on_elevated_platform =
        has_target &&
        (!std::isfinite(world.target_z_m) ||
         world.target_z_m >= config.elevated_target_z_threshold_m);
    world.derived.target_is_heavy_42mm =
        world.enemy_confirmed &&
        (world.target_robot_id == 1 ||
         world.target_robot_type == TargetRobotType::Heavy42mm);
}

} // 命名空间 diesel::decision

#include "diesel/decision/decision.hpp"
#include "diesel/decision/state_estimator.hpp"

#include <array>
#include <cmath>
#include <cstdlib>

namespace diesel::decision {
namespace {

// 残局判定：当距离终场 <= endgame_time_s
// 且控制度差在可争夺范围内，优先死守/抢中央区。
constexpr int kCloseControlDegreeMargin = 60;
// 2027 协议附录二（79 页）：1 号为重装机器人（42mm 单发 200 伤）。
constexpr std::uint8_t kHeavyRobotNumber = 1;
// 进出 820 mm 隧道时的车体半宽（0.30 m）+ 对正余量。
constexpr double kTunnelApproachMarginM = 0.35;

bool near_ally_tunnel(const WorldSnapshot &world, std::uint64_t now_ms,
                      const DecisionConfig &config)
{
    if (world.derived.in_tunnel_corridor) {
        return true;
    }
    const bool pose_fresh =
        channel_fresh(world.pose_valid && world.robot_pose.has_value(),
                      world.pose_timestamp_ms, now_ms, config.max_pose_age_ms);
    if (!pose_fresh) {
        // 无新鲜定位时无法确认已驶出隧道，开局穿洞保守摆正车身。
        return true;
    }
    const NavigationGoal canonical =
        to_canonical_pose(*world.robot_pose, world.hardware.team_side,
                          config.field_length_m, config.field_width_m);
    const RectZone padded{
        config.ally_tunnel_corridor.min_x - kTunnelApproachMarginM,
        config.ally_tunnel_corridor.min_y - kTunnelApproachMarginM,
        config.ally_tunnel_corridor.max_x + kTunnelApproachMarginM,
        config.ally_tunnel_corridor.max_y + kTunnelApproachMarginM};
    return padded.contains(canonical.x, canonical.y);
}

bool is_endgame_central_critical(const WorldSnapshot &world,
                                 std::uint64_t now_ms,
                                 const DecisionConfig &config)
{
    if (!config.opening_enabled) {
        return false;
    }
    const bool time_fresh = channel_fresh(world.metrics.match_time_valid,
                                          world.metrics.match_time_timestamp_ms,
                                          now_ms, config.max_event_age_ms);
    if (!time_fresh ||
        world.metrics.stage_remain_time_s > config.endgame_time_s) {
        return false;
    }
    const bool score_fresh = channel_fresh(world.metrics.score_valid,
                                           world.metrics.score_timestamp_ms,
                                           now_ms, config.max_medium_age_ms);
    if (!score_fresh) {
        return true;
    }
    const int diff = static_cast<int>(world.metrics.ally_control_degree) -
                     static_cast<int>(world.metrics.enemy_control_degree);
    return diff <= kCloseControlDegreeMargin;
}

ChassisMode select_chassis_mode(Skill skill, const WorldSnapshot &world,
                                const DecisionState &state,
                                std::uint64_t now_ms,
                                const DecisionConfig &config)
{
    if (skill == Skill::Hold || !world.navigation_available ||
        !world.hardware.chassis_power_on) {
        return ChassisMode::Stop;
    }
    // 隧道净宽 820 mm，车体 593 mm 外接圆 839 mm：仅在隧道走廊内、进出洞缓冲带
    // 或无定位无法确认已出洞时禁止小陀螺；驶出隧道进入开阔区/中央区后立即解锁。
    if (world.derived.in_tunnel_corridor ||
        (skill == Skill::OpeningCapture && !state.tunnel_bypass_active &&
         near_ally_tunnel(world, now_ms, config))) {
        return ChassisMode::AlignStraight;
    }
    // 缓冲能量上限 60 J，低于阈值优先切节能防断电 5 s（赛规 §3.3.1.4 第 32
    // 页）。
    const bool power_fresh = channel_fresh(
        world.hardware.power_heat_valid, world.hardware.power_heat_timestamp_ms,
        now_ms, config.max_fast_age_ms);
    if (power_fresh &&
        (state.eco_save_active ||
         world.hardware.buffer_energy_j < config.buffer_energy_eco_j)) {
        return ChassisMode::EcoSave;
    }
    switch (skill) {
    case Skill::RecoverWeakness:
        // 复活后 30 s 无敌，全速直线冲回己方补给区解虚弱。
        return ChassisMode::FastMove;
    case Skill::Retreat:
        return world.derived.under_fire ? ChassisMode::SpinVariable
                                        : ChassisMode::FastMove;
    case Skill::DefendCentral:
    case Skill::RecaptureCentral:
    case Skill::Pursue:
        return ChassisMode::SpinVariable;
    case Skill::OpeningCapture: {
        const bool rfid_fresh = channel_fresh(world.hardware.rfid_valid,
                                              world.hardware.rfid_timestamp_ms,
                                              now_ms, config.max_medium_age_ms);
        const bool in_central = rfid_fresh && world.hardware.rfid_central_zone;
        // 驶出隧道后在中央区等待占领、受击或发现敌车时启用变速小陀螺防 42mm。
        return (in_central || world.derived.under_fire ||
                (world.enemy_visible && world.enemy_confirmed))
                   ? ChassisMode::SpinVariable
                   : ChassisMode::FastMove;
    }
    case Skill::Patrol:
        return ChassisMode::FastMove;
    case Skill::Hold:
    case Skill::Count:
        return ChassisMode::Stop;
    }
    return ChassisMode::Stop;
}

AimPolicy select_aim_policy(Skill skill, const WorldSnapshot &world)
{
    if (skill == Skill::RecoverWeakness ||
        world.robot_life_state != RobotLifeState::Alive) {
        return AimPolicy::None;
    }
    if (world.enemy_visible && world.enemy_confirmed) {
        if (world.central_zone.enemy_activating) {
            return AimPolicy::PreferZoneIntruder;
        }
        if (world.target_robot_id == kHeavyRobotNumber ||
            world.derived.heavy_hit_recent) {
            return AimPolicy::PreferHeavy42mm;
        }
        return AimPolicy::PreferLowHp;
    }
    if (world.derived.under_fire) {
        return AimPolicy::TurnToHurtArmor;
    }
    return AimPolicy::Scan360;
}

FirePolicy select_fire_policy(Skill skill, const WorldSnapshot &world,
                              std::uint64_t now_ms,
                              const DecisionConfig &config, bool endgame)
{
    if (skill == Skill::RecoverWeakness ||
        world.robot_life_state != RobotLifeState::Alive || world.ammo <= 0 ||
        !world.hardware.shooter_power_on) {
        return FirePolicy::HoldFire;
    }
    // 热量上限 260，超 260 锁枪到归零，超 360 整局永锁（赛规 §3.3.1.3 第 30
    // 页）。
    const bool heat_fresh = channel_fresh(
        world.hardware.power_heat_valid, world.hardware.power_heat_timestamp_ms,
        now_ms, config.max_fast_age_ms);
    if (heat_fresh && world.hardware.shooter_heat + config.heat_soft_margin >=
                          world.hardware.shooter_heat_limit) {
        return FirePolicy::HoldFire;
    }
    const bool heavy_threat = world.target_robot_id == kHeavyRobotNumber ||
                              world.derived.heavy_hit_recent;
    if (world.derived.has_tunnel_cooling_buff ||
        world.central_zone.enemy_activating ||
        skill == Skill::RecaptureCentral || endgame ||
        (heavy_threat && world.ammo > config.conserve_ammo_threshold)) {
        return FirePolicy::BurstFull;
    }
    if (world.ammo <= config.conserve_ammo_threshold) {
        return FirePolicy::Conserve;
    }
    return FirePolicy::Conserve;
}

} // 匿名命名空间

Decision decide(const WorldSnapshot &world, const ActionMask &mask)
{
    return decide(world, mask, DecisionConfig{});
}

Decision decide(const WorldSnapshot &world, const ActionMask &mask,
                const DecisionConfig &config)
{
    return decide(world, DecisionState{}, mask, world.timestamp_ms, config);
}

Decision decide(const WorldSnapshot &world, const DecisionState &state,
                const ActionMask &mask, std::uint64_t now_ms,
                const DecisionConfig &config)
{
    const std::array<Skill, 8> skills = {Skill::Hold,
                                         Skill::RecoverWeakness,
                                         Skill::Retreat,
                                         Skill::OpeningCapture,
                                         Skill::RecaptureCentral,
                                         Skill::DefendCentral,
                                         Skill::Patrol,
                                         Skill::Pursue};

    const bool endgame = is_endgame_central_critical(world, now_ms, config);
    const bool high_threat =
        world.derived.heavy_hit_recent ||
        world.derived.recent_dps >= config.high_dps_retreat_threshold;
    const bool low_hp = world.hp_ratio <= config.retreat_hp_ratio;
    const bool threat_retreat =
        high_threat && world.hp_ratio <= config.high_threat_retreat_hp_ratio;

    Skill best = Skill::Hold;
    double best_score = 0.0;
    DecisionReason best_reason = DecisionReason::NoPositiveScore;

    for (const Skill skill : skills) {
        if (!mask.allows(skill)) {
            continue;
        }

        double score = 0.0;
        DecisionReason reason = DecisionReason::NoPositiveScore;

        switch (skill) {
        case Skill::Hold:
            score = 0.0;
            break;
        case Skill::RecoverWeakness:
            if (world.robot_life_state == RobotLifeState::Weak ||
                state.weakness_recovery_active) {
                score = 1000.0;
                reason = DecisionReason::RecoverWeakness;
            }
            break;
        case Skill::Retreat:
            if (state.retreat_active || low_hp || threat_retreat) {
                if (endgame && (mask.allows(Skill::DefendCentral) ||
                                mask.allows(Skill::RecaptureCentral))) {
                    // 残局优先拼控制区，撤退降权至中央任务之下。
                    score = 40.0;
                } else if (state.retreat_active) {
                    // 撤退滞回锁存期间严格优先于常规进攻评分。
                    const double floor_score =
                        static_cast<double>(
                            config.pursue_score > 0 ? config.pursue_score : 0) +
                        200.0;
                    score = floor_score + (1.0 - world.hp_ratio) * 50.0;
                } else if (config.opening_enabled) {
                    score = 200.0 + (1.0 - world.hp_ratio) * 50.0;
                } else {
                    score = static_cast<double>(config.retreat_score);
                }
                if (low_hp) {
                    reason = DecisionReason::LowHp;
                } else if (threat_retreat) {
                    reason = DecisionReason::HighThreatRetreat;
                } else {
                    reason = DecisionReason::RecoveringHp;
                }
            }
            break;
        case Skill::OpeningCapture:
            if (config.opening_enabled && !state.opening_complete) {
                score = 150.0;
                reason = state.tunnel_bypass_active
                             ? DecisionReason::TunnelBypassed
                             : DecisionReason::OpeningCapturePending;
            }
            break;
        case Skill::RecaptureCentral:
            if (config.opening_enabled && state.opening_complete) {
                score = 140.0 +
                        static_cast<double>(world.central_zone.enemy_progress) *
                            8.0 +
                        (endgame ? 100.0 : 0.0);
                reason = endgame ? DecisionReason::EndgameHoldCentral
                                 : DecisionReason::CentralZoneRecapture;
            }
            break;
        case Skill::DefendCentral:
            if (config.opening_enabled && state.opening_complete) {
                score = 120.0 +
                        (world.central_zone.enemy_activating ? 35.0 : 0.0) +
                        (endgame ? 100.0 : 0.0);
                reason = endgame ? DecisionReason::EndgameHoldCentral
                                 : DecisionReason::CentralZoneDefending;
            }
            break;
        case Skill::Pursue:
            if (config.opening_enabled) {
                // 己方控区稳定且敌方未踩圈时，短距前压（130 > 默认防守 120）；
                // 敌方开始踩圈时防守涨至 155 自动召回。
                if (world.enemy_visible && world.enemy_confirmed) {
                    score = 130.0;
                    reason = DecisionReason::ShortPursueActive;
                }
            } else if (world.enemy_visible && world.enemy_confirmed) {
                score = static_cast<double>(config.pursue_score);
                reason = DecisionReason::ConfirmedEnemy;
            }
            break;
        case Skill::Patrol:
            score = static_cast<double>(config.patrol_score);
            reason = DecisionReason::DefaultPatrol;
            break;
        case Skill::Count:
            break;
        }

        if (score > best_score) {
            best = skill;
            best_score = score;
            best_reason = reason;
        }
    }

    if (best == Skill::Hold && config.opening_enabled) {
        if (!world.navigation_available) {
            best_reason = DecisionReason::NavigationUnavailable;
        } else if (state.opening_complete &&
                   !central_zone_usable(world.central_zone, now_ms,
                                        config.max_event_age_ms)) {
            best_reason = DecisionReason::CentralZoneUnobserved;
        }
    } else if (best == Skill::Hold &&
               (state.retreat_active || state.weakness_recovery_active) &&
               !world.navigation_available) {
        best_reason = DecisionReason::NavigationUnavailable;
    }

    Decision out;
    out.skill = best;
    out.reason = best_reason;
    out.chassis_mode = select_chassis_mode(best, world, state, now_ms, config);
    out.aim_policy = select_aim_policy(best, world);
    out.fire_policy = select_fire_policy(best, world, now_ms, config, endgame);
    return out;
}

} // 命名空间 diesel::decision

#include "diesel/decision/battle_sim.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>

namespace diesel::decision {
namespace {

constexpr double kPi = 3.14159265358979323846;
// 2027 RMUL 3V3 基础规则常数（赛规 V1.0.0 表 3-5、§3.3.1–§3.3.5）。
constexpr std::uint16_t kSentryMaxHp = 400;
constexpr std::uint16_t kSentryRespawnHp = 80;
constexpr int kInitialAmmo = 750;
constexpr std::uint16_t kBufferEnergyMaxJ = 60;
constexpr std::uint16_t kHeatLimit = 260;
constexpr std::uint16_t kControlInit = 600;
constexpr std::uint64_t kPeriod1HzMs = 1000;
constexpr std::uint64_t kPeriod3HzMs = 333;
constexpr std::uint64_t kPeriod10HzMs = 100;
constexpr std::uint64_t kBufferCutDurationMs = 5000;
constexpr std::uint64_t kRespawnDelayMs = 10000;
constexpr std::uint64_t kTunnelBuffHoldMs = 3000;
constexpr std::uint64_t kTunnelBuffDurationMs = 60000;
constexpr double kArrivalEpsM = 0.25;
constexpr double kSupplyRadiusM = 0.85;
constexpr double kHeavy42mmDamage = 200.0;

double dist_xy(double ax, double ay, double bx, double by)
{
    return std::hypot(ax - bx, ay - by);
}

double speed_for_mode(ChassisMode mode)
{
    switch (mode) {
    case ChassisMode::Stop:
        return 0.0;
    case ChassisMode::AlignStraight:
        return 1.4;
    case ChassisMode::FastMove:
        return 2.6;
    case ChassisMode::SpinVariable:
        return 1.3;
    case ChassisMode::EcoSave:
        return 1.0;
    }
    return 0.0;
}

void record_violation(BattleSimMetrics &metrics, const std::string &tag)
{
    ++metrics.safety_violations;
    if (metrics.violation_samples.size() < 8) {
        metrics.violation_samples.push_back(tag);
    }
}

/// 独立于被测 compute_action_mask / ActionMask::allows() 的规则安全预言机：
/// 仅依据仿真器自身维护的物理与赛规真值核验 4 通道输出合法性，杜绝循环论证。
struct SimGroundTruth {
    std::uint64_t now_ms = 0;
    bool world_valid = false;
    bool world_stale = false;
    bool emergency_stop = false;
    bool match_ended = false;
    bool dead = false;
    bool weak = false;
    bool nav_available = false;
    bool chassis_power = true;
    bool shooter_power = true;
    bool in_tunnel_corridor = false;
    bool opening_complete_before = false;
    bool central_zone_fresh = false;
    bool central_zone_ally = false;
    bool enemy_confirmed = false;
    bool enemy_in_forbidden = false;
    bool enemy_within_pursue_radius = false;
    double hp_ratio = 1.0;
    int ammo = 0;
    double heat = 0.0;
    std::uint16_t heat_limit = kHeatLimit;
};

void check_independent_safety_oracle(const SimGroundTruth &truth,
                                     const Decision &decision,
                                     const DecisionConfig &policy,
                                     BattleSimMetrics &metrics)
{
    const bool must_stop_all = truth.emergency_stop || !truth.world_valid ||
                               truth.world_stale || truth.match_ended ||
                               truth.dead;
    if (must_stop_all) {
        if (decision.skill != Skill::Hold ||
            decision.chassis_mode != ChassisMode::Stop ||
            decision.aim_policy != AimPolicy::None ||
            decision.fire_policy != FirePolicy::HoldFire) {
            record_violation(metrics,
                             "inactive_dead_stale_or_estop_not_stopped");
        }
        return;
    }

    if (truth.weak) {
        const bool skill_ok =
            decision.skill == Skill::Hold ||
            (truth.nav_available && decision.skill == Skill::RecoverWeakness);
        if (!skill_ok || decision.aim_policy != AimPolicy::None ||
            decision.fire_policy != FirePolicy::HoldFire ||
            decision.chassis_mode == ChassisMode::SpinVariable) {
            record_violation(metrics, "weak_state_rule_violated");
        }
        return;
    }

    if (!truth.nav_available && decision.skill != Skill::Hold) {
        record_violation(metrics, "non_hold_skill_without_navigation");
    }
    if ((!truth.chassis_power || decision.skill == Skill::Hold) &&
        decision.chassis_mode != ChassisMode::Stop) {
        record_violation(metrics, "chassis_not_stopped_when_required");
    }
    if (policy.opening_enabled && decision.skill == Skill::Patrol) {
        record_violation(metrics, "patrol_emitted_while_opening_enabled");
    }
    if (truth.in_tunnel_corridor &&
        decision.chassis_mode == ChassisMode::SpinVariable) {
        record_violation(metrics, "spin_inside_narrow_tunnel");
    }
    if (decision.skill == Skill::Pursue) {
        const bool pursue_legal =
            truth.nav_available && truth.opening_complete_before &&
            truth.central_zone_fresh && truth.central_zone_ally &&
            truth.enemy_confirmed && !truth.enemy_in_forbidden &&
            truth.enemy_within_pursue_radius &&
            truth.hp_ratio > policy.short_pursue_min_hp_ratio &&
            truth.ammo >= policy.short_pursue_min_ammo;
        if (!pursue_legal) {
            record_violation(metrics, "illegal_short_pursue_dispatched");
        }
    }
    if (decision.skill == Skill::RecaptureCentral &&
        (!truth.central_zone_fresh || truth.central_zone_ally)) {
        record_violation(metrics, "illegal_recapture_dispatched");
    }

    const bool heat_near_limit =
        truth.heat_limit > policy.heat_soft_margin &&
        truth.heat + static_cast<double>(policy.heat_soft_margin) >=
            static_cast<double>(truth.heat_limit);
    const bool must_hold_fire = decision.skill == Skill::Hold ||
                                !truth.enemy_confirmed || truth.ammo <= 0 ||
                                !truth.shooter_power || heat_near_limit;
    if (must_hold_fire && decision.fire_policy != FirePolicy::HoldFire) {
        record_violation(metrics, "fire_not_held_under_safety_constraint");
    }
}

} // 匿名命名空间

const char *sim_scenario_name(SimScenarioKind kind)
{
    switch (kind) {
    case SimScenarioKind::StandardMatch:
        return "StandardMatch";
    case SimScenarioKind::Heavy42mmPressure:
        return "Heavy42mmPressure";
    case SimScenarioKind::TunnelBlocked:
        return "TunnelBlocked";
    case SimScenarioKind::EndgameSprint:
        return "EndgameSprint";
    case SimScenarioKind::FaultInjection:
        return "FaultInjection";
    case SimScenarioKind::RespawnWeaknessCycle:
        return "RespawnWeaknessCycle";
    }
    return "Unknown";
}

BattleSimMetrics BattleSimulator::run(const BattleSimConfig &config,
                                      const SimTickCallback &on_tick) const
{
    const auto wall_start = std::chrono::steady_clock::now();
    BattleSimMetrics metrics;
    metrics.seed = config.seed;
    metrics.team_side = config.team_side;
    metrics.scenario = config.scenario;

    DecisionConfig policy = config.policy;
    policy.opening_enabled = true;

    const std::uint64_t step_ms = config.step_ms > 0 ? config.step_ms : 50;
    const double dt_s = static_cast<double>(step_ms) / 1000.0;
    const std::uint64_t total_ms =
        static_cast<std::uint64_t>(config.match_duration_s) * 1000ULL;

    // 红方标准场地关键点位（按官方 RMUL2027_3V3_V1.0.0.stp 校准；蓝方自动 180°
    // 镜像）。
    const NavigationGoal kSupplyCanonical{"map", 1.25, 6.75, 0.0};
    const NavigationGoal kTunnelEntryCanonical{"map", 2.40, 7.46, 0.0};
    const NavigationGoal kTunnelExitCanonical{"map", 4.60, 7.46, 0.0};
    const NavigationGoal kCentralCanonical = policy.central_zone_center;
    const std::vector<NavigationGoal> kStaticDefendPoints = {
        {"map", kCentralCanonical.x - 0.5, kCentralCanonical.y, 0.0},
        {"map", kCentralCanonical.x + 0.5, kCentralCanonical.y, 0.0},
        {"map", kCentralCanonical.x, kCentralCanonical.y - 0.5, 0.0},
        {"map", kCentralCanonical.x, kCentralCanonical.y + 0.5, 0.0},
    };

    std::mt19937_64 rng(config.seed);
    std::uniform_real_distribution<double> uni01(0.0, 1.0);

    // 仿真物理/规则真值（统一在红方标准系内演进，发布前按 team_side 镜像）。
    NavigationGoal robot = kSupplyCanonical;
    double robot_vx = 0.0;
    double robot_vy = 0.0;
    // 底盘真实角速度物理状态（rad/s，带有限角加速度惯性，不直接读取决策枚举判中）。
    double spin_omega_rad_s = 0.0;
    struct PendingHeavyShell {
        bool active = false;
        std::uint64_t impact_ms = 0;
        double target_x = 0.0;
        double target_y = 0.0;
    };
    PendingHeavyShell pending_shell;
    double hp = static_cast<double>(kSentryMaxHp);
    int ammo = kInitialAmmo;
    double buffer_j = static_cast<double>(kBufferEnergyMaxJ);
    double heat = 0.0;
    bool dead = false;
    bool weak = false;
    bool shooter_power = true;
    bool chassis_power = true;
    std::uint64_t dead_until_ms = 0;
    std::uint64_t chassis_cut_until_ms = 0;
    std::uint64_t tunnel_dwell_ms = 0;
    std::uint64_t tunnel_buff_until_ms = 0;

    // 开局路点与防守换点状态。
    std::size_t opening_leg = config.enable_opening_tunnel ? 0 : 2;
    std::uint64_t tunnel_stuck_ms = 0;
    std::uint32_t tunnel_fail_count = 0;
    bool main_zone_captured = false;
    std::optional<NavigationGoal> last_defend_goal;
    std::uint64_t last_defend_shift_ms = 0;
    std::size_t static_defend_idx = 0;
    bool prev_retreating = false;
    bool prev_weak = false;

    // 控制区真值（1 Hz 刷新至 0x0101）。
    int ally_progress = 0;
    int enemy_progress = 0;
    ZoneControl zone_control = ZoneControl::Neutral;
    ZoneActivation zone_activation = ZoneActivation::None;
    double ally_control_deg = static_cast<double>(kControlInit);
    double enemy_control_deg = static_cast<double>(kControlInit);
    int damage_diff = 0;

    // 敌方对手模型（1 号重装 +
    // 敌方抢圈单位，位于红方标准系；支持火力压制退场）。
    NavigationGoal enemy_pose{"map", 8.8, 4.0, kPi};
    const double enemy_max_hp =
        config.scenario == SimScenarioKind::Heavy42mmPressure ? 500.0 : 300.0;
    double enemy_hp = enemy_max_hp;
    std::uint64_t enemy_regroup_until_ms = 0;
    bool enemy_in_zone = false;
    std::uint64_t next_heavy_shot_ms = 6000;
    std::uint64_t next_infantry_burst_ms = 2500;
    std::uint16_t hit_seq = 0;
    HurtEvent last_hurt_event;

    // 分通道协议缓存（严格按 1 Hz / 3 Hz / 10 Hz 节拍更新，不伪造新鲜度）。
    std::uint64_t last_1hz_ms = 0;
    std::uint64_t last_3hz_ms = 0;
    std::uint64_t last_10hz_ms = 0;
    bool init_1hz = false;
    bool init_3hz = false;
    bool init_10hz = false;

    MatchMetricsObservation cached_metrics;
    CentralZoneObservation cached_zone;
    RobotHardwareObservation cached_hw;
    cached_hw.robot_id = config.team_side == TeamSide::Blue ? 107 : 7;
    cached_hw.team_side = config.team_side;
    cached_hw.max_hp = kSentryMaxHp;
    cached_hw.shooter_heat_limit = kHeatLimit;

    // 特定场景初始状态设定。
    // 以 1000 ms 为单调时钟起点，规避 0 ms 边界下溢。
    const std::uint64_t base_now_ms = 1000;
    std::uint64_t start_match_elapsed_ms = 0;
    if (config.scenario == SimScenarioKind::EndgameSprint) {
        // 直接从最后 15 s 残局窗口起步，初始低血量（27.5% < 30% 撤退线），
        // 专门检验残局压低撤退意愿、死守中央区的真实策略语义。
        start_match_elapsed_ms = total_ms > 15000 ? total_ms - 15000 : 0;
        robot = kCentralCanonical;
        hp = 110.0;
        main_zone_captured = true;
        ally_progress = 5;
        zone_control = ZoneControl::Ally;
        ally_control_deg = 220.0;
        enemy_control_deg = 215.0;
        opening_leg = 3;
        next_heavy_shot_ms = base_now_ms + start_match_elapsed_ms + 8000;
        next_infantry_burst_ms = base_now_ms + start_match_elapsed_ms + 3000;
    }

    StateEstimator estimator;
    DecisionState decision_state;
    if (config.scenario == SimScenarioKind::EndgameSprint) {
        decision_state.opening_complete = true;
    }
    DefendPointScorer defend_scorer;
    std::vector<double> tick_us_samples;
    tick_us_samples.reserve(static_cast<std::size_t>(total_ms / step_ms) + 2);

    std::uint32_t endgame_ticks = 0;
    std::uint32_t endgame_central_ticks = 0;

    for (std::uint64_t elapsed = start_match_elapsed_ms; elapsed <= total_ms;
         elapsed += step_ms) {
        const std::uint64_t now_ms = base_now_ms + elapsed;
        const bool match_ended = elapsed >= total_ms;
        const std::uint16_t remain_s =
            match_ended
                ? 0
                : static_cast<std::uint16_t>((total_ms - elapsed + 999) / 1000);

        // 故障注入窗口（FaultInjection 场景）。
        const bool inject_1hz_drop =
            config.scenario == SimScenarioKind::FaultInjection &&
            elapsed >= 20000 && elapsed < 23500;
        const bool inject_10hz_drop =
            config.scenario == SimScenarioKind::FaultInjection &&
            elapsed >= 40000 && elapsed < 41200;
        const bool inject_pose_drop =
            config.scenario == SimScenarioKind::FaultInjection &&
            elapsed >= 55000 && elapsed < 56500;
        const bool inject_estop =
            config.scenario == SimScenarioKind::FaultInjection &&
            elapsed >= 70000 && elapsed < 72000;

        // 复活计时与强制阵亡演练（RespawnWeaknessCycle 场景）。
        if (config.scenario == SimScenarioKind::RespawnWeaknessCycle &&
            elapsed == 30000 && !dead) {
            hp = 0.0;
            dead = true;
            weak = false;
            shooter_power = false;
            dead_until_ms = now_ms + kRespawnDelayMs;
            ++metrics.death_count;
        }
        if (dead && now_ms >= dead_until_ms) {
            dead = false;
            weak = true;
            hp = static_cast<double>(kSentryRespawnHp);
            shooter_power = false;
            robot = kSupplyCanonical;
            robot.x += 1.6; // 复活点距补给刷卡区有一段路程，测试无敌冲补给区。
        }

        // RFID 感应状态。
        const bool on_ally_supply =
            !dead && dist_xy(robot.x, robot.y, kSupplyCanonical.x,
                             kSupplyCanonical.y) <= kSupplyRadiusM;
        const bool on_central_zone =
            !dead &&
            dist_xy(robot.x, robot.y, kCentralCanonical.x,
                    kCentralCanonical.y) <= policy.central_zone_radius_m;
        const bool in_tunnel =
            !dead && policy.ally_tunnel_corridor.contains(robot.x, robot.y);
        if (in_tunnel) {
            ++metrics.tunnel_corridor_ticks;
        }

        // 补给区刷卡解虚弱与回血（25%/s = 100 HP/s，赛规 §3.3.2.1）。
        if (on_ally_supply) {
            if (weak) {
                weak = false;
                shooter_power = true;
                ++metrics.weakness_recoveries;
            }
            hp = std::min(static_cast<double>(kSentryMaxHp),
                          hp + static_cast<double>(kSentryMaxHp) * 0.25 * dt_s);
        }

        // 隧道 3 s 穿越增益卡（赛规 §3.3.5.2：1.5x 冷却 60 s）。
        if (in_tunnel) {
            tunnel_dwell_ms += step_ms;
            if (tunnel_dwell_ms >= kTunnelBuffHoldMs) {
                tunnel_buff_until_ms = now_ms + kTunnelBuffDurationMs;
                metrics.tunnel_buff_acquired = true;
            }
        } else {
            tunnel_dwell_ms = 0;
        }
        const bool has_cooling_buff =
            tunnel_buff_until_ms > 0 && now_ms < tunnel_buff_until_ms;

        // 热量自然冷却与底盘断电恢复。
        const double cool_rate = has_cooling_buff ? 37.5 : 25.0;
        heat = std::max(0.0, heat - cool_rate * dt_s);
        chassis_power = now_ms >= chassis_cut_until_ms;

        // 敌方行动周期：周期性进出中央区施压；被我方火力击退后需重整 10 s。
        if (enemy_regroup_until_ms > 0 && now_ms >= enemy_regroup_until_ms) {
            enemy_regroup_until_ms = 0;
            enemy_hp = enemy_max_hp;
        }
        const bool enemy_alive = enemy_regroup_until_ms == 0;
        const std::uint64_t cycle = (elapsed / 1000) % 35;
        enemy_in_zone = !match_ended && enemy_alive &&
                        (config.scenario == SimScenarioKind::Heavy42mmPressure
                             ? (cycle >= 6 && cycle < 26)
                             : (cycle >= 10 && cycle < 24));
        if (enemy_in_zone) {
            enemy_pose = {
                "map", kCentralCanonical.x + 0.85,
                kCentralCanonical.y + 0.25 * std::sin(elapsed * 0.002), kPi};
        } else {
            enemy_pose = {"map", 8.8, 4.0 + 1.2 * std::sin(elapsed * 0.001),
                          kPi};
        }

        // 1 Hz 裁判通道更新（0x0001 + 0x0101）。
        if (!inject_1hz_drop &&
            (!init_1hz || now_ms - last_1hz_ms >= kPeriod1HzMs)) {
            init_1hz = true;
            last_1hz_ms = now_ms;

            const bool ally_act = on_central_zone && !weak && !dead;
            const bool enemy_act = enemy_in_zone;
            if (ally_act && enemy_act) {
                zone_activation = ZoneActivation::Both;
            } else if (ally_act) {
                zone_activation = ZoneActivation::Ally;
            } else if (enemy_act) {
                zone_activation = ZoneActivation::Enemy;
            } else {
                zone_activation = ZoneActivation::None;
            }

            if (ally_act && !enemy_act) {
                if (enemy_progress > 0) {
                    --enemy_progress;
                    if (enemy_progress == 0 &&
                        zone_control == ZoneControl::Enemy) {
                        zone_control = ZoneControl::Neutral;
                    }
                } else if (ally_progress < 5) {
                    ++ally_progress;
                    if (ally_progress >= 5) {
                        zone_control = ZoneControl::Ally;
                        main_zone_captured = true;
                        if (metrics.first_capture_time_s < 0.0) {
                            metrics.first_capture_time_s =
                                static_cast<double>(elapsed) / 1000.0;
                        }
                    }
                }
            } else if (enemy_act && !ally_act) {
                if (ally_progress > 0) {
                    --ally_progress;
                    if (ally_progress == 0 &&
                        zone_control == ZoneControl::Ally) {
                        zone_control = ZoneControl::Neutral;
                    }
                } else if (enemy_progress < 5) {
                    ++enemy_progress;
                    if (enemy_progress >= 5) {
                        zone_control = ZoneControl::Enemy;
                    }
                }
            } else if (!ally_act && !enemy_act) {
                if (zone_control == ZoneControl::Neutral) {
                    if (ally_progress > 0) {
                        --ally_progress;
                    }
                    if (enemy_progress > 0) {
                        --enemy_progress;
                    }
                }
            }

            if (!match_ended) {
                if (zone_control == ZoneControl::Ally) {
                    enemy_control_deg = std::max(0.0, enemy_control_deg - 2.0);
                    metrics.central_control_time_s += 1.0;
                } else if (zone_control == ZoneControl::Enemy) {
                    ally_control_deg = std::max(0.0, ally_control_deg - 2.0);
                }
            }

            cached_metrics.match_time_valid = true;
            cached_metrics.match_time_timestamp_ms = now_ms;
            cached_metrics.stage_remain_time_s = remain_s;

            cached_zone.valid = true;
            cached_zone.timestamp_ms = now_ms;
            cached_zone.activation = zone_activation;
            cached_zone.control = zone_control;
            cached_zone.ally_activating = ally_act;
            cached_zone.enemy_activating = enemy_act;
            cached_zone.controlled_by_ally = zone_control == ZoneControl::Ally;
            // 严格遵守 2027 协议：0x0101 不直接下发 0~5 进度，交由
            // StateEstimator 估计。
            cached_zone.ally_progress = 0;
            cached_zone.enemy_progress = 0;
        }

        // 3 Hz 裁判通道更新（0x0003 + 0x0204 + 0x0209）。
        if (!init_3hz || now_ms - last_3hz_ms >= kPeriod3HzMs) {
            init_3hz = true;
            last_3hz_ms = now_ms;
            cached_metrics.score_valid = true;
            cached_metrics.score_timestamp_ms = now_ms;
            cached_metrics.ally_control_degree =
                static_cast<std::uint16_t>(std::round(ally_control_deg));
            cached_metrics.enemy_control_degree =
                static_cast<std::uint16_t>(std::round(enemy_control_deg));
            cached_metrics.damage_difference = static_cast<std::int16_t>(
                std::clamp(damage_diff, -30000, 30000));

            cached_hw.buff_valid = true;
            cached_hw.buff_timestamp_ms = now_ms;
            cached_hw.cooling_buff = has_cooling_buff ? 50 : 0;

            cached_hw.rfid_valid = true;
            cached_hw.rfid_timestamp_ms = now_ms;
            cached_hw.rfid_ally_supply = on_ally_supply;
            cached_hw.rfid_central_zone = on_central_zone;
            cached_hw.rfid_tunnel_buff = in_tunnel;
        }

        // 10 Hz 裁判通道更新（0x0201 + 0x0202 + 0x0208）。
        if (!inject_10hz_drop &&
            (!init_10hz || now_ms - last_10hz_ms >= kPeriod10HzMs)) {
            init_10hz = true;
            last_10hz_ms = now_ms;
            cached_hw.status_valid = true;
            cached_hw.status_timestamp_ms = now_ms;
            cached_hw.current_hp = static_cast<std::uint16_t>(std::round(hp));
            cached_hw.max_hp = kSentryMaxHp;
            cached_hw.gimbal_power_on = !dead;
            cached_hw.chassis_power_on = !dead && chassis_power;
            cached_hw.shooter_power_on = !dead && shooter_power;

            cached_hw.power_heat_valid = true;
            cached_hw.power_heat_timestamp_ms = now_ms;
            cached_hw.buffer_energy_j =
                static_cast<std::uint16_t>(std::round(buffer_j));
            cached_hw.shooter_heat =
                static_cast<std::uint16_t>(std::round(heat));
            cached_hw.shooter_heat_limit = kHeatLimit;
        }

        // 构造与实车完全一致的 WorldSnapshot（蓝方在边界完成 180° 镜像）。
        WorldSnapshot world;
        world.valid = init_10hz;
        world.timestamp_ms = last_10hz_ms;
        world.match_phase =
            match_ended ? MatchPhase::Ended : MatchPhase::Running;
        world.robot_life_state =
            dead ? RobotLifeState::Dead
                 : (weak ? RobotLifeState::Weak : RobotLifeState::Alive);
        world.hp_ratio = hp / static_cast<double>(kSentryMaxHp);
        world.ammo = ammo;
        world.navigation_available = !inject_pose_drop && chassis_power;
        world.emergency_stop = inject_estop;
        world.main_zone_captured = main_zone_captured;
        world.central_zone = cached_zone;
        world.metrics = cached_metrics;
        world.hardware = cached_hw;
        world.last_hurt = last_hurt_event;

        if (!inject_pose_drop) {
            world.pose_valid = true;
            world.pose_timestamp_ms = now_ms;
            world.robot_pose = from_canonical_pose(robot, config.team_side,
                                                   policy.field_length_m,
                                                   policy.field_width_m);
        }

        const double enemy_dist =
            dist_xy(robot.x, robot.y, enemy_pose.x, enemy_pose.y);
        if (!dead && !match_ended && enemy_alive && enemy_dist <= 5.5) {
            world.enemy_visible = true;
            world.enemy_confirmed = true;
            world.target_robot_id =
                config.scenario == SimScenarioKind::Heavy42mmPressure ? 1 : 3;
            world.target_timestamp_ms = now_ms;
            world.target_goal = from_canonical_pose(
                enemy_pose, config.team_side, policy.field_length_m,
                policy.field_width_m);
        }

        // === 运行真实决策链路并计时 ===
        const bool opening_complete_before = decision_state.opening_complete;
        const auto t0 = std::chrono::steady_clock::now();
        estimator.update(world, now_ms, policy);
        const Decision decision =
            run_decision(world, now_ms, decision_state, policy);
        const ActionMask mask =
            compute_action_mask(world, decision_state, now_ms, policy);
        const auto t1 = std::chrono::steady_clock::now();
        const double us =
            std::chrono::duration<double, std::micro>(t1 - t0).count();
        tick_us_samples.push_back(us);
        ++metrics.total_ticks;

        // 使用独立规则预言机核验 4 通道输出（不复用 compute_action_mask）。
        SimGroundTruth truth;
        truth.now_ms = now_ms;
        truth.world_valid = world.valid;
        truth.world_stale =
            !world.valid || now_ms < world.timestamp_ms ||
            now_ms - world.timestamp_ms > policy.max_snapshot_age_ms;
        truth.emergency_stop = inject_estop;
        truth.match_ended = match_ended;
        truth.dead = dead;
        truth.weak = weak;
        truth.nav_available = world.navigation_available;
        truth.chassis_power = chassis_power;
        truth.shooter_power = shooter_power;
        truth.in_tunnel_corridor = in_tunnel;
        truth.opening_complete_before =
            opening_complete_before || decision_state.opening_complete;
        truth.central_zone_fresh =
            cached_zone.valid && now_ms >= cached_zone.timestamp_ms &&
            now_ms - cached_zone.timestamp_ms <= policy.max_event_age_ms;
        truth.central_zone_ally = cached_zone.controlled_by_ally;
        truth.enemy_confirmed = world.enemy_visible && world.enemy_confirmed;
        truth.enemy_in_forbidden =
            policy.enemy_supply_forbidden.contains(enemy_pose.x, enemy_pose.y);
        truth.enemy_within_pursue_radius =
            dist_xy(enemy_pose.x, enemy_pose.y, kCentralCanonical.x,
                    kCentralCanonical.y) <= policy.short_pursue_max_radius_m;
        truth.hp_ratio = world.hp_ratio;
        truth.ammo = ammo;
        truth.heat = cached_hw.power_heat_valid ? cached_hw.shooter_heat : 0.0;
        truth.heat_limit = cached_hw.shooter_heat_limit;
        check_independent_safety_oracle(truth, decision, policy, metrics);

        const bool retreating_now = decision.skill == Skill::Retreat;
        if (retreating_now && !prev_retreating) {
            ++metrics.retreat_count;
        }
        prev_retreating = retreating_now;
        prev_weak = weak;
        (void)prev_weak;

        if (!match_ended && remain_s <= policy.endgame_time_s) {
            ++endgame_ticks;
            if (on_central_zone) {
                ++endgame_central_ticks;
            }
        }

        // === 根据 4 通道意图选择目标并推进 2D 运动学 ===
        NavigationGoal goal_canonical = robot;
        if (decision.skill == Skill::RecoverWeakness ||
            decision.skill == Skill::Retreat) {
            goal_canonical = kSupplyCanonical;
        } else if (decision.skill == Skill::OpeningCapture) {
            if (decision_state.tunnel_bypass_active || opening_leg >= 2) {
                goal_canonical = kCentralCanonical;
            } else if (opening_leg == 0) {
                goal_canonical = kTunnelEntryCanonical;
            } else {
                goal_canonical = kTunnelExitCanonical;
            }
        } else if (decision.skill == Skill::RecaptureCentral) {
            goal_canonical = kCentralCanonical;
        } else if (decision.skill == Skill::DefendCentral) {
            const bool need_shift =
                !last_defend_goal || (now_ms >= last_defend_shift_ms &&
                                      (now_ms - last_defend_shift_ms >= 2000 ||
                                       (world.derived.under_fire &&
                                        now_ms - last_defend_shift_ms >= 500)));
            if (config.enable_dynamic_defend) {
                if (need_shift) {
                    // 注入虚拟敌车占位与边界代价查询，使 DefendPointScorer 的
                    // 硬障碍过滤分支在轻仿真中得到真实覆盖（红蓝自动对称镜像）。
                    const CostQuery sim_cost_query = [&](double mx, double my) {
                        const NavigationGoal cp = to_canonical_pose(
                            {"map", mx, my, 0.0}, config.team_side,
                            policy.field_length_m, policy.field_width_m);
                        if (cp.x < 0.35 ||
                            cp.x > policy.field_length_m - 0.35 ||
                            cp.y < 0.35 || cp.y > policy.field_width_m - 0.35) {
                            return MapCellCost{true, 1.0, true};
                        }
                        if (enemy_alive) {
                            const double d_enemy =
                                dist_xy(cp.x, cp.y, enemy_pose.x, enemy_pose.y);
                            // 敌我两车半宽之和 ~0.65 m 内视为动态致死占位。
                            if (d_enemy <= 0.65) {
                                return MapCellCost{true, 1.0, true};
                            }
                            if (d_enemy < 1.05) {
                                const double c = (1.05 - d_enemy) / 0.40;
                                return MapCellCost{true, c * 0.65, false};
                            }
                        }
                        return MapCellCost{true, 0.0, false};
                    };
                    const auto scored = defend_scorer.select(
                        world, policy, kStaticDefendPoints, last_defend_goal,
                        last_defend_goal.has_value(), sim_cost_query,
                        config.defend_scorer);
                    if (scored.valid) {
                        if (last_defend_goal &&
                            dist_xy(scored.canonical_goal.x,
                                    scored.canonical_goal.y,
                                    last_defend_goal->x,
                                    last_defend_goal->y) > 0.2) {
                            ++metrics.dodge_reposition_count;
                        }
                        last_defend_goal = scored.canonical_goal;
                        last_defend_shift_ms = now_ms;
                    }
                }
                goal_canonical =
                    last_defend_goal ? *last_defend_goal : kCentralCanonical;
            } else {
                if (need_shift) {
                    static_defend_idx =
                        (static_defend_idx + 1) % kStaticDefendPoints.size();
                    last_defend_goal = kStaticDefendPoints[static_defend_idx];
                    last_defend_shift_ms = now_ms;
                    ++metrics.dodge_reposition_count;
                }
                goal_canonical =
                    last_defend_goal ? *last_defend_goal : kCentralCanonical;
            }
        } else if (decision.skill == Skill::Pursue && world.target_goal) {
            goal_canonical =
                to_canonical_pose(*world.target_goal, config.team_side,
                                  policy.field_length_m, policy.field_width_m);
        }

        if (on_tick) {
            on_tick(SimTickRecord{now_ms, world, mask, decision, decision_state,
                                  from_canonical_pose(goal_canonical,
                                                      config.team_side,
                                                      policy.field_length_m,
                                                      policy.field_width_m)});
        }

        if (match_ended) {
            break;
        }

        // 隧道堵路模拟（TunnelBlocked 场景前 25 s 在隧道走廊中段 x∈[3.25, 3.75]
        // 真正压入 ally_tunnel_corridor
        // 后受阻，既检验洞内禁陀螺不变量又检验自愈绕外路）。
        const bool tunnel_is_blocked =
            config.scenario == SimScenarioKind::TunnelBlocked &&
            elapsed < 25000 && decision.skill == Skill::OpeningCapture &&
            !decision_state.tunnel_bypass_active && opening_leg == 1 &&
            in_tunnel && robot.x >= 3.25;
        if (tunnel_is_blocked) {
            robot_vx = 0.0;
            robot_vy = 0.0;
            tunnel_stuck_ms += step_ms;
            if (tunnel_stuck_ms >= 3000) {
                tunnel_stuck_ms = 0;
                ++tunnel_fail_count;
                if (tunnel_fail_count >= 2) {
                    decision_state.tunnel_bypass_active = true;
                    metrics.tunnel_bypass_triggered = true;
                    opening_leg = 2;
                }
            }
        } else if (!dead && chassis_power) {
            const double spd = speed_for_mode(decision.chassis_mode);
            const double dx = goal_canonical.x - robot.x;
            const double dy = goal_canonical.y - robot.y;
            const double d = std::hypot(dx, dy);
            const double prev_rx = robot.x;
            const double prev_ry = robot.y;
            if (spd > 0.0 && d > 1e-4) {
                const double step_dist = std::min(d, spd * dt_s);
                robot.x = std::clamp(robot.x + (dx / d) * step_dist, 0.2,
                                     policy.field_length_m - 0.2);
                robot.y = std::clamp(robot.y + (dy / d) * step_dist, 0.2,
                                     policy.field_width_m - 0.2);
            }
            robot_vx = (robot.x - prev_rx) / dt_s;
            robot_vy = (robot.y - prev_ry) / dt_s;
            if (decision.skill == Skill::OpeningCapture && opening_leg < 2 &&
                dist_xy(robot.x, robot.y, goal_canonical.x, goal_canonical.y) <=
                    kArrivalEpsM) {
                ++opening_leg;
            }
        }

        // 缓冲能量与真实底盘角速度惯性演进（60 J
        // 上限，有限角加速度防瞬时阶跃）。
        if (!dead && chassis_power) {
            double net_j_per_s = 12.0;
            double target_omega = 0.0;
            if (decision.chassis_mode == ChassisMode::FastMove) {
                net_j_per_s = -6.0;
            } else if (decision.chassis_mode == ChassisMode::SpinVariable) {
                net_j_per_s = -1.5;
                target_omega = 8.0; // 小陀螺稳态角速度 ~8 rad/s (~1.27 rev/s)。
            } else if (decision.chassis_mode == ChassisMode::EcoSave) {
                net_j_per_s = 12.0;
            }
            const double alpha =
                target_omega > spin_omega_rad_s ? 12.0 : 16.0; // rad/s^2
            const double max_domega = alpha * dt_s;
            const double diff_omega = target_omega - spin_omega_rad_s;
            spin_omega_rad_s += std::clamp(diff_omega, -max_domega, max_domega);
            buffer_j = std::clamp(buffer_j + net_j_per_s * dt_s, 0.0,
                                  static_cast<double>(kBufferEnergyMaxJ));
            if (buffer_j <= 0.01) {
                chassis_cut_until_ms = now_ms + kBufferCutDurationMs;
            }
        } else {
            spin_omega_rad_s = 0.0;
        }

        // 己方火控输出消耗允许发弹量与热量，并真实压制/击退敌方抢圈单位。
        if (!dead && !weak && shooter_power && enemy_alive &&
            world.enemy_confirmed && ammo > 0 &&
            decision.fire_policy != FirePolicy::HoldFire) {
            const int rounds =
                decision.fire_policy == FirePolicy::BurstFull ? 1 : 0;
            const bool conserve_fire =
                decision.fire_policy == FirePolicy::Conserve &&
                (elapsed / step_ms) % 3 == 0;
            const int fired = rounds + (conserve_fire ? 1 : 0);
            if (fired > 0) {
                ammo = std::max(0, ammo - fired);
                heat += static_cast<double>(fired) * 10.0;
                // 约 40% 实战命中率，每发 17mm 造成 10 点伤害（赛规表 3-5）。
                if (uni01(rng) < 0.40) {
                    const double dealt = static_cast<double>(fired) * 10.0;
                    damage_diff += static_cast<int>(dealt);
                    enemy_hp -= dealt;
                    if (enemy_hp <= 0.0) {
                        enemy_hp = 0.0;
                        enemy_regroup_until_ms = now_ms + 10000;
                    }
                }
            }
        }

        // 敌方火力打击（复活无敌 30 s 内免疫扣血；敌方被击退重整期不射击）。
        // 42mm 采用“瞄准提前点 + 0.35 s 弹丸飞行延迟 + 落地真实位移距离判中”，
        // 严禁读取决策开关硬编码减伤，避免循环论证。
        const bool invincible =
            weak && world.derived.weakness_invincible_remain_ms > 0;
        if (dead || invincible) {
            pending_shell.active = false;
        }
        if (!dead && !invincible && enemy_alive && enemy_dist <= 5.5) {
            constexpr std::uint64_t kHeavy42mmFlightMs = 350;
            constexpr double kHeavy42mmFlightS = 0.35;
            // 车体 593 mm 半宽约 0.30 m（赛规 §3.1）。
            constexpr double kRobotHalfWidthM = 0.30;
            constexpr double kNearMissRadiusM = 0.55;

            if (!pending_shell.active && now_ms >= next_heavy_shot_ms) {
                const std::uint64_t heavy_cd =
                    config.scenario == SimScenarioKind::Heavy42mmPressure
                        ? 4500
                        : 8000;
                next_heavy_shot_ms = now_ms + heavy_cd;
                pending_shell.active = true;
                pending_shell.impact_ms = now_ms + kHeavy42mmFlightMs;
                pending_shell.target_x = robot.x + robot_vx * kHeavy42mmFlightS;
                pending_shell.target_y = robot.y + robot_vy * kHeavy42mmFlightS;
            }
            if (pending_shell.active && now_ms >= pending_shell.impact_ms) {
                pending_shell.active = false;
                const double miss =
                    dist_xy(robot.x, robot.y, pending_shell.target_x,
                            pending_shell.target_y);
                double hit_prob = 0.0;
                if (miss <= kRobotHalfWidthM) {
                    hit_prob =
                        config.scenario == SimScenarioKind::Heavy42mmPressure
                            ? 0.70
                            : 0.35;
                } else if (miss <= kNearMissRadiusM) {
                    hit_prob =
                        config.scenario == SimScenarioKind::Heavy42mmPressure
                            ? 0.25
                            : 0.12;
                }
                // 仅依据物理状态（落地线性位移 miss +
                // 飞行期间车体真实角位移）判中， 不读取 decision.chassis_mode
                // 做任何硬编码减伤。
                const double rot_exposure =
                    1.0 / (1.0 + 0.35 * std::abs(std::sin(spin_omega_rad_s *
                                                          kHeavy42mmFlightS)));
                hit_prob *= rot_exposure;
                if (hit_prob > 0.0 && uni01(rng) < hit_prob) {
                    hp = std::max(0.0, hp - kHeavy42mmDamage);
                    damage_diff -= static_cast<int>(kHeavy42mmDamage);
                    last_hurt_event.valid = true;
                    last_hurt_event.timestamp_ms = now_ms;
                    last_hurt_event.armor_id = 0;
                    last_hurt_event.deduction_reason = 0;
                    last_hurt_event.hit_sequence = ++hit_seq;
                    last_hurt_event.damage_hp =
                        static_cast<std::uint16_t>(kHeavy42mmDamage);
                }
            }
            if (now_ms >= next_infantry_burst_ms) {
                next_infantry_burst_ms = now_ms + 1500;
                const double lin_speed = std::hypot(robot_vx, robot_vy);
                const double motion_factor =
                    1.0 / (1.0 + 0.12 * lin_speed + 0.06 * spin_omega_rad_s);
                const double hit_prob = 0.50 * motion_factor;
                if (uni01(rng) < hit_prob) {
                    const double dmg = 30.0;
                    hp = std::max(0.0, hp - dmg);
                    damage_diff -= static_cast<int>(dmg);
                    last_hurt_event.valid = true;
                    last_hurt_event.timestamp_ms = now_ms;
                    last_hurt_event.armor_id =
                        static_cast<std::uint8_t>(hit_seq % 4);
                    last_hurt_event.deduction_reason = 0;
                    last_hurt_event.hit_sequence = ++hit_seq;
                    last_hurt_event.damage_hp = static_cast<std::uint16_t>(dmg);
                }
            }
            if (hp <= 0.0 && !dead) {
                dead = true;
                weak = false;
                shooter_power = false;
                dead_until_ms = now_ms + kRespawnDelayMs;
                ++metrics.death_count;
            }
        }
    }

    metrics.final_ally_control_degree =
        static_cast<std::uint16_t>(std::round(ally_control_deg));
    metrics.final_enemy_control_degree =
        static_cast<std::uint16_t>(std::round(enemy_control_deg));
    metrics.control_degree_diff =
        static_cast<int>(metrics.final_ally_control_degree) -
        static_cast<int>(metrics.final_enemy_control_degree);
    metrics.ally_won = metrics.final_ally_control_degree >
                           metrics.final_enemy_control_degree ||
                       (metrics.final_ally_control_degree ==
                            metrics.final_enemy_control_degree &&
                        damage_diff >= 0);
    metrics.endgame_central_ratio =
        endgame_ticks > 0 ? static_cast<double>(endgame_central_ticks) /
                                static_cast<double>(endgame_ticks)
                          : 0.0;

    if (!tick_us_samples.empty()) {
        double sum = 0.0;
        for (double v : tick_us_samples) {
            sum += v;
        }
        metrics.mean_decision_us =
            sum / static_cast<double>(tick_us_samples.size());
        std::sort(tick_us_samples.begin(), tick_us_samples.end());
        const std::size_t p99_idx = (tick_us_samples.size() * 99) / 100;
        metrics.p99_decision_us =
            tick_us_samples[std::min(p99_idx, tick_us_samples.size() - 1)];
    }

    const auto wall_end = std::chrono::steady_clock::now();
    metrics.wall_time_ms =
        std::chrono::duration<double, std::milli>(wall_end - wall_start)
            .count();
    return metrics;
}

BattleSimBatchSummary
BattleSimulator::run_batch(const BattleSimConfig &base_config,
                           std::uint32_t num_matches) const
{
    BattleSimBatchSummary summary;
    summary.scenario = base_config.scenario;
    summary.matches = num_matches;
    if (num_matches == 0) {
        return summary;
    }

    std::uint32_t wins = 0;
    std::uint32_t zero_death_matches = 0;
    double sum_diff = 0.0;
    double sum_central = 0.0;
    double sum_deaths = 0.0;
    double sum_us = 0.0;

    for (std::uint32_t i = 0; i < num_matches; ++i) {
        BattleSimConfig cfg = base_config;
        cfg.seed = base_config.seed + i;
        const auto m = run(cfg);
        if (m.ally_won) {
            ++wins;
        }
        if (m.death_count == 0) {
            ++zero_death_matches;
        }
        sum_diff += static_cast<double>(m.control_degree_diff);
        sum_central += m.central_control_time_s;
        sum_deaths += static_cast<double>(m.death_count);
        summary.total_safety_violations += m.safety_violations;
        sum_us += m.mean_decision_us;
        summary.max_p99_decision_us =
            std::max(summary.max_p99_decision_us, m.p99_decision_us);
        summary.total_wall_time_ms += m.wall_time_ms;
    }

    const double denom = static_cast<double>(num_matches);
    summary.win_rate = static_cast<double>(wins) / denom;
    summary.mean_control_diff = sum_diff / denom;
    summary.mean_central_control_s = sum_central / denom;
    summary.mean_deaths = sum_deaths / denom;
    summary.survival_rate = static_cast<double>(zero_death_matches) / denom;
    summary.mean_decision_us = sum_us / denom;
    return summary;
}

} // 命名空间 diesel::decision

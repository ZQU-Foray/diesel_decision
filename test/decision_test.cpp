#include "diesel/decision/decision.hpp"

#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace diesel::decision;

namespace {

void require(bool condition, const char *message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

WorldSnapshot normal_world(std::uint64_t now_ms = 1000)
{
    WorldSnapshot world;
    world.valid = true;
    world.timestamp_ms = now_ms;
    world.match_phase = MatchPhase::Running;
    world.robot_life_state = RobotLifeState::Alive;
    world.hp_ratio = 1.0;
    world.ammo = 750;
    world.navigation_available = true;
    world.hardware.team_side = TeamSide::Red;
    world.hardware.shooter_power_on = true;
    world.hardware.chassis_power_on = true;
    return world;
}

void expect_decision(const WorldSnapshot &world, Skill skill,
                     DecisionReason reason, const DecisionConfig &config = {},
                     std::uint64_t now_ms = 1000)
{
    const Decision result = run_decision(world, now_ms, config);
    require(result.skill == skill && result.reason == reason,
            "selected skill and explanation must match the scenario");
}

void test_patrol_and_iff()
{
    auto world = normal_world();
    require(run_decision(world, 1000).skill == Skill::Patrol,
            "healthy robot with no target should patrol");

    world.enemy_visible = true;
    require(run_decision(world, 1000).skill == Skill::Patrol,
            "visible but unconfirmed target must not be pursued");

    world.enemy_confirmed = true;
    const auto pursue_default = run_decision(world, 1000);
    require(pursue_default.skill == Skill::Pursue &&
                pursue_default.aim_policy == AimPolicy::PreferNearest &&
                std::strcmp(aim_policy_name(pursue_default.aim_policy),
                            "PreferNearest") == 0,
            "confirmed non-heavy enemy may be pursued with PreferNearest aim");
}

void test_ammo_and_retreat()
{
    auto world = normal_world();
    world.ammo = 0;
    const auto patrol = run_decision(world, 1000);
    require(patrol.skill == Skill::Patrol &&
                patrol.fire_policy == FirePolicy::HoldFire,
            "zero ammo should continue patrol with HoldFire");

    world.hp_ratio = 0.2;
    require(run_decision(world, 1000).skill == Skill::Retreat,
            "low HP should still select retreat");
}

void test_fallbacks()
{
    auto world = normal_world(1000);
    // 10 Hz 主通道超时默认 400 ms，1500 ms 时应判 StaleWorld。
    require(run_decision(world, 1500).reason == DecisionReason::StaleWorld,
            "stale data beyond 400ms must be rejected");

    world.emergency_stop = true;
    const auto estop = run_decision(world, 1000);
    require(estop.reason == DecisionReason::EmergencyStop &&
                estop.chassis_mode == ChassisMode::Stop &&
                estop.aim_policy == AimPolicy::None &&
                estop.fire_policy == FirePolicy::HoldFire,
            "emergency stop must dominate all 4 channels");

    world = normal_world(1000);
    world.hp_ratio = 1.5;
    require(run_decision(world, 1000).reason == DecisionReason::InvalidWorld,
            "out-of-range state must be rejected");
}

void test_gate_rejects_bypass_and_clamps_channels()
{
    auto world = normal_world(1000);
    const ActionMask mask = compute_action_mask(world, 1000);
    const Decision forced{Skill::Pursue, DecisionReason::Selected};
    const Decision result = enforce_safety(world, mask, forced, 1000);
    require(result.skill == Skill::Hold &&
                result.reason == DecisionReason::MaskedAction,
            "safety gate must reject a masked pursuit");

    ActionMask forged_mask;
    forged_mask.set(Skill::Hold, true);
    forged_mask.set(Skill::Pursue, true);
    const Decision forged_result =
        enforce_safety(world, forged_mask, forced, 1000);
    require(forged_result.skill == Skill::Hold &&
                forged_result.reason == DecisionReason::MaskedAction,
            "safety gate must reject unconfirmed target even with forged mask");

    // 隧道走廊中伪造小陀螺、高速或节能都必须被安全门无条件钳位为
    // AlignStraight； 同时无已确认敌方目标时，伪造的 BurstFull 必须被 L5-c
    // 钳位为 HoldFire。
    world.derived.in_tunnel_corridor = true;
    Decision spin_in_tunnel{Skill::Patrol, DecisionReason::DefaultPatrol,
                            ChassisMode::SpinVariable, AimPolicy::Scan360,
                            FirePolicy::BurstFull};
    const Decision clamped_tunnel =
        enforce_safety(world, mask, spin_in_tunnel, 1000);
    require(clamped_tunnel.chassis_mode == ChassisMode::AlignStraight &&
                clamped_tunnel.fire_policy == FirePolicy::HoldFire,
            "safety gate must clamp SpinVariable in tunnel and HoldFire "
            "without confirmed enemy");
    Decision fast_in_tunnel = spin_in_tunnel;
    fast_in_tunnel.chassis_mode = ChassisMode::FastMove;
    require(enforce_safety(world, mask, fast_in_tunnel, 1000).chassis_mode ==
                ChassisMode::AlignStraight,
            "safety gate must clamp FastMove in tunnel to AlignStraight");
    Decision eco_in_tunnel = spin_in_tunnel;
    eco_in_tunnel.chassis_mode = ChassisMode::EcoSave;
    require(enforce_safety(world, mask, eco_in_tunnel, 1000).chassis_mode ==
                ChassisMode::AlignStraight,
            "safety gate must clamp EcoSave in tunnel to AlignStraight");

    // 越界枚举意图必须在 L5-c 走 fail-closed 钳位，Alive Hold 保留合法自瞄。
    world.derived.in_tunnel_corridor = false;
    Decision bogus_enums{Skill::Patrol, DecisionReason::DefaultPatrol,
                         static_cast<ChassisMode>(99),
                         static_cast<AimPolicy>(99),
                         static_cast<FirePolicy>(99)};
    const Decision clamped_bogus =
        enforce_safety(world, mask, bogus_enums, 1000);
    require(clamped_bogus.chassis_mode == ChassisMode::Stop &&
                clamped_bogus.aim_policy == AimPolicy::None &&
                clamped_bogus.fire_policy == FirePolicy::HoldFire,
            "safety gate must fail-closed out-of-range channel enums");
    world.robot_life_state = RobotLifeState::Weak;
    const auto weak_mask = compute_action_mask(world, 1000);
    Decision weak_bogus{Skill::RecoverWeakness, DecisionReason::RecoverWeakness,
                        static_cast<ChassisMode>(99), AimPolicy::PreferNearest,
                        FirePolicy::BurstFull};
    const Decision clamped_weak_bogus =
        enforce_safety(world, weak_mask, weak_bogus, 1000);
    require(clamped_weak_bogus.chassis_mode == ChassisMode::FastMove &&
                clamped_weak_bogus.aim_policy == AimPolicy::None &&
                clamped_weak_bogus.fire_policy == FirePolicy::HoldFire,
            "weak safety gate must replace invalid chassis enum with FastMove");
    world.robot_life_state = RobotLifeState::Alive;
    Decision alive_hold_aim{Skill::Hold, DecisionReason::Selected,
                            ChassisMode::FastMove, AimPolicy::TurnToHurtArmor,
                            FirePolicy::BurstFull};
    const Decision clamped_hold_aim =
        enforce_safety(world, mask, alive_hold_aim, 1000);
    require(clamped_hold_aim.chassis_mode == ChassisMode::Stop &&
                clamped_hold_aim.aim_policy == AimPolicy::TurnToHurtArmor &&
                clamped_hold_aim.fire_policy == FirePolicy::HoldFire,
            "alive Hold must keep valid self-defense aim_policy");

    // 开局抢占收到 NaN 位姿时，near_ally_tunnel 必须保守判定为在隧道附近，
    // 禁止解锁 SpinVariable。
    DecisionConfig open_cfg;
    open_cfg.opening_enabled = true;
    DecisionState open_state;
    auto nan_pose_world = normal_world(1000);
    nan_pose_world.pose_valid = true;
    nan_pose_world.pose_timestamp_ms = 980;
    nan_pose_world.robot_pose = NavigationGoal{
        "map", std::numeric_limits<double>::quiet_NaN(), 4.0, 0.0};
    nan_pose_world.enemy_visible = true;
    nan_pose_world.enemy_confirmed = true;
    const Decision nan_open_decision =
        run_decision(nan_pose_world, 1000, open_state, open_cfg);
    require(nan_open_decision.skill == Skill::OpeningCapture &&
                nan_open_decision.chassis_mode == ChassisMode::AlignStraight,
            "NaN pose during OpeningCapture must conservatively stay "
            "AlignStraight");

    // 确认敌方目标且热量安全时，L5-c 正常放行
    // BurstFull；无确认目标（仅可见）仍钳位 HoldFire。
    world.derived.in_tunnel_corridor = false;
    world.enemy_visible = true;
    world.enemy_confirmed = false;
    require(
        enforce_safety(world, mask, spin_in_tunnel, 1000).fire_policy ==
            FirePolicy::HoldFire,
        "safety gate must hold fire when target is visible but unconfirmed");
    world.enemy_confirmed = true;
    require(enforce_safety(world, mask, spin_in_tunnel, 1000).fire_policy ==
                FirePolicy::BurstFull,
            "safety gate must allow BurstFull when enemy is confirmed and heat "
            "is safe");

    // 缓冲能量低于 25 J 时（非隧道）必须钳位为 EcoSave，近热限钳位 HoldFire。
    world.hardware.power_heat_valid = true;
    world.hardware.power_heat_timestamp_ms = 950;
    world.hardware.buffer_energy_j = 15;
    world.hardware.shooter_heat = 230; // 230 + 40 >= 260，须钳位 HoldFire。
    world.hardware.shooter_heat_limit = 260;
    const Decision clamped_power =
        enforce_safety(world, mask, spin_in_tunnel, 1000);
    require(clamped_power.chassis_mode == ChassisMode::EcoSave &&
                clamped_power.fire_policy == FirePolicy::HoldFire,
            "low buffer energy and near-limit heat must clamp chassis/fire");
}

void test_lifecycle_and_weakness_recovery()
{
    auto world = normal_world(1000);
    world.match_phase = MatchPhase::Unknown;
    expect_decision(world, Skill::Hold, DecisionReason::LifecycleUnknown);
    world.match_phase = static_cast<MatchPhase>(99);
    expect_decision(world, Skill::Hold, DecisionReason::LifecycleUnknown);

    world.match_phase = MatchPhase::Preparation;
    expect_decision(world, Skill::Hold, DecisionReason::MatchNotRunning);
    world.match_phase = MatchPhase::Ended;
    expect_decision(world, Skill::Hold, DecisionReason::MatchNotRunning);

    world.match_phase = MatchPhase::Running;
    world.robot_life_state = static_cast<RobotLifeState>(99);
    expect_decision(world, Skill::Hold, DecisionReason::LifecycleUnknown);
    world.robot_life_state = RobotLifeState::Dead;
    expect_decision(world, Skill::Hold, DecisionReason::RobotDead);

    // 2027 赛规 §3.3.2.2：虚弱状态仅允许
    // RecoverWeakness（导航可用）且强制禁射。
    world.robot_life_state = RobotLifeState::Weak;
    const auto weak_mask = compute_action_mask(world, 1000);
    require(weak_mask.allows(Skill::Hold) &&
                weak_mask.allows(Skill::RecoverWeakness) &&
                !weak_mask.allows(Skill::Patrol) &&
                !weak_mask.allows(Skill::Pursue) &&
                !weak_mask.allows(Skill::Retreat),
            "weak robot must only allow Hold and RecoverWeakness");
    const auto weak_decision = run_decision(world, 1000);
    require(weak_decision.skill == Skill::RecoverWeakness &&
                weak_decision.reason == DecisionReason::RecoverWeakness &&
                weak_decision.chassis_mode == ChassisMode::FastMove &&
                weak_decision.aim_policy == AimPolicy::None &&
                weak_decision.fire_policy == FirePolicy::HoldFire,
            "weak robot must sprint to ally supply with fire held");

    // 导航不可用时虚弱必须退回 Hold + RobotWeak。
    world.navigation_available = false;
    expect_decision(world, Skill::Hold, DecisionReason::RobotWeak);

    // 伪造 Patrol 在虚弱期必须被安全门拦下。
    world.navigation_available = true;
    ActionMask forged_mask;
    forged_mask.set(Skill::Hold, true);
    forged_mask.set(Skill::Patrol, true);
    const auto forged =
        enforce_safety(world, forged_mask,
                       {Skill::Patrol, DecisionReason::DefaultPatrol}, 1000);
    require(forged.skill == Skill::Hold &&
                forged.reason == DecisionReason::RobotWeak,
            "safety gate must reject combat skills while robot is weak");
}

void test_2027_dynamic_utility_and_short_pursue()
{
    DecisionConfig config;
    config.opening_enabled = true;
    DecisionState state;
    state.opening_complete = true;

    // 1. 1 Hz 中央区包在 1500 ms 延迟下仍然可用，不会误判 Hold。
    auto w = normal_world(5000);
    w.central_zone.valid = true;
    w.central_zone.timestamp_ms = 3500;
    w.central_zone.control = ZoneControl::Ally;
    w.central_zone.controlled_by_ally = true;
    const auto defend = run_decision(w, 5000, state, config);
    require(defend.skill == Skill::DefendCentral &&
                defend.chassis_mode == ChassisMode::SpinVariable,
            "1 Hz central zone at 1500ms age must keep DefendCentral + Spin");

    // 2. 短距前压：目标距中央区 <= 2.5 m 且不在禁区 -> 触发 ShortPursue。
    w.enemy_visible = true;
    w.enemy_confirmed = true;
    w.target_goal = NavigationGoal{"map", 7.5, 4.0, 0.0};
    w.target_timestamp_ms = 4950;
    const auto pursue = run_decision(w, 5000, state, config);
    require(pursue.skill == Skill::Pursue &&
                pursue.reason == DecisionReason::ShortPursueActive,
            "in-radius safe target must allow ShortPursue");

    // 3. 超过单次前压 5 s 上限自动召回防守。
    w.timestamp_ms = 10100;
    w.central_zone.timestamp_ms = 9500;
    w.target_timestamp_ms = 10050;
    const auto recalled = run_decision(w, 10100, state, config);
    require(recalled.skill == Skill::DefendCentral,
            "ShortPursue must expire after max duration");

    // 4. 目标落入对方补给禁区（R45）或超距 -> 禁止前压。
    state.short_pursue_active = false;
    w.target_goal = NavigationGoal{"map", 10.5, 1.0, 0.0};
    require(run_decision(w, 10100, state, config).skill == Skill::DefendCentral,
            "target in enemy supply forbidden zone must not trigger pursue");

    // 5. 残局最后 10 s 血量降到 20% 但控制度胶着 -> 拼死守中央区不逃跑；
    // 无已确认目标时（即使有冷却增益/残局）仍必须 HoldFire，确认敌车后放行
    // BurstFull。
    w.enemy_visible = false;
    w.enemy_confirmed = false;
    w.derived.has_tunnel_cooling_buff = true;
    w.hp_ratio = 0.20;
    w.metrics.match_time_valid = true;
    w.metrics.match_time_timestamp_ms = 9500;
    w.metrics.stage_remain_time_s = 10;
    w.metrics.score_valid = true;
    w.metrics.score_timestamp_ms = 9800;
    w.metrics.ally_control_degree = 120;
    w.metrics.enemy_control_degree = 110;
    const auto endgame_no_target = run_decision(w, 10100, state, config);
    require(endgame_no_target.skill == Skill::DefendCentral &&
                endgame_no_target.reason ==
                    DecisionReason::EndgameHoldCentral &&
                endgame_no_target.fire_policy == FirePolicy::HoldFire,
            "endgame without confirmed enemy must hold central with HoldFire");

    w.enemy_visible = true;
    w.enemy_confirmed = true;
    w.target_goal = NavigationGoal{"map", 10.5, 1.0, 0.0};
    w.target_timestamp_ms = 10050;
    const auto endgame_hold = run_decision(w, 10100, state, config);
    require(endgame_hold.skill == Skill::DefendCentral &&
                endgame_hold.reason == DecisionReason::EndgameHoldCentral &&
                endgame_hold.fire_policy == FirePolicy::BurstFull,
            "endgame with confirmed enemy must hold central with BurstFull");
    w.derived.has_tunnel_cooling_buff = false;

    // 5b. 非残局低弹量 (<= 200) 即使敌方踩圈也必须严格节流 Conserve。
    w.metrics.stage_remain_time_s = 120;
    w.hp_ratio = 0.80;
    w.ammo = 199;
    w.central_zone.enemy_activating = true;
    DecisionState conserve_state;
    conserve_state.opening_complete = true;
    require(run_decision(w, 10100, conserve_state, config).fire_policy ==
                FirePolicy::Conserve,
            "ammo <= conserve_ammo_threshold outside endgame must Conserve");
    w.ammo = 750;
    w.central_zone.enemy_activating = false;
    w.enemy_visible = false;
    w.enemy_confirmed = false;

    // 6. 非残局遭受 42mm 重装打击且血量 50% -> 提前触发 HighThreatRetreat。
    w.metrics.stage_remain_time_s = 120;
    w.hp_ratio = 0.50;
    w.derived.heavy_hit_recent = true;
    w.derived.under_fire = true;
    DecisionState fresh_state;
    fresh_state.opening_complete = true;
    const auto threat_retreat = run_decision(w, 10100, fresh_state, config);
    require(threat_retreat.skill == Skill::Retreat &&
                threat_retreat.reason == DecisionReason::HighThreatRetreat &&
                threat_retreat.chassis_mode == ChassisMode::SpinVariable,
            "42mm heavy hit at 50% HP must trigger early HighThreatRetreat");

    // 7. 连续撤退效用三维度调制验证（剩余时间、控制度差、连续受击 DPS）：
    // (a) 剩余 10 s 血量 20%，但控制度大幅领先 +100 -> 平滑恢复撤退保命。
    w.derived.heavy_hit_recent = false;
    w.derived.under_fire = false;
    w.derived.recent_dps = 0.0;
    w.hp_ratio = 0.20;
    w.metrics.stage_remain_time_s = 10;
    w.metrics.ally_control_degree = 220;
    w.metrics.enemy_control_degree = 120;
    DecisionState lead_state;
    lead_state.opening_complete = true;
    require(run_decision(w, 10100, lead_state, config).skill == Skill::Retreat,
            "comfortable +100 control lead in endgame must allow retreat");

    // (b) 剩余 24 s（> 约 10.6 s 往返补给耗时）且打平 -> 仍优先撤退回满返场。
    w.metrics.stage_remain_time_s = 24;
    w.metrics.ally_control_degree = 120;
    w.metrics.enemy_control_degree = 120;
    w.hp_ratio = 0.25;
    DecisionState early_end_state;
    early_end_state.opening_complete = true;
    require(run_decision(w, 10100, early_end_state, config).skill ==
                Skill::Retreat,
            "24s remaining with time to heal and return must still retreat");

    // (c) 剩余 18 s 打平血量 28%：无受击 DPS 时留圈防守，高连续 DPS (160 HP/s)
    // 抬高撤退效用转为撤退。
    w.metrics.stage_remain_time_s = 18;
    w.hp_ratio = 0.28;
    w.derived.recent_dps = 0.0;
    DecisionState dps_low_state;
    dps_low_state.opening_complete = true;
    require(run_decision(w, 10100, dps_low_state, config).skill ==
                Skill::DefendCentral,
            "18s tied with 0 DPS must hold central zone");
    w.derived.recent_dps = 160.0;
    DecisionState dps_high_state;
    dps_high_state.opening_complete = true;
    require(run_decision(w, 10100, dps_high_state, config).skill ==
                Skill::Retreat,
            "18s tied under 160 HP/s continuous DPS must shift utility to "
            "Retreat");

    // (d) 剩余 10 s 打平极低血 (10%)：往返补给(~10.6
    // s)来不及返场，继续死守中央区。
    w.metrics.stage_remain_time_s = 10;
    w.hp_ratio = 0.10;
    w.derived.recent_dps = 0.0;
    DecisionState final_tie_state;
    final_tie_state.opening_complete = true;
    require(run_decision(w, 10100, final_tie_state, config).skill ==
                Skill::DefendCentral,
            "10s tied at 10% HP must hold central since retreat cannot return");
}

void test_reason_follows_winner_and_names()
{
    auto world = normal_world(1000);
    world.enemy_visible = true;
    world.enemy_confirmed = true;
    world.ammo = 0;
    const auto mask = compute_action_mask(world, 1000);
    const auto result = decide(world, mask);
    require(result.skill == Skill::Patrol &&
                result.reason == DecisionReason::DefaultPatrol,
            "masked skill must not contribute a reason");

    world.ammo = 20;
    DecisionConfig config;
    config.pursue_score = config.patrol_score;
    expect_decision(world, Skill::Patrol, DecisionReason::DefaultPatrol,
                    config);
    config.pursue_score = 0;
    config.patrol_score = 0;
    expect_decision(world, Skill::Hold, DecisionReason::NoPositiveScore,
                    config);

    const DecisionReason reasons[] = {DecisionReason::Selected,
                                      DecisionReason::InvalidWorld,
                                      DecisionReason::StaleWorld,
                                      DecisionReason::EmergencyStop,
                                      DecisionReason::MaskedAction,
                                      DecisionReason::DefaultPatrol,
                                      DecisionReason::ConfirmedEnemy,
                                      DecisionReason::LowHp,
                                      DecisionReason::NoPositiveScore,
                                      DecisionReason::RecoveringHp,
                                      DecisionReason::NavigationUnavailable,
                                      DecisionReason::InvalidConfig,
                                      DecisionReason::RecoveryCooldown,
                                      DecisionReason::RecoveryExhausted,
                                      DecisionReason::LifecycleUnknown,
                                      DecisionReason::MatchNotRunning,
                                      DecisionReason::RobotDead,
                                      DecisionReason::RobotWeak,
                                      DecisionReason::OpeningCapturePending,
                                      DecisionReason::CentralZoneUnobserved,
                                      DecisionReason::CentralZoneDefending,
                                      DecisionReason::CentralZoneRecapture,
                                      DecisionReason::RecoverWeakness,
                                      DecisionReason::EndgameHoldCentral,
                                      DecisionReason::HighThreatRetreat,
                                      DecisionReason::ShortPursueActive,
                                      DecisionReason::TunnelBypassed};
    for (const auto reason : reasons) {
        require(std::strcmp(decision_reason_name(reason), "Unknown") != 0,
                "all declared reasons must have diagnostic text");
    }
    require(std::strcmp(decision_reason_name(static_cast<DecisionReason>(999)),
                        "Unknown") == 0,
            "unknown reason must have a diagnostic fallback");
}

void test_elevated_target_blocks_pursue_keeps_fire_and_heavy_type()
{
    // 1. 2027 开局后中央区驻守：高台 42mm 目标（z=0.50 m >= 0.35 m）即使在 2.5
    // m
    //    短追半径内也必须禁止 Pursue（哨兵不上台），但留守 DefendCentral 仍保持
    //    AimPolicy::PreferHeavy42mm + FirePolicy::BurstFull 对高台输出。
    DecisionConfig cfg;
    cfg.opening_enabled = true;
    DecisionState state;
    state.opening_complete = true;

    auto w = normal_world(5000);
    w.central_zone.valid = true;
    w.central_zone.timestamp_ms = 4500;
    w.central_zone.control = ZoneControl::Ally;
    w.central_zone.controlled_by_ally = true;
    w.enemy_visible = true;
    w.enemy_confirmed = true;
    w.target_robot_type = TargetRobotType::Heavy42mm; // 不传 target_robot_id=1
    w.target_goal = NavigationGoal{"map", 7.2, 4.0, 0.0};
    w.target_timestamp_ms = 4950;
    w.target_z_m = 0.50;

    const auto elevated_defend = run_decision(w, 5000, state, cfg);
    require(elevated_defend.skill == Skill::DefendCentral &&
                elevated_defend.aim_policy == AimPolicy::PreferHeavy42mm &&
                elevated_defend.fire_policy == FirePolicy::BurstFull,
            "elevated Heavy42mm target must stay DefendCentral while keeping "
            "PreferHeavy42mm + BurstFull");

    // 2. 伪造 mask 强推 Pursue 追击高台目标，L5-c 安全门必须独立拦截为 Hold。
    ActionMask forged;
    forged.set(Skill::Hold, true);
    forged.set(Skill::Pursue, true);
    const auto clamped_elevated =
        enforce_safety(w, state, forged,
                       {Skill::Pursue, DecisionReason::ShortPursueActive,
                        ChassisMode::FastMove, AimPolicy::PreferHeavy42mm,
                        FirePolicy::BurstFull},
                       5000, cfg);
    require(clamped_elevated.skill == Skill::Hold &&
                clamped_elevated.reason == DecisionReason::MaskedAction,
            "L5-c safety gate must reject forged Pursue on elevated target");

    // 3. 通用模式（opening_enabled=false）同样拦截高台与 NaN z
    // 追击，并保留火控。
    DecisionConfig generic_cfg;
    const auto elevated_patrol = run_decision(w, 5000, generic_cfg);
    require(elevated_patrol.skill == Skill::Patrol &&
                elevated_patrol.aim_policy == AimPolicy::PreferHeavy42mm &&
                elevated_patrol.fire_policy == FirePolicy::BurstFull,
            "generic mode must Patrol instead of Pursue for elevated target "
            "while keeping aim & fire");

    w.target_z_m = std::numeric_limits<double>::quiet_NaN();
    require(!compute_action_mask(w, 5000, generic_cfg).allows(Skill::Pursue),
            "NaN target_z_m must fail-closed block Pursue in action mask");
    require(enforce_safety(w, forged, {Skill::Pursue, DecisionReason::Selected},
                           5000, generic_cfg)
                    .skill == Skill::Hold,
            "NaN target_z_m must fail-closed block forged Pursue in L5-c");
}

} // 匿名命名空间

int main()
{
    try {
        test_patrol_and_iff();
        test_ammo_and_retreat();
        test_fallbacks();
        test_gate_rejects_bypass_and_clamps_channels();
        test_lifecycle_and_weakness_recovery();
        test_2027_dynamic_utility_and_short_pursue();
        test_reason_follows_winner_and_names();
        test_elevated_target_blocks_pursue_keeps_fire_and_heavy_type();
        std::cout << "diesel_decision_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_decision_test: FAIL: " << error.what() << '\n';
        return 1;
    }
}

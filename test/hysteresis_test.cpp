#include "diesel/decision/decision.hpp"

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

WorldSnapshot normal_world()
{
    WorldSnapshot world;
    world.valid = true;
    world.timestamp_ms = 1000;
    world.match_phase = MatchPhase::Running;
    world.robot_life_state = RobotLifeState::Alive;
    world.hp_ratio = 1.0;
    world.ammo = 750;
    world.navigation_available = true;
    world.enemy_visible = true;
    world.enemy_confirmed = true;
    return world;
}

void expect(const Decision &result, Skill skill, DecisionReason reason)
{
    require(result.skill == skill && result.reason == reason,
            "unexpected skill or reason in hysteresis scenario");
}

void test_full_hp_exit_sequence()
{
    auto world = normal_world();
    DecisionState state;
    // 默认配置为 <=30% 进入撤退、回满 100% 再出山。
    const double hp[] = {0.8, 0.30, 0.31, 0.50, 0.90, 1.00, 0.60};
    const Skill skills[] = {Skill::Pursue,  Skill::Retreat, Skill::Retreat,
                            Skill::Retreat, Skill::Retreat, Skill::Pursue,
                            Skill::Pursue};
    const DecisionReason reasons[] = {
        DecisionReason::ConfirmedEnemy, DecisionReason::LowHp,
        DecisionReason::RecoveringHp,   DecisionReason::RecoveringHp,
        DecisionReason::RecoveringHp,   DecisionReason::ConfirmedEnemy,
        DecisionReason::ConfirmedEnemy};
    for (std::size_t i = 0; i < sizeof(hp) / sizeof(hp[0]); ++i) {
        world.hp_ratio = hp[i];
        world.timestamp_ms = 1000 + i;
        expect(run_decision(world, world.timestamp_ms, state), skills[i],
               reasons[i]);
    }
    require(!state.retreat_active,
            "full HP exit threshold must release retreat");
    world.hp_ratio = 0.31;
    expect(run_decision(world, world.timestamp_ms), Skill::Pursue,
           DecisionReason::ConfirmedEnemy);
}

void test_interruptions_preserve_state()
{
    auto world = normal_world();
    DecisionState state;
    world.hp_ratio = 0.2;
    expect(run_decision(world, 1000, state), Skill::Retreat,
           DecisionReason::LowHp);

    // 即使坏数据声称满血，也不能解除之前的撤退锁定。
    world.hp_ratio = 1.0;
    expect(run_decision(world, 1500, state), Skill::Hold,
           DecisionReason::StaleWorld);
    world.emergency_stop = true;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::EmergencyStop);
    world.emergency_stop = false;
    world.valid = false;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::InvalidWorld);
    require(state.retreat_active, "interruptions must preserve the latch");

    world.valid = true;
    world.hp_ratio = 0.4;
    world.navigation_available = false;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::NavigationUnavailable);
    require(state.retreat_active, "navigation loss must preserve the latch");
    world.navigation_available = true;
    expect(run_decision(world, 1000, state), Skill::Retreat,
           DecisionReason::RecoveringHp);
    world.hp_ratio = 1.0;
    expect(run_decision(world, 1000, state), Skill::Pursue,
           DecisionReason::ConfirmedEnemy);
}

void test_bad_data_cannot_enter_retreat()
{
    auto world = normal_world();
    DecisionState state;
    world.hp_ratio = 0.1;
    expect(run_decision(world, 1500, state), Skill::Hold,
           DecisionReason::StaleWorld);
    require(!state.retreat_active, "stale low HP must not activate retreat");
    expect(run_decision(world, 999, state), Skill::Hold,
           DecisionReason::StaleWorld);
    world.hp_ratio = std::numeric_limits<double>::quiet_NaN();
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::InvalidWorld);
    require(!state.retreat_active, "invalid HP must not activate retreat");
}

void test_configuration_and_isolation()
{
    auto world = normal_world();
    DecisionState first;
    DecisionState second;
    DecisionConfig config;
    config.retreat_hp_ratio = 0.2;
    config.retreat_exit_hp_ratio = 0.6;
    world.hp_ratio = 0.2;
    expect(run_decision(world, 1000, first, config), Skill::Retreat,
           DecisionReason::LowHp);
    world.hp_ratio = 0.4;
    expect(run_decision(world, 1000, second, config), Skill::Pursue,
           DecisionReason::ConfirmedEnemy);
    expect(run_decision(world, 1000, first, config), Skill::Retreat,
           DecisionReason::RecoveringHp);

    config.retreat_exit_hp_ratio = config.retreat_hp_ratio;
    expect(run_decision(world, 1000, first, config), Skill::Hold,
           DecisionReason::InvalidConfig);
    require(first.retreat_active, "bad configuration must not reset state");
    const double bad_exits[] = {0.1, 1.1,
                                std::numeric_limits<double>::infinity(),
                                std::numeric_limits<double>::quiet_NaN()};
    for (double value : bad_exits) {
        config.retreat_exit_hp_ratio = value;
        expect(run_decision(world, 1000, first, config), Skill::Hold,
               DecisionReason::InvalidConfig);
    }
    config.retreat_exit_hp_ratio = 0.6;
    config.retreat_hp_ratio = -0.1;
    expect(run_decision(world, 1000, first, config), Skill::Hold,
           DecisionReason::InvalidConfig);
    config.retreat_hp_ratio = std::numeric_limits<double>::quiet_NaN();
    expect(run_decision(world, 1000, first, config), Skill::Hold,
           DecisionReason::InvalidConfig);

    // 扩展配置检查：禁区/隧道/高威胁血线/DPS 阈值非法均必须返回 InvalidConfig。
    DecisionConfig bad_zone = DecisionConfig{};
    bad_zone.enemy_supply_forbidden = RectZone{12.0, 0.0, 9.5, 2.0};
    expect(run_decision(world, 1000, first, bad_zone), Skill::Hold,
           DecisionReason::InvalidConfig);
    bad_zone = DecisionConfig{};
    bad_zone.ally_tunnel_corridor =
        RectZone{std::numeric_limits<double>::quiet_NaN(), 7.0, 4.0, 7.8};
    expect(run_decision(world, 1000, first, bad_zone), Skill::Hold,
           DecisionReason::InvalidConfig);
    bad_zone = DecisionConfig{};
    bad_zone.high_dps_retreat_threshold = 0.0;
    expect(run_decision(world, 1000, first, bad_zone), Skill::Hold,
           DecisionReason::InvalidConfig);
    bad_zone = DecisionConfig{};
    bad_zone.high_threat_retreat_hp_ratio = 1.2;
    expect(run_decision(world, 1000, first, bad_zone), Skill::Hold,
           DecisionReason::InvalidConfig);
    bad_zone = DecisionConfig{};
    bad_zone.elevated_target_z_threshold_m = 0.0;
    expect(run_decision(world, 1000, first, bad_zone), Skill::Hold,
           DecisionReason::InvalidConfig);
    bad_zone = DecisionConfig{};
    bad_zone.min_target_confidence = 1.5;
    expect(run_decision(world, 1000, first, bad_zone), Skill::Hold,
           DecisionReason::InvalidConfig);
    bad_zone = DecisionConfig{};
    bad_zone.max_target_age_ms = 0;
    expect(run_decision(world, 1000, first, bad_zone), Skill::Hold,
           DecisionReason::InvalidConfig);
    first = DecisionState{};
    require(!first.retreat_active, "explicit reset must start a new session");
}

void test_retreat_beats_custom_scores()
{
    auto world = normal_world();
    DecisionState state;
    DecisionConfig config;
    config.retreat_score = 0;
    config.pursue_score = 1000;
    world.hp_ratio = 0.3;
    world.ammo = 0;
    world.navigation_available = false;
    expect(run_decision(world, 1000, state, config), Skill::Hold,
           DecisionReason::NavigationUnavailable);
    require(state.retreat_active, "low HP must latch even without navigation");
    world.hp_ratio = 0.4;
    world.navigation_available = true;
    expect(run_decision(world, 1000, state, config), Skill::Retreat,
           DecisionReason::RecoveringHp);
}

void test_weakness_and_lifecycle_resets()
{
    auto world = normal_world();
    DecisionState state;
    world.hp_ratio = 0.2;
    expect(run_decision(world, 1000, state), Skill::Retreat,
           DecisionReason::LowHp);
    require(state.retreat_active, "low HP must activate retreat latch");

    world.robot_life_state = RobotLifeState::Dead;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::RobotDead);
    require(!state.retreat_active,
            "death must clear behavior latches from the previous life");

    // 复活虚弱 -> 顶无敌冲补给区；刷卡转 Alive 但仅 60% 血时须继续回满再出山。
    world.robot_life_state = RobotLifeState::Weak;
    world.hp_ratio = 0.2;
    expect(run_decision(world, 1000, state), Skill::RecoverWeakness,
           DecisionReason::RecoverWeakness);
    require(state.weakness_recovery_active,
            "weakness must latch full-HP supply recovery");

    world.robot_life_state = RobotLifeState::Alive;
    world.hp_ratio = 0.6;
    expect(run_decision(world, 1000, state), Skill::RecoverWeakness,
           DecisionReason::RecoverWeakness);

    world.hp_ratio = 1.0;
    expect(run_decision(world, 1000, state), Skill::Pursue,
           DecisionReason::ConfirmedEnemy);
    require(!state.weakness_recovery_active,
            "full HP must clear weakness recovery latch");

    world.match_phase = MatchPhase::Ended;
    expect(run_decision(world, 1000, state), Skill::Hold,
           DecisionReason::MatchNotRunning);
    require(!state.retreat_active && !state.weakness_recovery_active,
            "leaving the running phase must clear latches");
}

void test_buffer_energy_hysteresis_and_heavy_suppression()
{
    auto world = normal_world();
    world.ammo = 400;
    world.hardware.power_heat_valid = true;
    world.hardware.power_heat_timestamp_ms = 1000;
    world.hardware.shooter_heat = 50;
    world.hardware.shooter_heat_limit = 260;

    DecisionState state;
    DecisionConfig cfg;

    // 1. 低于 25 J 进入节能滞回，回升到 28 J 保持节能不抖动，>= 32 J
    // 恢复小陀螺；若在滞回带内刚遭 42mm 重击则优先释放滞回保小陀螺生存。
    world.hardware.buffer_energy_j = 20;
    auto d = run_decision(world, 1000, state, cfg);
    require(d.chassis_mode == ChassisMode::EcoSave && state.eco_save_active,
            "buffer energy < 25 J must enter EcoSave hysteresis");

    world.hardware.buffer_energy_j = 28;
    d = run_decision(world, 1000, state, cfg);
    require(d.chassis_mode == ChassisMode::EcoSave && state.eco_save_active,
            "buffer energy 28 J inside band must stay in EcoSave");

    world.hardware.buffer_energy_j = 32;
    d = run_decision(world, 1000, state, cfg);
    require(d.chassis_mode == ChassisMode::SpinVariable &&
                !state.eco_save_active,
            "buffer energy >= 32 J must release EcoSave back to SpinVariable");

    world.hardware.buffer_energy_j = 20;
    (void)run_decision(world, 1000, state, cfg);
    world.emergency_stop = true;
    (void)run_decision(world, 1000, state, cfg);
    require(!state.eco_save_active,
            "emergency stop must clear stale eco_save_active latch");
    world.emergency_stop = false;

    world.hardware.buffer_energy_j = 20;
    (void)run_decision(world, 1000, state, cfg);
    (void)run_decision(world, 1600, state, cfg);
    require(!state.eco_save_active,
            "stale world must clear stale eco_save_active latch");

    world.hardware.buffer_energy_j = 20;
    (void)run_decision(world, 1000, state, cfg);
    world.valid = false;
    (void)run_decision(world, 1000, state, cfg);
    require(!state.eco_save_active,
            "invalid world must clear stale eco_save_active latch");
    world.valid = true;

    world.hardware.buffer_energy_j = 20;
    (void)run_decision(world, 1000, state, cfg);
    world.hardware.buffer_energy_j = 28;
    world.derived.heavy_hit_recent = true;
    d = run_decision(world, 1000, state, cfg);
    require(!state.eco_save_active &&
                d.chassis_mode == ChassisMode::SpinVariable,
            "recent 42mm hit above hard floor must release EcoSave hysteresis");
    world.derived.heavy_hit_recent = false;

    // 2. 开局出隧道后必须解除禁陀螺：洞内与 X 方向入口缓冲带保持
    // AlignStraight，
    //    但高地南侧 (y < 7.05) 不应被误锁，驶出洞进中央区切 SpinVariable。
    DecisionConfig open_cfg = cfg;
    open_cfg.opening_enabled = true;
    DecisionState open_state;
    WorldSnapshot open_w = normal_world();
    open_w.pose_valid = true;
    open_w.pose_timestamp_ms = 1000;
    open_w.robot_pose = NavigationGoal{"map", 3.5, 7.45, 0.0};
    open_w.derived.in_tunnel_corridor = true;
    const auto in_tun = run_decision(open_w, 1000, open_state, open_cfg);
    require(in_tun.skill == Skill::OpeningCapture &&
                in_tun.chassis_mode == ChassisMode::AlignStraight,
            "OpeningCapture inside tunnel must enforce AlignStraight");

    // 仅沿 X 方向外扩 0.35 m：(2.70, 7.46) 对正入口锁直行；(3.50, 6.80)
    // 在高地南侧不误锁。
    open_w.derived.in_tunnel_corridor = false;
    open_w.robot_pose = NavigationGoal{"map", 2.70, 7.46, 0.0};
    require(run_decision(open_w, 1000, open_state, open_cfg).chassis_mode ==
                ChassisMode::AlignStraight,
            "X-axis tunnel approach must align straight");
    open_w.robot_pose = NavigationGoal{"map", 3.50, 6.80, 0.0};
    open_w.enemy_visible = false;
    open_w.enemy_confirmed = false;
    require(run_decision(open_w, 1000, open_state, open_cfg).chassis_mode ==
                ChassisMode::FastMove,
            "south of highland outside tunnel Y range must not lock "
            "AlignStraight");
    open_w.enemy_visible = true;
    open_w.enemy_confirmed = true;

    open_w.derived.in_tunnel_corridor = false;
    open_w.robot_pose = NavigationGoal{"map", 6.0, 4.0, 0.0};
    open_w.hardware.rfid_valid = true;
    open_w.hardware.rfid_timestamp_ms = 1000;
    open_w.hardware.rfid_central_zone = true;
    const auto in_zone = run_decision(open_w, 1000, open_state, open_cfg);
    require(in_zone.skill == Skill::OpeningCapture &&
                in_zone.chassis_mode == ChassisMode::SpinVariable,
            "OpeningCapture after exiting tunnel into central zone must spin");

    // 3. 1
    // 号重装压制：弹量充裕（>200）时全力集火，低弹量切节流，近热红线强制停火。
    world.target_robot_id = 1;
    d = run_decision(world, 1000, state, cfg);
    require(d.fire_policy == FirePolicy::BurstFull,
            "ample ammo against heavy 42mm robot must burst full");

    world.ammo = 150;
    d = run_decision(world, 1000, state, cfg);
    require(d.fire_policy == FirePolicy::Conserve,
            "low ammo against heavy robot must conserve");

    world.ammo = 400;
    world.hardware.shooter_heat = 230;
    d = run_decision(world, 1000, state, cfg);
    require(d.fire_policy == FirePolicy::HoldFire,
            "heat above soft margin must clamp BurstFull to HoldFire");
}

} // 匿名命名空间

int main()
{
    try {
        test_full_hp_exit_sequence();
        test_interruptions_preserve_state();
        test_bad_data_cannot_enter_retreat();
        test_configuration_and_isolation();
        test_retreat_beats_custom_scores();
        test_weakness_and_lifecycle_resets();
        test_buffer_energy_hysteresis_and_heavy_suppression();
        std::cout << "diesel_hysteresis_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_hysteresis_test: FAIL: " << error.what() << '\n';
        return 1;
    }
}

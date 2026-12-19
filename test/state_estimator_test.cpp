#include "diesel/decision/state_estimator.hpp"

#include <cmath>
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

bool near(double a, double b, double eps = 1e-6)
{
    return std::fabs(a - b) <= eps;
}

WorldSnapshot base_world(std::uint64_t now_ms)
{
    WorldSnapshot w;
    w.valid = true;
    w.timestamp_ms = now_ms;
    w.match_phase = MatchPhase::Running;
    w.robot_life_state = RobotLifeState::Alive;
    w.hp_ratio = 1.0;
    w.ammo = 750;
    w.navigation_available = true;
    w.hardware.robot_id = 7;
    w.hardware.status_valid = true;
    w.hardware.status_timestamp_ms = now_ms;
    w.hardware.current_hp = 400;
    w.hardware.max_hp = 400;
    w.hardware.shooter_power_on = true;
    return w;
}

void test_team_mirroring()
{
    require(team_side_from_robot_id(7) == TeamSide::Red,
            "robot_id 7 must be Red sentry");
    require(team_side_from_robot_id(107) == TeamSide::Blue,
            "robot_id 107 must be Blue sentry");
    require(team_side_from_robot_id(3) == TeamSide::Unknown,
            "non-sentry id must remain Unknown");

    const NavigationGoal red_entry{"map", 3.0, 7.46, 0.0};
    const NavigationGoal blue_entry =
        from_canonical_pose(red_entry, TeamSide::Blue, 12.0, 8.0);
    require(near(blue_entry.x, 9.0) && near(blue_entry.y, 0.54) &&
                near(std::fabs(blue_entry.yaw), 3.14159265358979323846, 1e-5),
            "blue pose must be 180-degree symmetric around (6,4)");

    const NavigationGoal round_trip =
        to_canonical_pose(blue_entry, TeamSide::Blue, 12.0, 8.0);
    require(near(round_trip.x, red_entry.x) &&
                near(round_trip.y, red_entry.y) &&
                near(round_trip.yaw, red_entry.yaw, 1e-5),
            "mirror transform must be self-inverse");

    const RectZone upper_tunnel{3.00, 7.05, 4.00, 7.87};
    const RectZone lower_tunnel = mirror_rect_180(upper_tunnel, 12.0, 8.0);
    require(near(lower_tunnel.min_x, 8.00) && near(lower_tunnel.max_x, 9.00) &&
                near(lower_tunnel.min_y, 0.13) &&
                near(lower_tunnel.max_y, 0.95),
            "mirrored upper tunnel must align with lower tunnel");
}

void test_weakness_lifecycle()
{
    StateEstimator estimator;
    DecisionConfig config;

    auto w = base_world(1000);
    estimator.update(w, 1000, config);
    require(w.robot_life_state == RobotLifeState::Alive &&
                !estimator.weakness_latched(),
            "healthy robot must be Alive");

    // 阵亡：血量归零。
    w = base_world(2000);
    w.hardware.current_hp = 0;
    w.hardware.shooter_power_on = false;
    estimator.update(w, 2000, config);
    require(w.robot_life_state == RobotLifeState::Dead,
            "zero HP must transition to Dead");

    // 读条复活：恢复 20% = 80 HP，发射机构锁定 -> 进入虚弱 + 30s 无敌。
    w = base_world(7000);
    w.hardware.current_hp = 80;
    w.hardware.shooter_power_on = false;
    estimator.update(w, 7000, config);
    require(w.robot_life_state == RobotLifeState::Weak &&
                estimator.weakness_latched() &&
                w.derived.weakness_invincible_remain_ms == 30000,
            "respawn must latch Weak with 30s invincibility");

    // 经过 5 秒仍在路上，即使血量波动也不能仅凭血量解除虚弱。
    w = base_world(12000);
    w.hardware.current_hp = 120;
    w.hardware.shooter_power_on = false;
    estimator.update(w, 12000, config);
    require(w.robot_life_state == RobotLifeState::Weak &&
                w.derived.weakness_invincible_remain_ms == 25000,
            "weakness must remain latched without supply RFID");

    // 到达己方补给区扫卡且发射机构解锁 -> 解除虚弱。
    w = base_world(15000);
    w.hardware.current_hp = 180;
    w.hardware.shooter_power_on = true;
    w.hardware.rfid_valid = true;
    w.hardware.rfid_timestamp_ms = 14800;
    w.hardware.rfid_ally_supply = true;
    estimator.update(w, 15000, config);
    require(w.robot_life_state == RobotLifeState::Alive &&
                !estimator.weakness_latched() &&
                w.derived.weakness_invincible_remain_ms == 0,
            "ally supply RFID with shooter unlock must clear Weak");
}

void test_explicit_dead_stays_fail_closed_against_lagged_hp()
{
    StateEstimator estimator;
    DecisionConfig config;

    auto w = base_world(2000);
    estimator.update(w, 2000, config);
    require(w.robot_life_state == RobotLifeState::Alive,
            "initial frame must be Alive");

    // 显式状态先报 Dead（0.0 HP），但 10 Hz 0x0201 仍滞后携带 50 ms 前的非零
    // HP： 不得被滞后硬件血量覆写成 Alive。
    w = base_world(2050);
    w.robot_life_state = RobotLifeState::Dead;
    w.hp_ratio = 0.0;
    w.hardware.status_timestamp_ms = 2000;
    w.hardware.current_hp = 30;
    estimator.update(w, 2050, config);
    require(w.robot_life_state == RobotLifeState::Dead && near(w.hp_ratio, 0.0),
            "explicit Dead must not be resurrected by lagged 10 Hz HP");

    // 随后 0x0201 同步到 0 HP，保持 Dead；读条复活 80 HP 锁枪进入 Weak + 30s
    // 无敌。
    w = base_world(2100);
    w.robot_life_state = RobotLifeState::Dead;
    w.hp_ratio = 0.0;
    w.hardware.current_hp = 0;
    w.hardware.shooter_power_on = false;
    estimator.update(w, 2100, config);
    require(w.robot_life_state == RobotLifeState::Dead,
            "zero 0x0201 HP must keep Dead");

    w = base_world(12000);
    w.robot_life_state = RobotLifeState::Alive;
    w.hardware.current_hp = 80;
    w.hardware.shooter_power_on = false;
    estimator.update(w, 12000, config);
    require(w.robot_life_state == RobotLifeState::Weak &&
                w.derived.weakness_invincible_remain_ms == 30000,
            "respawn after lagged-HP death must transition cleanly to Weak");
}

void test_central_progress_estimator()
{
    StateEstimator estimator;
    DecisionConfig config;

    // 1 Hz 裁判包在 1500 ms 延迟内仍应视为新鲜，不被旧 250 ms 超时误杀。
    auto w = base_world(1000);
    w.central_zone.valid = true;
    w.central_zone.timestamp_ms = 0;
    w.central_zone.activation = ZoneActivation::Ally;
    w.central_zone.control = ZoneControl::Neutral;
    require(central_zone_usable(w.central_zone, 1000, config.max_event_age_ms),
            "1 Hz event_data at 1000ms age must remain usable");
    estimator.update(w, 1000, config);
    require(w.central_zone.ally_progress == 0,
            "first sample establishes time baseline");

    // 连续 3 秒仅己方激活 -> 进度推算到 3。
    w = base_world(4000);
    w.central_zone.valid = true;
    w.central_zone.timestamp_ms = 3500;
    w.central_zone.activation = ZoneActivation::Ally;
    w.central_zone.control = ZoneControl::Neutral;
    estimator.update(w, 4000, config);
    require(w.central_zone.ally_progress == 3,
            "3s ally activation must advance estimated progress to 3");

    // 双方同时激活 2 秒 -> 进度暂停。
    w = base_world(6000);
    w.central_zone.valid = true;
    w.central_zone.timestamp_ms = 5500;
    w.central_zone.activation = ZoneActivation::Both;
    w.central_zone.control = ZoneControl::Neutral;
    estimator.update(w, 6000, config);
    require(w.central_zone.ally_progress == 3,
            "contested zone must pause progress");

    // 裁判确认己方控制 -> 硬校准进度为 5。
    w = base_world(8000);
    w.central_zone.valid = true;
    w.central_zone.timestamp_ms = 7500;
    w.central_zone.activation = ZoneActivation::Ally;
    w.central_zone.control = ZoneControl::Ally;
    estimator.update(w, 8000, config);
    require(w.central_zone.ally_progress == 5 &&
                w.central_zone.controlled_by_ally,
            "ally control must calibrate progress to 5");

    // 双方均离开控制区 2 秒 -> 非中立状态每秒衰减 1，降至 3。
    w = base_world(10000);
    w.central_zone.valid = true;
    w.central_zone.timestamp_ms = 9500;
    w.central_zone.activation = ZoneActivation::None;
    w.central_zone.control = ZoneControl::Ally;
    estimator.update(w, 10000, config);
    require(w.central_zone.ally_progress == 3,
            "unoccupied non-neutral zone must decay at 1/s");
}

void test_hurt_dps_and_tunnel_detection()
{
    StateEstimator estimator;
    DecisionConfig config;

    // 重装 42mm 打击（200 HP）且重复帧按 hit_sequence 去重。
    auto w = base_world(5000);
    w.last_hurt = {true, 4900, 2, 0, 10, 200};
    estimator.update(w, 5000, config);
    require(w.derived.under_fire && w.derived.heavy_hit_recent &&
                near(w.derived.recent_dps, 100.0) &&
                w.derived.last_hurt_armor_id == 2,
            "42mm hit must trigger heavy_hit_recent and 100 HP/s DPS");

    // 同一序号重复投递不累加；ROS 时间戳抖动(+1 ms/+50 ms)同样不得重复累计。
    estimator.update(w, 5100, config);
    require(near(w.derived.recent_dps, 100.0),
            "duplicate hit_sequence must not double-count DPS");
    w.last_hurt.timestamp_ms = 4901;
    estimator.update(w, 5150, config);
    w.last_hurt.timestamp_ms = 4950;
    estimator.update(w, 5200, config);
    require(
        near(w.derived.recent_dps, 100.0),
        "timestamp jitter on same non-zero hit_sequence must not inflate DPS");

    // 兼容无序号旧上游（hit_sequence == 0）：严格递增时间戳仍按新受击统计。
    StateEstimator legacy_estimator;
    auto lw = base_world(5000);
    lw.last_hurt = {true, 4900, 1, 0, 0, 40};
    legacy_estimator.update(lw, 5000, config);
    require(near(lw.derived.recent_dps, 20.0),
            "legacy zero-sequence first hit must be counted");
    lw.last_hurt = {true, 5050, 1, 0, 0, 40};
    legacy_estimator.update(lw, 5100, config);
    require(near(lw.derived.recent_dps, 40.0),
            "legacy zero-sequence hit with newer timestamp must be counted");

    // NaN 位姿不得通过有限检查并必须关闭隧道标记。
    auto nw = base_world(5200);
    nw.pose_valid = true;
    nw.pose_timestamp_ms = 5150;
    nw.robot_pose = NavigationGoal{
        "map", std::numeric_limits<double>::quiet_NaN(), 7.5, 0.0};
    estimator.update(nw, 5200, config);
    require(!nw.derived.in_tunnel_corridor &&
                !pose_usable(nw, 5200, config.max_pose_age_ms),
            "NaN pose must not pass pose_usable or mark tunnel corridor");

    // 0x0201 满血上限为 0 时必须置 NaN 由安全门 fail-closed。
    StateEstimator corrupt_hp_est;
    auto cw = base_world(6000);
    cw.hardware.current_hp = 80;
    cw.hardware.max_hp = 0;
    corrupt_hp_est.update(cw, 6000, config);
    require(std::isnan(cw.hp_ratio),
            "nonzero HP with max_hp == 0 must mark hp_ratio NaN fail-closed");

    // 虚弱锁存期间若 0x0201 短暂丢包且上游误填 Alive，未扫己方补给卡时仍保持
    // Weak。
    StateEstimator dropout_est;
    auto dw = base_world(7000);
    dw.hardware.current_hp = 0;
    dropout_est.update(dw, 7000, config);
    dw = base_world(8000);
    dw.hardware.current_hp = 80;
    dw.hardware.shooter_power_on = false;
    dropout_est.update(dw, 8000, config);
    require(dropout_est.weakness_latched(),
            "respawn must latch weakness before 0x0201 dropout check");
    dw = base_world(8500);
    dw.hardware.status_valid = false;
    dw.robot_life_state = RobotLifeState::Alive;
    dropout_est.update(dw, 8500, config);
    require(dw.robot_life_state == RobotLifeState::Weak &&
                dropout_est.weakness_latched(),
            "0x0201 dropout without supply RFID must keep latched Weak");

    // 仅使用原型高层生命状态（从未提供 0x0201 硬件流）时，Weak -> Alive
    // 必须正常解除虚弱锁存以兼容 mock/smoke 上游。
    StateEstimator proto_est;
    auto pw = base_world(9000);
    pw.hardware.status_valid = false;
    pw.robot_life_state = RobotLifeState::Weak;
    proto_est.update(pw, 9000, config);
    require(proto_est.weakness_latched() &&
                pw.robot_life_state == RobotLifeState::Weak,
            "prototype Weak must latch weakness");
    pw = base_world(9050);
    pw.hardware.status_valid = false;
    pw.robot_life_state = RobotLifeState::Alive;
    proto_est.update(pw, 9050, config);
    require(!proto_est.weakness_latched() &&
                pw.robot_life_state == RobotLifeState::Alive,
            "prototype Weak -> Alive without 0x0201 history must release Weak");

    // 蓝方位于下隧道 (8.5, 0.54) 镜像到红方上隧道 (3.5, 7.46) ->
    // 识别为隧道走廊。
    w = base_world(5200);
    w.hardware.robot_id = 107;
    w.pose_valid = true;
    w.pose_timestamp_ms = 5150;
    w.robot_pose = NavigationGoal{"map", 8.5, 0.54, 3.14};
    w.hardware.buff_valid = true;
    w.hardware.buff_timestamp_ms = 5000;
    w.hardware.cooling_buff = 15;
    estimator.update(w, 5200, config);
    require(w.hardware.team_side == TeamSide::Blue &&
                w.derived.in_tunnel_corridor &&
                w.derived.has_tunnel_cooling_buff,
            "blue sentry in lower tunnel must detect tunnel corridor and buff");
}

void test_structured_vision_local_iff_heavy_and_elevation()
{
    StateEstimator estimator;
    DecisionConfig config;

    // 1. 红哨兵 (7) 锁定蓝方 42mm 重装（Tracking + 置信度达标 + map 系 +
    // 地面层）：
    //    本地 IFF 推导 enemy_confirmed=true 且识别 target_is_heavy_42mm。
    auto w = base_world(3000);
    w.target_structured_valid = true;
    w.target_armor_color = TargetArmorColor::Blue;
    w.target_robot_type = TargetRobotType::Heavy42mm;
    w.target_track_state = TargetTrackState::Tracking;
    w.target_goal = NavigationGoal{"map", 7.2, 4.0, 0.0};
    w.target_timestamp_ms = 2920;
    w.target_z_m = 0.10;
    w.target_confidence = 0.85;
    estimator.update(w, 3000, config);
    require(w.enemy_visible && w.enemy_confirmed &&
                w.derived.target_is_heavy_42mm &&
                !w.derived.target_on_elevated_platform,
            "red sentry tracking blue heavy42mm on ground must confirm enemy");

    // 2. 蓝哨兵 (107) 锁定红方高台步兵（z = 0.55 m >= 0.35 m）：
    //    本地 IFF 确认敌方并标记 target_on_elevated_platform=true。
    auto bw = base_world(3100);
    bw.hardware.robot_id = 107;
    bw.target_structured_valid = true;
    bw.target_armor_color = TargetArmorColor::Red;
    bw.target_robot_type = TargetRobotType::Infantry;
    bw.target_track_state = TargetTrackState::Tracking;
    bw.target_goal = NavigationGoal{"map", 4.8, 4.0, 0.0};
    bw.target_timestamp_ms = 3050;
    bw.target_z_m = 0.55;
    bw.target_confidence = 0.90;
    estimator.update(bw, 3100, config);
    require(bw.enemy_visible && bw.enemy_confirmed &&
                !bw.derived.target_is_heavy_42mm &&
                bw.derived.target_on_elevated_platform,
            "blue sentry tracking elevated red target must confirm & mark "
            "elevated");

    // 3. 各种 fail-closed 场景必须清除历史残留 enemy_confirmed：
    // (a) 未知颜色 (0)；(b) 友军颜色；(c) Detecting / TempLost / Lost；
    // (d) 低置信度 / NaN 置信度；(e) 过期时间戳；(f) 非 map 坐标系；(g) NaN z；
    // (h) 本机未知阵营。
    auto make_pre_confirmed = [&]() {
        auto s = base_world(4000);
        s.enemy_visible = true;
        s.enemy_confirmed = true;
        s.target_structured_valid = true;
        s.target_armor_color = TargetArmorColor::Blue;
        s.target_robot_type = TargetRobotType::Infantry;
        s.target_track_state = TargetTrackState::Tracking;
        s.target_goal = NavigationGoal{"map", 7.0, 4.0, 0.0};
        s.target_timestamp_ms = 3950;
        s.target_z_m = 0.05;
        s.target_confidence = 0.90;
        return s;
    };

    auto s_unknown = make_pre_confirmed();
    s_unknown.target_armor_color = TargetArmorColor::Unknown;
    estimator.update(s_unknown, 4000, config);
    require(!s_unknown.enemy_visible && !s_unknown.enemy_confirmed,
            "Unknown armor color must fail-closed");

    auto s_friendly = make_pre_confirmed();
    s_friendly.target_armor_color = TargetArmorColor::Red;
    estimator.update(s_friendly, 4000, config);
    require(!s_friendly.enemy_visible && !s_friendly.enemy_confirmed,
            "friendly armor color must fail-closed");

    auto s_detecting = make_pre_confirmed();
    s_detecting.target_track_state = TargetTrackState::Detecting;
    estimator.update(s_detecting, 4000, config);
    require(s_detecting.enemy_visible && !s_detecting.enemy_confirmed,
            "Detecting track state must be visible but not confirmed");

    auto s_templost = make_pre_confirmed();
    s_templost.target_track_state = TargetTrackState::TempLost;
    estimator.update(s_templost, 4000, config);
    require(s_templost.enemy_visible && !s_templost.enemy_confirmed,
            "TempLost track state must not confirm enemy");

    auto s_lost = make_pre_confirmed();
    s_lost.target_track_state = TargetTrackState::Lost;
    estimator.update(s_lost, 4000, config);
    require(!s_lost.enemy_visible && !s_lost.enemy_confirmed,
            "Lost track state must clear both visible and confirmed");

    auto s_low_conf = make_pre_confirmed();
    s_low_conf.target_confidence = 0.49;
    estimator.update(s_low_conf, 4000, config);
    require(s_low_conf.enemy_visible && !s_low_conf.enemy_confirmed,
            "confidence below threshold must not confirm enemy");

    auto s_nan_conf = make_pre_confirmed();
    s_nan_conf.target_confidence = std::numeric_limits<double>::quiet_NaN();
    estimator.update(s_nan_conf, 4000, config);
    require(!s_nan_conf.enemy_confirmed, "NaN confidence must fail-closed");

    auto s_stale = make_pre_confirmed();
    s_stale.target_timestamp_ms = 3700; // 300 ms > 250 ms
    estimator.update(s_stale, 4000, config);
    require(!s_stale.enemy_visible && !s_stale.enemy_confirmed,
            "stale structured target beyond 250ms must fail-closed");

    auto s_bad_frame = make_pre_confirmed();
    s_bad_frame.target_goal->frame_id = "camera_optical_frame";
    estimator.update(s_bad_frame, 4000, config);
    require(!s_bad_frame.enemy_visible && !s_bad_frame.enemy_confirmed,
            "non-map frame target must fail-closed");

    auto s_nan_z = make_pre_confirmed();
    s_nan_z.target_z_m = std::numeric_limits<double>::quiet_NaN();
    estimator.update(s_nan_z, 4000, config);
    require(!s_nan_z.enemy_visible && !s_nan_z.enemy_confirmed,
            "NaN target_z_m in structured mode must fail-closed");

    auto s_unknown_self = make_pre_confirmed();
    s_unknown_self.hardware.robot_id = 0;
    s_unknown_self.hardware.team_side = TeamSide::Unknown;
    estimator.update(s_unknown_self, 4000, config);
    require(!s_unknown_self.enemy_visible && !s_unknown_self.enemy_confirmed,
            "Unknown self team_side must fail-closed local IFF");

    // 4. 向后兼容：target_structured_valid=false 时保留既有 enemy_confirmed
    // 语义。
    auto legacy = base_world(4100);
    legacy.enemy_visible = true;
    legacy.enemy_confirmed = true;
    legacy.target_robot_id = 1;
    estimator.update(legacy, 4100, config);
    require(legacy.enemy_visible && legacy.enemy_confirmed &&
                legacy.derived.target_is_heavy_42mm,
            "legacy unstructured snapshot must remain backward compatible");
}

} // 匿名命名空间

int main()
{
    try {
        test_team_mirroring();
        test_weakness_lifecycle();
        test_explicit_dead_stays_fail_closed_against_lagged_hp();
        test_central_progress_estimator();
        test_hurt_dps_and_tunnel_detection();
        test_structured_vision_local_iff_heavy_and_elevation();
        std::cout << "diesel_state_estimator_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_state_estimator_test: FAIL: " << error.what()
                  << '\n';
        return 1;
    }
}

#include "diesel/decision/battle_sim.hpp"
#include "diesel/decision/trace_logger.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using namespace diesel::decision;

namespace {

void require(bool condition, const char *message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void test_jsonl_format_and_escaping()
{
    DecisionTraceEntry e;
    e.now_ms = 2500;
    e.world_stamp_ms = 2400;
    e.central_zone_stamp_ms = 2000;
    e.pose_stamp_ms = 2450;
    e.world.valid = true;
    e.world.match_phase = MatchPhase::Running;
    e.world.robot_life_state = RobotLifeState::Alive;
    e.world.hp_ratio = std::numeric_limits<double>::quiet_NaN();
    e.world.hardware.team_side = TeamSide::Red;
    e.world.central_zone.valid = true;
    e.world.pose_valid = true;
    e.mask.set(Skill::Hold, true);
    e.mask.set(Skill::DefendCentral, true);
    e.candidate = {Skill::DefendCentral, DecisionReason::CentralZoneDefending,
                   ChassisMode::SpinVariable, AimPolicy::PreferHeavy42mm,
                   FirePolicy::Conserve};
    e.dispatched = e.candidate;
    e.execution_phase = "Running";
    e.execution_detail = "quoted\"line\nbreak\\ok";

    const std::string line = format_trace_jsonl(e);
    require(line.front() == '{' && line.back() == '}',
            "JSONL line must be wrapped in braces");
    require(line.find('\n') == std::string::npos,
            "JSONL line must not contain unescaped newlines");
    require(line.find("\"hp_ratio\":null") != std::string::npos,
            "NaN floating point must serialize as JSON null");
    require(line.find("quoted\\\"line\\nbreak\\\\ok") != std::string::npos,
            "special characters must be JSON-escaped");
    require(line.find("\"world_age_ms\":100") != std::string::npos &&
                line.find("\"zone_age_ms\":500") != std::string::npos &&
                line.find("\"pose_age_ms\":50") != std::string::npos,
            "channel ages must match now_ms minus source timestamps");
    require(line.find("\"mask\":[\"Hold\",\"DefendCentral\"]") !=
                std::string::npos,
            "mask must list allowed skill names");
}

void test_disabled_logger_is_noop()
{
    DecisionTraceLogger logger;
    require(!logger.is_open(), "empty path logger must stay closed");
    DecisionTraceEntry e;
    require(!logger.write(e) && logger.written_count() == 0,
            "closed logger write must be no-op");
}

void test_battle_sim_trace_and_replay_determinism()
{
    const auto temp_dir = std::filesystem::temp_directory_path();
    const auto path_a = temp_dir / "diesel_decision_trace_a.jsonl";
    const auto path_b = temp_dir / "diesel_decision_trace_b.jsonl";

    BattleSimulator sim;
    BattleSimConfig cfg;
    cfg.seed = 202777;
    cfg.match_duration_s = 20;
    cfg.scenario = SimScenarioKind::StandardMatch;

    auto record_to = [&](const std::filesystem::path &path) {
        DecisionTraceLogger logger(path.string());
        require(logger.is_open(), "trace file must open cleanly");
        const auto metrics = sim.run(cfg, [&](const SimTickRecord &rec) {
            DecisionTraceEntry entry;
            entry.now_ms = rec.now_ms;
            entry.world_stamp_ms = rec.world.timestamp_ms;
            entry.central_zone_stamp_ms = rec.world.central_zone.timestamp_ms;
            entry.pose_stamp_ms = rec.world.pose_timestamp_ms;
            entry.world = rec.world;
            entry.mask = rec.mask;
            entry.candidate = rec.decision;
            entry.dispatched = rec.decision;
            entry.state = rec.state;
            require(logger.write(entry), "trace write must succeed");
        });
        logger.close();
        require(logger.written_count() == metrics.total_ticks,
                "trace line count must match total simulation ticks");
    };

    record_to(path_a);
    record_to(path_b);

    auto read_all = [](const std::filesystem::path &path) {
        std::ifstream in(path);
        std::vector<std::string> lines;
        std::string line;
        while (std::getline(in, line)) {
            lines.push_back(line);
        }
        return lines;
    };

    const auto lines_a = read_all(path_a);
    const auto lines_b = read_all(path_b);
    std::filesystem::remove(path_a);
    std::filesystem::remove(path_b);

    require(!lines_a.empty() && lines_a == lines_b,
            "replayed simulation trace must be byte-for-byte deterministic");
    // 校验每条 JSONL 的关键时间与结构字段完整、单调递增。
    std::uint64_t prev_now = 0;
    for (std::size_t i = 0; i < lines_a.size(); ++i) {
        const auto &line = lines_a[i];
        const auto pos = line.find("\"now_ms\":");
        require(pos != std::string::npos, "JSONL line missing now_ms");
        const std::uint64_t cur_now = std::stoull(line.substr(pos + 9));
        require(i == 0 || cur_now > prev_now,
                "JSONL now_ms must be strictly monotonic");
        prev_now = cur_now;
        require(line.find("\"dispatch\":{") != std::string::npos,
                "JSONL line missing dispatch object");
    }
}

std::string extract_json_string(const std::string &json, const std::string &key,
                                std::size_t start_pos = 0)
{
    const std::string needle = "\"" + key + "\":\"";
    const auto p = json.find(needle, start_pos);
    require(p != std::string::npos, "missing string key in JSONL");
    const auto v_start = p + needle.size();
    const auto v_end = json.find('"', v_start);
    require(v_end != std::string::npos, "unterminated string in JSONL");
    return json.substr(v_start, v_end - v_start);
}

bool extract_json_bool(const std::string &json, const std::string &key,
                       std::size_t start_pos = 0)
{
    const std::string needle = "\"" + key + "\":";
    const auto p = json.find(needle, start_pos);
    require(p != std::string::npos, "missing bool key in JSONL");
    return json.compare(p + needle.size(), 4, "true") == 0;
}

double extract_json_number(const std::string &json, const std::string &key,
                           std::size_t start_pos = 0)
{
    const std::string needle = "\"" + key + "\":";
    const auto p = json.find(needle, start_pos);
    require(p != std::string::npos, "missing numeric key in JSONL");
    return std::stod(json.substr(p + needle.size()));
}

void test_jsonl_disk_parse_and_offline_decision_replay()
{
    const auto temp_dir = std::filesystem::temp_directory_path();
    const auto trace_path = temp_dir / "diesel_offline_replay.jsonl";

    DecisionConfig cfg;
    cfg.opening_enabled = true;

    // 1. 录制 4 个典型状态帧（正常驻守、低血撤退、复活虚弱、急停）并写入
    // JSONL。
    DecisionState rec_state;
    rec_state.opening_complete = true;
    {
        DecisionTraceLogger logger(trace_path.string());
        require(logger.is_open(), "offline replay trace file must open");

        auto make_frame = [](std::uint64_t t, RobotLifeState life, double hp,
                             bool estop, bool enemy_ok) {
            WorldSnapshot w;
            w.valid = true;
            w.timestamp_ms = t - 50;
            w.match_phase = MatchPhase::Running;
            w.robot_life_state = life;
            w.hp_ratio = hp;
            w.ammo = 500;
            w.navigation_available = true;
            w.emergency_stop = estop;
            w.enemy_visible = enemy_ok;
            w.enemy_confirmed = enemy_ok;
            w.hardware.team_side = TeamSide::Red;
            w.hardware.power_heat_valid = true;
            w.hardware.power_heat_timestamp_ms = t - 50;
            w.hardware.buffer_energy_j = 55;
            w.hardware.shooter_heat = 20;
            w.hardware.shooter_heat_limit = 260;
            w.central_zone.valid = true;
            w.central_zone.timestamp_ms = t - 200;
            w.central_zone.control = ZoneControl::Ally;
            w.central_zone.controlled_by_ally = true;
            return w;
        };

        const WorldSnapshot frames[] = {
            make_frame(1000, RobotLifeState::Alive, 0.90, false, false),
            make_frame(1050, RobotLifeState::Alive, 0.20, false, false),
            make_frame(1100, RobotLifeState::Weak, 0.20, false, false),
            make_frame(1150, RobotLifeState::Alive, 1.00, true, false),
        };
        for (const auto &w : frames) {
            const std::uint64_t now_ms = w.timestamp_ms + 50;
            const auto d = run_decision(w, now_ms, rec_state, cfg);
            DecisionTraceEntry e;
            e.now_ms = now_ms;
            e.world_stamp_ms = w.timestamp_ms;
            e.central_zone_stamp_ms = w.central_zone.timestamp_ms;
            e.world = w;
            e.candidate = d;
            e.dispatched = d;
            e.state = rec_state;
            require(logger.write(e), "writing replay frame must succeed");
        }
        logger.close();
    }

    // 2. 从磁盘逐行读取 JSONL，反序列化恢复 WorldSnapshot 并离线重放
    // run_decision，
    //    断言离线重放的 4 通道决策与 JSONL 记录的 dispatch 100% 一致。
    std::ifstream in(trace_path);
    std::string line;
    DecisionState replay_state;
    replay_state.opening_complete = true;
    int replayed_frames = 0;
    while (std::getline(in, line)) {
        if (line.empty()) {
            continue;
        }
        const auto now_ms =
            static_cast<std::uint64_t>(extract_json_number(line, "now_ms"));
        const auto world_age = static_cast<std::uint64_t>(
            extract_json_number(line, "world_age_ms"));
        const auto zone_age = static_cast<std::uint64_t>(
            extract_json_number(line, "zone_age_ms"));
        const auto world_pos = line.find("\"world\":{");
        const auto dispatch_pos = line.find("\"dispatch\":{");
        require(world_pos != std::string::npos &&
                    dispatch_pos != std::string::npos,
                "JSONL must contain world and dispatch blocks");

        WorldSnapshot w;
        w.valid = extract_json_bool(line, "valid", world_pos);
        w.timestamp_ms = now_ms - world_age;
        const std::string phase =
            extract_json_string(line, "match_phase", world_pos);
        w.match_phase =
            phase == "Running" ? MatchPhase::Running : MatchPhase::Unknown;
        const std::string life =
            extract_json_string(line, "life_state", world_pos);
        w.robot_life_state = life == "Alive"  ? RobotLifeState::Alive
                             : life == "Weak" ? RobotLifeState::Weak
                             : life == "Dead" ? RobotLifeState::Dead
                                              : RobotLifeState::Unknown;
        w.hp_ratio = extract_json_number(line, "hp_ratio", world_pos);
        w.ammo = static_cast<int>(extract_json_number(line, "ammo", world_pos));
        w.navigation_available = extract_json_bool(line, "nav_ok", world_pos);
        w.emergency_stop = extract_json_bool(line, "estop", world_pos);
        w.hardware.team_side = TeamSide::Red;
        w.hardware.power_heat_valid = true;
        w.hardware.power_heat_timestamp_ms = w.timestamp_ms;
        w.hardware.buffer_energy_j = static_cast<std::uint16_t>(
            extract_json_number(line, "buffer_j", world_pos));
        w.hardware.shooter_heat = static_cast<std::uint16_t>(
            extract_json_number(line, "heat", world_pos));
        w.hardware.shooter_heat_limit = 260;
        w.central_zone.valid = extract_json_bool(line, "zone_valid", world_pos);
        w.central_zone.timestamp_ms = now_ms - zone_age;
        w.central_zone.controlled_by_ally =
            extract_json_bool(line, "zone_ally", world_pos);
        w.central_zone.control = w.central_zone.controlled_by_ally
                                     ? ZoneControl::Ally
                                     : ZoneControl::Neutral;

        const Decision replayed = run_decision(w, now_ms, replay_state, cfg);
        const std::string logged_skill =
            extract_json_string(line, "skill", dispatch_pos);
        const std::string logged_chassis =
            extract_json_string(line, "chassis_mode", dispatch_pos);
        const std::string logged_fire =
            extract_json_string(line, "fire_policy", dispatch_pos);
        require(logged_skill == skill_name(replayed.skill) &&
                    logged_chassis ==
                        chassis_mode_name(replayed.chassis_mode) &&
                    logged_fire == fire_policy_name(replayed.fire_policy),
                "offline JSONL replay decision must match logged dispatch");
        ++replayed_frames;
    }
    in.close();
    std::filesystem::remove(trace_path);
    require(replayed_frames == 4,
            "offline JSONL replay must parse and verify all 4 frames");
}

} // 匿名命名空间

int main()
{
    try {
        test_jsonl_format_and_escaping();
        test_disabled_logger_is_noop();
        test_battle_sim_trace_and_replay_determinism();
        test_jsonl_disk_parse_and_offline_decision_replay();
        std::cout << "diesel_trace_logger_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_trace_logger_test: FAIL: " << error.what() << '\n';
        return 1;
    }
}

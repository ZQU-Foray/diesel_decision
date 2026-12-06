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
}

} // 匿名命名空间

int main()
{
    try {
        test_jsonl_format_and_escaping();
        test_disabled_logger_is_noop();
        test_battle_sim_trace_and_replay_determinism();
        std::cout << "diesel_trace_logger_test: PASS\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "diesel_trace_logger_test: FAIL: " << error.what() << '\n';
        return 1;
    }
}

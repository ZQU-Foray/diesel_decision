#include "diesel/decision/trace_logger.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

namespace diesel::decision {
namespace {

const char *team_side_name(TeamSide side)
{
    switch (side) {
    case TeamSide::Unknown:
        return "Unknown";
    case TeamSide::Red:
        return "Red";
    case TeamSide::Blue:
        return "Blue";
    }
    return "Unknown";
}

const char *match_phase_name(MatchPhase phase)
{
    switch (phase) {
    case MatchPhase::Unknown:
        return "Unknown";
    case MatchPhase::Preparation:
        return "Preparation";
    case MatchPhase::Running:
        return "Running";
    case MatchPhase::Ended:
        return "Ended";
    }
    return "Unknown";
}

const char *life_state_name(RobotLifeState state)
{
    switch (state) {
    case RobotLifeState::Unknown:
        return "Unknown";
    case RobotLifeState::Alive:
        return "Alive";
    case RobotLifeState::Dead:
        return "Dead";
    case RobotLifeState::Weak:
        return "Weak";
    }
    return "Unknown";
}

void write_escaped(std::ostringstream &out, const std::string &text)
{
    out << '"';
    for (unsigned char ch : text) {
        switch (ch) {
        case '"':
            out << "\\\"";
            break;
        case '\\':
            out << "\\\\";
            break;
        case '\b':
            out << "\\b";
            break;
        case '\f':
            out << "\\f";
            break;
        case '\n':
            out << "\\n";
            break;
        case '\r':
            out << "\\r";
            break;
        case '\t':
            out << "\\t";
            break;
        default:
            if (ch < 0x20) {
                out << "\\u00" << std::hex << std::setw(2) << std::setfill('0')
                    << static_cast<int>(ch) << std::dec;
            } else {
                out << static_cast<char>(ch);
            }
            break;
        }
    }
    out << '"';
}

void write_number(std::ostringstream &out, double value)
{
    if (!std::isfinite(value)) {
        out << "null";
        return;
    }
    out << std::fixed << std::setprecision(4) << value;
}

std::int64_t age_or_neg(bool valid, std::uint64_t now_ms,
                        std::uint64_t stamp_ms)
{
    if (!valid || now_ms < stamp_ms) {
        return -1;
    }
    return static_cast<std::int64_t>(now_ms - stamp_ms);
}

void write_decision_obj(std::ostringstream &out, const Decision &d)
{
    out << "{\"skill\":";
    write_escaped(out, skill_name(d.skill));
    out << ",\"reason\":";
    write_escaped(out, decision_reason_name(d.reason));
    out << ",\"chassis_mode\":";
    write_escaped(out, chassis_mode_name(d.chassis_mode));
    out << ",\"aim_policy\":";
    write_escaped(out, aim_policy_name(d.aim_policy));
    out << ",\"fire_policy\":";
    write_escaped(out, fire_policy_name(d.fire_policy));
    out << '}';
}

} // 匿名命名空间

std::string format_trace_jsonl(const DecisionTraceEntry &e)
{
    std::ostringstream out;
    out << "{\"now_ms\":" << e.now_ms
        << ",\"world_stamp_ms\":" << e.world_stamp_ms << ",\"world_age_ms\":"
        << age_or_neg(e.world.valid, e.now_ms, e.world_stamp_ms)
        << ",\"zone_age_ms\":"
        << age_or_neg(e.world.central_zone.valid, e.now_ms,
                      e.central_zone_stamp_ms)
        << ",\"pose_age_ms\":"
        << age_or_neg(e.world.pose_valid, e.now_ms, e.pose_stamp_ms)
        << ",\"policy_version\":";
    write_escaped(out, e.policy_version);
    out << ",\"team_side\":";
    write_escaped(out, team_side_name(e.world.hardware.team_side));

    out << ",\"world\":{\"valid\":" << (e.world.valid ? "true" : "false")
        << ",\"match_phase\":";
    write_escaped(out, match_phase_name(e.world.match_phase));
    out << ",\"life_state\":";
    write_escaped(out, life_state_name(e.world.robot_life_state));
    out << ",\"hp_ratio\":";
    write_number(out, e.world.hp_ratio);
    out << ",\"ammo\":" << e.world.ammo
        << ",\"nav_ok\":" << (e.world.navigation_available ? "true" : "false")
        << ",\"estop\":" << (e.world.emergency_stop ? "true" : "false")
        << ",\"zone_valid\":" << (e.world.central_zone.valid ? "true" : "false")
        << ",\"zone_ally\":"
        << (e.world.central_zone.controlled_by_ally ? "true" : "false")
        << ",\"in_tunnel\":"
        << (e.world.derived.in_tunnel_corridor ? "true" : "false")
        << ",\"under_fire\":" << (e.world.derived.under_fire ? "true" : "false")
        << ",\"recent_dps\":";
    write_number(out, e.world.derived.recent_dps);
    out << ",\"remain_s\":" << e.world.metrics.stage_remain_time_s
        << ",\"ally_ctrl\":" << e.world.metrics.ally_control_degree
        << ",\"enemy_ctrl\":" << e.world.metrics.enemy_control_degree
        << ",\"buffer_j\":" << e.world.hardware.buffer_energy_j
        << ",\"heat\":" << e.world.hardware.shooter_heat << '}';

    out << ",\"mask\":[";
    bool first = true;
    for (std::size_t i = 0; i < static_cast<std::size_t>(Skill::Count); ++i) {
        const auto s = static_cast<Skill>(i);
        if (e.mask.allows(s)) {
            if (!first) {
                out << ',';
            }
            first = false;
            write_escaped(out, skill_name(s));
        }
    }
    out << ']';

    out << ",\"decision\":";
    write_decision_obj(out, e.candidate);
    out << ",\"dispatch\":";
    write_decision_obj(out, e.dispatched);
    out << ",\"skill_failures\":" << e.skill_failures;

    out << ",\"state\":{\"retreat_active\":"
        << (e.state.retreat_active ? "true" : "false")
        << ",\"opening_complete\":"
        << (e.state.opening_complete ? "true" : "false")
        << ",\"weakness_recovery_active\":"
        << (e.state.weakness_recovery_active ? "true" : "false")
        << ",\"tunnel_bypass_active\":"
        << (e.state.tunnel_bypass_active ? "true" : "false")
        << ",\"short_pursue_active\":"
        << (e.state.short_pursue_active ? "true" : "false")
        << ",\"eco_save_active\":"
        << (e.state.eco_save_active ? "true" : "false") << '}';

    out << ",\"execution\":{\"phase\":";
    write_escaped(out, e.execution_phase);
    out << ",\"detail\":";
    write_escaped(out, e.execution_detail);
    out << "}}";
    return out.str();
}

DecisionTraceLogger::DecisionTraceLogger(const std::string &file_path)
{
    if (!file_path.empty()) {
        open(file_path);
    }
}

bool DecisionTraceLogger::open(const std::string &file_path)
{
    close();
    if (file_path.empty()) {
        return false;
    }
    stream_.open(file_path, std::ios::out | std::ios::trunc);
    written_count_ = 0;
    return stream_.is_open();
}

void DecisionTraceLogger::close()
{
    if (stream_.is_open()) {
        stream_.flush();
        stream_.close();
    }
}

bool DecisionTraceLogger::write(const DecisionTraceEntry &entry)
{
    if (!stream_.is_open()) {
        return false;
    }
    stream_ << format_trace_jsonl(entry) << '\n';
    if (!stream_.good()) {
        return false;
    }
    ++written_count_;
    return true;
}

void DecisionTraceLogger::flush()
{
    if (stream_.is_open()) {
        stream_.flush();
    }
}

} // 命名空间 diesel::decision

#pragma once

#include "diesel/decision/types.hpp"

#include <cstdint>
#include <fstream>
#include <string>

namespace diesel::decision {

/// 单周期结构化决策黑匣子记录载荷（对应 execution_plan.md 逐周期可追溯要求）。
struct DecisionTraceEntry {
    std::uint64_t now_ms = 0; // 本机接收/决策单调时钟（毫秒）。
    std::uint64_t world_stamp_ms = 0;
    std::uint64_t central_zone_stamp_ms = 0;
    std::uint64_t pose_stamp_ms = 0;
    std::string policy_version = "m2-rule-v1";
    WorldSnapshot world;
    ActionMask mask;
    Decision candidate;
    Decision dispatched;
    DecisionState state;
    std::string execution_phase = "Idle";
    std::string execution_detail = "idle";
    std::uint32_t skill_failures = 0;
};

/// 将单周期黑匣子载荷序列化为严格合法的单行 JSON（JSONL，无外部 JSON 依赖）。
std::string format_trace_jsonl(const DecisionTraceEntry &entry);

/// 轻量单线程 JSONL 决策黑匣子记录器；路径为空时不打开文件、零磁盘开销。
class DecisionTraceLogger {
  public:
    explicit DecisionTraceLogger(const std::string &file_path = "");

    bool open(const std::string &file_path);
    void close();
    bool is_open() const { return stream_.is_open(); }
    std::uint64_t written_count() const { return written_count_; }

    /// 写入一行 JSONL；未打开文件时静默返回 false。
    bool write(const DecisionTraceEntry &entry);
    void flush();

  private:
    std::ofstream stream_;
    std::uint64_t written_count_ = 0;
};

} // 命名空间 diesel::decision

#pragma once

#include "foray_decision/skill_executor.hpp"
#include <array>

namespace foray_decision {

struct FailureRecoveryConfig {
    // 原型恢复预算：整棵技能树首次失败后最多再执行两轮，每轮仍有树内重试。
    std::uint32_t max_retries = 2;
    std::uint64_t cooldown_ms = 2000;
};

/// 每台机器人独立持有；单线程按 filter -> executor.tick -> observe 调用。
/// 失败预算在本会话内累计，成功或切换意图均不清零；重建对象才重置。
/// 仅抑制失败技能，不改变战术状态；取消确认仍由执行器强制。
class FailureRecovery {
  public:
    explicit FailureRecovery(FailureRecoveryConfig config = {});
    Decision filter(Decision intent, std::uint64_t now_ms);
    void observe(const ExecutionReport &report, std::uint64_t now_ms);
    std::uint32_t failures(Skill skill) const;

  private:
    struct State {
        std::uint32_t failures = 0;
        std::uint64_t failed_ms = 0;
        bool hold_seen = false;
    };
    FailureRecoveryConfig config_;
    std::array<State, static_cast<std::size_t>(Skill::Count)> states_{};
    bool failure_latched_ = false;
    Skill last_failed_ = Skill::Hold;
};

} // 命名空间 foray_decision

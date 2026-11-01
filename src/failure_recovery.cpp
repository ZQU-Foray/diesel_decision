#include "foray_decision/failure_recovery.hpp"
#include <limits>
#include <stdexcept>

namespace foray_decision {

FailureRecovery::FailureRecovery(FailureRecoveryConfig config) : config_(config)
{
    if (config.cooldown_ms == 0 ||
        config.max_retries == std::numeric_limits<std::uint32_t>::max())
        throw std::invalid_argument("invalid failure recovery configuration");
}

Decision FailureRecovery::filter(Decision intent, std::uint64_t now_ms)
{
    const auto index = static_cast<std::size_t>(intent.skill);
    if (intent.skill == Skill::Hold || index >= states_.size())
        return intent;
    const auto &state = states_[index];
    if (state.failures > config_.max_retries)
        return {Skill::Hold, DecisionReason::RecoveryExhausted};
    if (state.failures != 0 && (!state.hold_seen || now_ms < state.failed_ms ||
                                now_ms - state.failed_ms < config_.cooldown_ms))
        return {Skill::Hold, DecisionReason::RecoveryCooldown};
    return intent;
}

void FailureRecovery::observe(const ExecutionReport &report,
                              std::uint64_t now_ms)
{
    // 必须实际执行过一次 Hold，才能解除执行器的失败锁存；仅过滤意图不算。
    if (report.requested == Skill::Hold) {
        failure_latched_ = false;
        if (report.phase == ExecutionPhase::Idle)
            for (auto &state : states_)
                if (state.failures != 0)
                    state.hold_seen = true;
    }
    const auto index = static_cast<std::size_t>(report.requested);
    if (report.phase != ExecutionPhase::Failed) {
        failure_latched_ = false;
        return;
    }
    // Hold 期间的取消超时不重复扣预算；执行器继续占用后端直到取消确认。
    if (report.requested == Skill::Hold || index >= states_.size())
        return;
    if (failure_latched_ && last_failed_ == report.requested)
        return;
    auto &state = states_[index];
    if (state.failures <= config_.max_retries)
        ++state.failures;
    state.failed_ms = now_ms;
    state.hold_seen = false;
    failure_latched_ = true;
    last_failed_ = report.requested;
}

std::uint32_t FailureRecovery::failures(Skill skill) const
{
    const auto index = static_cast<std::size_t>(skill);
    return index < states_.size() ? states_[index].failures : 0;
}

} // 命名空间 foray_decision

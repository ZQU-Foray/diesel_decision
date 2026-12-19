#include "diesel/decision/failure_recovery.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace diesel::decision {
namespace {

// 指数退避最大移位次数：cooldown_ms * 2^3 = 8x，受 max_cooldown_ms 封顶。
constexpr std::uint32_t kMaxBackoffShift = 3;

} // 匿名命名空间

FailureRecovery::FailureRecovery(FailureRecoveryConfig config) : config_(config)
{
    if (config_.cooldown_ms == 0 || config_.window_ms == 0 ||
        config_.max_cooldown_ms < config_.cooldown_ms ||
        config_.max_retries == std::numeric_limits<std::uint32_t>::max()) {
        throw std::invalid_argument("invalid failure recovery configuration");
    }
}

void FailureRecovery::prune_expired(State &state, std::uint64_t now_ms) const
{
    if (config_.hard_exhaust) {
        return;
    }
    state.failure_stamps.erase(
        std::remove_if(state.failure_stamps.begin(), state.failure_stamps.end(),
                       [this, now_ms](std::uint64_t stamp) {
                           return now_ms >= stamp &&
                                  now_ms - stamp >= config_.window_ms;
                       }),
        state.failure_stamps.end());
    if (state.failure_stamps.empty()) {
        state.consecutive_failures = 0;
    }
}

std::uint64_t FailureRecovery::current_cooldown_ms(const State &state) const
{
    if (state.consecutive_failures <= 1) {
        return config_.cooldown_ms;
    }
    const std::uint32_t shift =
        std::min(state.consecutive_failures - 1, kMaxBackoffShift);
    const std::uint64_t factor = static_cast<std::uint64_t>(1) << shift;
    if (config_.cooldown_ms > config_.max_cooldown_ms / factor) {
        return config_.max_cooldown_ms;
    }
    return std::min(config_.cooldown_ms * factor, config_.max_cooldown_ms);
}

Decision FailureRecovery::filter(Decision intent, std::uint64_t now_ms)
{
    const auto index = static_cast<std::size_t>(intent.skill);
    if (intent.skill == Skill::Hold || index >= states_.size()) {
        return intent;
    }

    auto &state = states_[index];
    prune_expired(state, now_ms);

    if (state.failure_stamps.empty()) {
        return intent;
    }

    // 导航退避冷却时停底盘，但保留原有云台索敌与火控自卫建议。
    auto paused_intent = [&intent](DecisionReason reason) {
        Decision out = intent;
        out.skill = Skill::Hold;
        out.reason = reason;
        out.chassis_mode = ChassisMode::Stop;
        return out;
    };

    if (state.failure_stamps.size() > config_.max_retries) {
        return paused_intent(DecisionReason::RecoveryExhausted);
    }

    const std::uint64_t required_cooldown = current_cooldown_ms(state);
    if (!state.hold_seen || now_ms < state.last_failed_ms ||
        now_ms - state.last_failed_ms < required_cooldown) {
        return paused_intent(DecisionReason::RecoveryCooldown);
    }

    return intent;
}

void FailureRecovery::observe(const ExecutionReport &report,
                              std::uint64_t now_ms)
{
    // 必须实际执行过一次 Hold 且确认 Idle，才能解除执行器的失败锁存。
    if (report.requested == Skill::Hold) {
        failure_latched_ = false;
        if (report.phase == ExecutionPhase::Idle) {
            for (auto &state : states_) {
                if (!state.failure_stamps.empty()) {
                    state.hold_seen = true;
                }
            }
        }
    }

    const auto index = static_cast<std::size_t>(report.requested);
    if (report.phase == ExecutionPhase::Succeeded) {
        failure_latched_ = false;
        if (report.requested != Skill::Hold && index < states_.size() &&
            !config_.hard_exhaust) {
            // 技能成功执行后清空该技能的历史失败窗口，避免旧故障残留。
            states_[index].failure_stamps.clear();
            states_[index].consecutive_failures = 0;
            states_[index].hold_seen = true;
        }
        return;
    }

    if (report.phase != ExecutionPhase::Failed) {
        failure_latched_ = false;
        return;
    }

    // Hold 期间或切技能取消旧动作超时时，绝不能误扣新请求技能（如紧急
    // Retreat）的预算； 同技能自身失败/取消超时（report.active ==
    // report.requested 或 active == Hold） 才计入该技能预算。
    if (report.requested == Skill::Hold || index >= states_.size()) {
        return;
    }
    if (report.active != Skill::Hold && report.active != report.requested) {
        return;
    }
    if (failure_latched_ && last_failed_ == report.requested) {
        return;
    }

    auto &state = states_[index];
    prune_expired(state, now_ms);
    if (!config_.hard_exhaust ||
        state.failure_stamps.size() <= config_.max_retries) {
        state.failure_stamps.push_back(now_ms);
    }
    ++state.consecutive_failures;
    state.last_failed_ms = now_ms;
    state.hold_seen = false;
    failure_latched_ = true;
    last_failed_ = report.requested;

    if (report.requested == Skill::OpeningCapture &&
        config_.tunnel_bypass_after_failures > 0 &&
        state.failure_stamps.size() >= config_.tunnel_bypass_after_failures) {
        tunnel_bypass_recommended_ = true;
    }
}

std::uint32_t FailureRecovery::failures(Skill skill) const
{
    const auto index = static_cast<std::size_t>(skill);
    return index < states_.size() ? static_cast<std::uint32_t>(
                                        states_[index].failure_stamps.size())
                                  : 0;
}

void FailureRecovery::notify_reset(bool new_match)
{
    for (auto &state : states_) {
        state.failure_stamps.clear();
        state.last_failed_ms = 0;
        state.consecutive_failures = 0;
        state.hold_seen = true;
    }
    failure_latched_ = false;
    last_failed_ = Skill::Hold;
    if (new_match) {
        tunnel_bypass_recommended_ = false;
    }
}

} // 命名空间 diesel::decision

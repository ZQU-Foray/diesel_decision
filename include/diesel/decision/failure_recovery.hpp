#pragma once

#include "diesel/decision/skill_executor.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace diesel::decision {

struct FailureRecoveryConfig {
    // 滑动时间窗内允许额外重试的次数（默认 2 次，即窗口内 3
    // 轮失败后进入窗口退避）。
    std::uint32_t max_retries = 2;
    // 基础冷却毫秒数，连续失败时指数退避（2s -> 4s -> 8s）。
    std::uint64_t cooldown_ms = 2000;
    // 指数退避冷却上限（毫秒），防止等待过久。
    std::uint64_t max_cooldown_ms = 8000;
    // 滑动失败统计窗口（毫秒）：旧失败过期自动释放额度，杜绝整局永久变砖。
    std::uint64_t window_ms = 20000;
    // 默认关闭永久耗尽；仅离线测试需要硬上限时可显式开启。
    bool hard_exhaust = false;
    // OpeningCapture 穿隧道在窗口内失败达到该次数后，建议降级绕外路。
    std::uint32_t tunnel_bypass_after_failures = 2;
};

/// 自愈型失败恢复器：每台机器人独立持有，按 filter -> executor.tick -> observe
/// 调用。
/// 1. 保留执行器 Hold 确认与取消屏障；
/// 2. 改用滑动时间窗 + 指数退避，任务成功、复活或新局自动清零，杜绝永久变砖；
/// 3. 开局穿隧道连续受阻时给出绕外路降级建议；
/// 4. 冷却期仅停底盘（ChassisMode::Stop），不关闭云台自卫索敌与火控建议。
class FailureRecovery {
  public:
    explicit FailureRecovery(FailureRecoveryConfig config = {});

    Decision filter(Decision intent, std::uint64_t now_ms);
    void observe(const ExecutionReport &report, std::uint64_t now_ms);

    /// 返回指定技能在最近一次观测/过滤后的有效失败次数。
    std::uint32_t failures(Skill skill) const;

    /// 比赛切换（new_match=true）或阵亡复活（new_match=false）时清理失败窗口。
    void notify_reset(bool new_match);

    /// 开局穿隧道连续受阻后返回 true，提示策略切绕外路直达中央区。
    bool should_bypass_tunnel() const { return tunnel_bypass_recommended_; }

  private:
    struct State {
        std::vector<std::uint64_t> failure_stamps;
        std::uint64_t last_failed_ms = 0;
        std::uint32_t consecutive_failures = 0;
        bool hold_seen = true;
    };

    void prune_expired(State &state, std::uint64_t now_ms) const;
    std::uint64_t current_cooldown_ms(const State &state) const;

    FailureRecoveryConfig config_;
    std::array<State, static_cast<std::size_t>(Skill::Count)> states_{};
    bool failure_latched_ = false;
    Skill last_failed_ = Skill::Hold;
    bool tunnel_bypass_recommended_ = false;
};

} // 命名空间 diesel::decision

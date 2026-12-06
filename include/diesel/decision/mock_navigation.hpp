#pragma once

#include "diesel/decision/navigation.hpp"

#include <deque>
#include <vector>

namespace diesel::decision {

enum class MockOutcome { Succeed, Fail, NeverFinish, Reject };

struct MockNavigationPlan {
    MockOutcome outcome = MockOutcome::Succeed;
    std::uint64_t duration_ms = 200; // 离线演示时延，可由测试覆盖。
};

/// 无线程、无真实运动的模拟导航；传入时间推进反馈。
class MockNavigation : public NavigationBackend {
  public:
    explicit MockNavigation(std::uint64_t cancel_delay_ms = 100);
    void enqueue(MockNavigationPlan plan);
    bool start(const NavigationGoal &goal, std::uint64_t now_ms) override;
    void poll(std::uint64_t now_ms) override;
    void cancel(std::uint64_t now_ms) override;
    NavigationStatus status() const override;
    std::size_t cancel_count() const;
    const std::vector<NavigationGoal> &goals() const;

  private:
    NavigationStatus status_ = NavigationStatus::Idle;
    MockNavigationPlan active_;
    std::deque<MockNavigationPlan> plans_;
    std::vector<NavigationGoal> goals_;
    std::uint64_t started_ms_ = 0;
    std::uint64_t canceled_ms_ = 0;
    std::uint64_t cancel_delay_ms_;
    std::size_t cancel_count_ = 0;
};

} // 命名空间 diesel::decision

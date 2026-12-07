#include "diesel/decision/mock_navigation.hpp"

namespace diesel::decision {

MockNavigation::MockNavigation(std::uint64_t cancel_delay_ms)
    : cancel_delay_ms_(cancel_delay_ms)
{
}

void MockNavigation::enqueue(MockNavigationPlan plan)
{
    plans_.push_back(plan);
}

bool MockNavigation::start(const NavigationGoal &goal, std::uint64_t now_ms)
{
    if (navigation_busy(status_)) {
        return false;
    }
    active_ = plans_.empty() ? MockNavigationPlan{} : plans_.front();
    if (!plans_.empty()) {
        plans_.pop_front();
    }
    if (active_.outcome == MockOutcome::Reject) {
        return false;
    }
    goals_.push_back(goal);
    started_ms_ = now_ms;
    status_ = NavigationStatus::Running;
    return true;
}

void MockNavigation::poll(std::uint64_t now_ms)
{
    if (status_ == NavigationStatus::Canceling && now_ms >= canceled_ms_ &&
        now_ms - canceled_ms_ >= cancel_delay_ms_) {
        status_ = NavigationStatus::Canceled;
    } else if (status_ == NavigationStatus::Running && now_ms >= started_ms_ &&
               now_ms - started_ms_ >= active_.duration_ms &&
               active_.outcome != MockOutcome::NeverFinish) {
        status_ = active_.outcome == MockOutcome::Succeed
                      ? NavigationStatus::Succeeded
                      : NavigationStatus::Failed;
    }
}

void MockNavigation::cancel(std::uint64_t now_ms)
{
    if (status_ == NavigationStatus::Running) {
        status_ = NavigationStatus::Canceling;
        canceled_ms_ = now_ms;
        ++cancel_count_;
    }
}

NavigationStatus MockNavigation::status() const { return status_; }
std::size_t MockNavigation::cancel_count() const { return cancel_count_; }
const std::vector<NavigationGoal> &MockNavigation::goals() const
{
    return goals_;
}

} // 命名空间 diesel::decision

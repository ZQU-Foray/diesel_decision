#include "diesel/decision/decision.hpp"

namespace diesel::decision {

Decision run_decision(const WorldSnapshot &world, std::uint64_t now_ms,
                      const DecisionConfig &config)
{
    const ActionMask mask = compute_action_mask(world, now_ms, config);
    const Decision candidate =
        decide(world, DecisionState{}, mask, now_ms, config);
    return enforce_safety(world, mask, candidate, now_ms, config);
}

} // 命名空间 diesel::decision

#pragma once

#include <cstdint>

#include "diesel/decision/types.hpp"

namespace diesel::decision {

// L5-b：计算当前可用技能集合（无状态重载，保持向后兼容）。
ActionMask compute_action_mask(const WorldSnapshot &world, std::uint64_t now_ms,
                               const DecisionConfig &config = {});

/// L5-b：含会话锁存状态的同源动作屏蔽计算（规则策略与未来 RL 共用）。
ActionMask compute_action_mask(const WorldSnapshot &world,
                               const DecisionState &state, std::uint64_t now_ms,
                               const DecisionConfig &config = {});

/// 检查追击目标是否满足 2027 RMUL 短距前压几何与禁区硬围栏（供 mask
/// 与安全门共用）。
bool short_pursue_target_safe(const WorldSnapshot &world, std::uint64_t now_ms,
                              const DecisionConfig &config = {});

// L5-a：在 mask 允许的范围内选择 4 通道意图，不发送硬件指令（统一签名）。
Decision decide(const WorldSnapshot &world, const ActionMask &mask);

// 使用显式参数的无状态评分策略，供离线测试与调参使用。
Decision decide(const WorldSnapshot &world, const ActionMask &mask,
                const DecisionConfig &config);

/// L5-a：统一有状态动态效用策略，所有 2027 哨兵技能统一经此入口决策。
Decision decide(const WorldSnapshot &world, const DecisionState &state,
                const ActionMask &mask, std::uint64_t now_ms,
                const DecisionConfig &config = {});

// L5-c：意图离开模块前再次检查安全约束（含 4 通道硬安全钳位）。
Decision enforce_safety(const WorldSnapshot &world, const ActionMask &mask,
                        const Decision &candidate, std::uint64_t now_ms,
                        const DecisionConfig &config = {});

/// L5-c：带会话状态的独立安全门复核。
Decision enforce_safety(const WorldSnapshot &world, const DecisionState &state,
                        const ActionMask &mask, const Decision &candidate,
                        std::uint64_t now_ms,
                        const DecisionConfig &config = {});

// 无状态组合入口，供离线调用或无状态测试使用。
Decision run_decision(const WorldSnapshot &world, std::uint64_t now_ms,
                      const DecisionConfig &config = {});

/// 有状态组合入口：调用者跨周期保留 state，统一维护滞回、虚弱回满、
/// 开局锁存与短距前压计时，并统一经过 L5-b -> L5-a -> L5-c。
Decision run_decision(const WorldSnapshot &world, std::uint64_t now_ms,
                      DecisionState &state, const DecisionConfig &config = {});

} // 命名空间 diesel::decision

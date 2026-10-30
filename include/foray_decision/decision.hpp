#pragma once

#include <cstdint>

#include "foray_decision/types.hpp"

namespace foray_decision {

// L5-b：计算当前可用技能集合。
ActionMask compute_action_mask(const WorldSnapshot &world,
                               std::uint64_t now_ms,
                               const DecisionConfig &config = {});

// L5-a：在 mask 允许的范围内选择意图，不发送硬件指令。
Decision decide(const WorldSnapshot &world, const ActionMask &mask);

// 使用显式参数的同一评分策略，供离线测试与调参使用。
Decision decide(const WorldSnapshot &world, const ActionMask &mask,
                const DecisionConfig &config);

// L5-c：意图离开模块前再次检查安全约束。
Decision enforce_safety(const WorldSnapshot &world,
                        const ActionMask &mask, const Decision &candidate,
                        std::uint64_t now_ms,
                        const DecisionConfig &config = {});

// 无状态组合入口，供离线调用或未来的 ROS 2 适配器使用。
Decision run_decision(const WorldSnapshot &world, std::uint64_t now_ms,
                      const DecisionConfig &config = {});

/// 有状态组合入口：调用者跨周期保留 state，提供血量撤退滞回。
/// 异常数据不更新锁定；有效低血量锁定撤退，达到退出阈值才恢复评分。
Decision run_decision(const WorldSnapshot &world, std::uint64_t now_ms,
                      DecisionState &state, const DecisionConfig &config = {});

}  // 命名空间 foray_decision

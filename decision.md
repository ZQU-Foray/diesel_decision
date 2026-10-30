# 关键工程决策日志

## Decision

Date: 2026-10-30

Context: 无状态评分在血量阈值附近可能反复切换，用户要求继续实现撤退防抖，代码注释使用中文。

Decision: 由调用者跨周期持有 DecisionState，增加有状态 run_decision 重载。
进入阈值沿用 30%，退出默认 50%，均为演示参数；锁定期间撤退优先于普通评分。
异常数据或急停输出 Hold 且不改变锁定，导航失效也不清除锁定。
无状态 decide 与旧 run_decision 保持原行为，不使用全局或静态可变状态。
有状态入口校验双阈值，输出前仍执行原安全门；新会话由调用者显式重置状态。

Reason: 保持调用接口可兼容，并让多机器人、测试与未来 ROS 节点独立管理生命周期。

Alternatives: 函数内部静态变量保存历史；修改无状态函数签名。

Rejected: 静态变量会串扰机器人和测试；直接改签名会破坏既有调用者。

## Decision

Date: 2026-10-30

Context: 恢复副本 foray_decision_v1 无 Git 元数据，需要接回组织仓库历史。

Decision: 重新克隆正式仓库 foray_decision，从 origin/dev 创建
feat/offline-decision-reasons，迁入源码、测试和相关文档，保留恢复副本。
Windows 管理 Git 与编辑；Ubuntu 读取共享源码，构建目录放本地。
新源码路径使用 cmake --fresh 重新配置现有 p1 构建目录，避免复用旧绝对路径缓存。

Reason: 保留组织提交历史与恢复副本，避免重新初始化造成无关历史。

## Decision

Date: 2026-10-30

Context: P0 在用户 Ubuntu 上已通过测试，但正常决策仅给出 Selected，难以解释选择。

Decision: 在原 DecisionReason 枚举末尾追加获胜技能的原因，不改变已有值。
评分更新最优技能时同步更新原因，严格大于的同分规则保持不变。
无正分候选使用 NoPositiveScore，不推断具体设备故障。
安全门接受时保留原因，拒绝时使用原有异常原因覆盖。
提供稳定原因文本供离线 demo 和未来适配器使用；不新增跨仓消息。

Reason: 保持 P0 行为兼容，让原因反映实际评分获胜项，避免把失败候选原因误写入输出。

Alternatives: 选择结束后按世界状态重新推断原因。

Rejected: 多条件同时成立或自定义评分改变优先级时，推断原因可能与获胜技能不一致。

> 记录 fork patch、换版本、**破坏性接口变更**、架构取舍。
> 格式见 `foray_docs/repository_structure.md` §7.2。

---

## Decision

Date: 2026-02-19

Context: 本仓从 0 初始化。需要确定它在整体架构中的位置与依赖边界。

Decision: 本仓定位为 **L5** 层，owner 角色为「决策」，
依赖层级 X2、L1、L2、L3、L4、L5、X5。

Reason:
- 切分判据 C1–C6 见 `foray_docs/repository_structure.md` §1
- 粒度结论：**一个仓 = 一个团队角色 + 一个变更率档位**
- 决定「做什么」，但只输出**意图**——安全包络由技能层与安全门强制

Alternatives:
- 并入相邻仓（减少仓库数量，但违反团队边界或变更率差异）

Rejected:
- 按 ROS 2 package 粒度切仓 —— 会导致版本矩阵地狱
- 按分层机械切仓 —— 会切断团队边界（Conway）

---

## Decision

Date: 2026-10-28

Context: 首版需要让队员理解 L5-a/b/c 并验证决策数据流；
`foray_interfaces` 的正式 schema 与实车执行接口尚未冻结。

Decision: 先实现无 ROS 运行时依赖的 C++17 离线决策核心，
沿用 `decide(world, mask)` 战术签名。L5-b 计算 mask，L5-a 选意图，
L5-c 对有效性、时间戳、mask 和目标 IFF 做二次复核。
任何火控输出暂不进入 P0。所有跨仓类型在本版中标为内部原型，
未来通过 `foray_interfaces` 正式类型或适配器替换。

Reason:
- 可先对决策顺序、异常输入和安全降级做离线测试
- 不依赖未冻结的 ROS 2 话题或 Nav2 接口
- 保持决策输出为意图，避免提前耦合硬件命令

Alternatives:
- 直接复制参考战队的行为树与 Nav2/串口装配

Rejected:
- 参考仓的消息、串口和动作节点与本队跨仓契约未对齐
- 参考仓页面未给出可直接采用的本队安全规则和许可依据

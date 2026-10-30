# foray_decision

> **L5** · owner 角色：决策

L5 三层决策 + L2 横向协同端口 + X5 分布式协同

决定「做什么」，但只输出**意图**——安全包络由技能层与安全门强制。

## P0 离线演示版（2026-10-28）

本目录是在可写工作区制作的第一版草稿。它有一个不依赖 ROS 运行时的 C++17
决策核心，包含 L5-b 动作屏蔽、L5-a 规则效用打分、L5-c 基础安全复核和独立测试。
当前只输出 `Hold / Patrol / Pursue / Resupply / Retreat` 这些**意图**，不发导航、
云台、底盘或开火命令。赛季规则参数、ROS 2 消息、裁判系统和下位机接口尚未接入。

代码入口是 `run_decision(world, now_ms, config)`；其中 `now_ms` 与
`world.timestamp_ms` 必须来自同一个单调时钟，单位毫秒。
`decide(world, mask)` 保留 README 指定的战术层统一签名。
这一版的 `WorldSnapshot` 等类型只是本仓内部原型；跨仓类型确定后，应由
`foray_interfaces` 的正式类型或边界适配器接入，不能让两份结构长期并存。

离线构建和测试（需安装 C++17 编译器、CMake）：

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
./build/foray_decision_demo
```

ROS 2 Humble 环境中仍可使用下面的 `colcon build`；当前包尚无 ROS 2 节点或话题。
`package.xml` 的维护者邮箱与许可证字段为草稿占位，合入前需由仓库维护者确认。

### P0 示例

若世界状态有效、数据新鲜、导航可用、血量与弹药充足，且没有确认敌人，
规则决策器会返回 `Patrol`。看到目标但 IFF 尚未确认时仍保持原选择；
确认敌人后才可能选择 `Pursue`。数据过期、急停或状态不合法时安全门返回 `Hold`。
这些优先级和阈值是演示值，不代表比赛规则或实车参数。

---

## P1：决策原因（2026-10-30）

本轮保留 P0 的技能选择、评分、阈值和 `decide(world, mask)` 接口，
为获胜技能记录 `DefaultPatrol / ConfirmedEnemy / LowAmmo / EmptyAmmo / LowHp`。
没有正分候选时返回 `Hold + NoPositiveScore`；该原因只说明评分结果，
不代表导航一定故障。安全门拦截时，原有异常原因覆盖战术选择原因。
`Selected` 保留供旧调用者使用，原有枚举值不重新编号。
提供 `decision_reason_name()` 将原因转换为稳定英文文本，demo 同时打印意图和原因。
测试覆盖原因与意图的一致性、评分竞争、同分顺序、mask 排除与安全门覆盖。
ROS 输入输出和技能执行留待后续实现。

### P1 连续决策：撤退滞回

新增有状态重载 `run_decision(world, now_ms, state, config)`，调用者为每台机器人
保存独立的 `DecisionState`，不得每次调用重新创建；由同一线程串行调用。
原无状态接口与评分逻辑保留，调用旧接口不会获得防抖效果。
血量不高于进入阈值时锁定撤退，恢复到退出阈值及以上时解除；
默认进入 30%、退出 50%，均为演示参数，不是比赛规则。
锁定期间撤退优先于追击、巡逻和补给评分；导航不可用则 Hold，仍保留锁定。
急停、无效或过期数据立即 Hold，且不更新锁定，避免坏数据错误解除撤退。
阈值必须为有限数，且满足 0 <= 进入 < 退出 <= 1；错误配置返回 InvalidConfig。
恢复到退出阈值的有效数据会解除锁定并重新运行普通评分。
状态重置由调用者在新会话开始时显式执行 `state = DecisionState{}`。
新增独立连续场景测试与 `foray_hysteresis_demo`，验证边界、断流、急停、导航故障
及多机器人状态隔离。代码注释使用中文。

有状态调用示例（状态在循环外创建）：

```cpp
DecisionState state;
// 每次收到新状态时复用 state；重建它会丢失撤退历史。
Decision result = run_decision(world, now_ms, state);
```

决策原因版本已在用户 Ubuntu 上通过 CTest 1/1 和九场景演示。
本轮滞回版本通过 ARM GCC 的 C++17 语法检查，新增运行测试待 Ubuntu 验证。
重新构建后 CTest 应有两个测试程序；使用 `foray_hysteresis_demo` 查看跨周期行为。

已验证的 P0 基线：用户在 Ubuntu 上完成编译，CTest 1/1 通过，五个 demo 场景正常。
正式开发源码目录为 `D:\ZQU-Foray\foray_decision`，对应 Ubuntu 共享路径
`/mnt/hgfs/ZQU-Foray/foray_decision`；`foray_decision_v1` 保留为迁移前副本。
P0 历史构建目录为 `/home/yilon/foray_build/p0`；迁入正式仓库后，
P1 使用 `/home/yilon/foray_build/p1`；首次迁移需 `cmake --fresh` 重新配置，
避免复用绑定旧源码路径的缓存。
版本通过 Git 分支和提交管理，构建目录不保存源码历史。

## 快速开始

> 下列运行方式属于未来的完整装配；P0 可先按上面的离线测试流程验证。

```bash
# 1. 拉取（仓齐备后改为从元仓 foray_ws 一键拉取）
git clone git@github.com:ZQU-Foray/foray_decision.git
cd foray_decision

# 2. 依赖安装
rosdep install -y -r --from-paths . --ignore-src --rosdistro humble

# 3. 构建
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

# 4. 运行
# （待装配根就绪后补充）
```

## 依赖

| 类型 | 依赖 |
|---|---|
| **自研仓** | X2、L1、L2、L3、L4、L5、X5 |
| **第三方** | BehaviorTree.CPP · （红队 RL，仿真侧）PyTorch / Gymnasium |

## 接口

**唯一接口**（`foray_docs/algorithm_structure.md` §4）：

```cpp
Decision decide(const WorldSnapshot & world, const ActionMask & mask);
```

| 子层 | 频率 | 职责 |
|---|---|---|
| L5-a 战术层 | 1–5 Hz | 选技能。**RL ∥ 规则，同一接口可互换** |
| L5-b 技能层 | 10–50 Hz | 展开 + 前置条件检查 + **产出 `ActionMask`** |
| L5-c 安全门 | 事件驱动 | 指令仲裁 · 开火授权 · IFF |

## `mask` 必须进接口（本仓最关键的签名决策）



因为 `(state, mask) → action` 正是 **masked policy** 的标准形式。

把 mask 放进接口，让 FSM / 行为树 / 效用打分 / RL **结构上完全同构**：



- 对 RL：mask 逻辑训练与部署**共用同一份代码** → 消除「训练-部署不一致」这个最大的 RL 工程坑

- 对规则：mask 即「前置条件检查」

- **两者共用同一个 mask 计算函数（由 L5-b 提供）**



## 安全纪律



- **RL 只能输出意图**，安全包络由 L5-b / L5-c 强制，**不可由 RL 自觉**

- 训练时也必须施加 mask 与观测噪声

- 步兵开火必须人工授权；**安全门不得由 RL 或视觉模块自行放宽**



## 机间协同（X5）



- 共享的是**态势语义**，不是原始点云

- 一致性模型：**最终一致** + 时间戳 + 置信度（非强一致）

- **绝不在实时路径上**；本地感知优先级永远高于共享信息

- 带宽分级：`敌方位置+置信度` ≪ `占据栅格增量` ≪ `降采样点云` ≪ `原始点云`



## 对局仿真（临时）



轻量对局仿真（**无物理引擎**的区域级随机博弈）起步期放本仓，成熟后拆出 `foray_battle_sim`。

硬性要求：输出的 `WorldSnapshot` schema 与实车**完全一致**；单局耗时 << 1 s；同种子可复现。

## 上下游

| 方向 | 对象 |
|---|---|
| **上游**（本仓依赖谁） | `foray_interfaces` · `foray_platform` · `foray_vision` |
| **下游**（谁依赖本仓） | `foray_robots` · `foray_ws` |

## 参考

- [算法结构](https://github.com/ZQU-Foray/foray_docs/blob/main/algorithm_structure.md)
- [仓库结构](https://github.com/ZQU-Foray/foray_docs/blob/main/repository_structure.md)
- [组织贡献指南](https://github.com/ZQU-Foray/.github/blob/main/CONTRIBUTING.md)

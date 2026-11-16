# 开发计划

## P0 草稿进度（2026-10-28）

- [x] 建立离线 C++17 决策核心与独立测试
- [x] 实现 L5-b 基础动作 mask（五个演示技能）
- [x] 实现 L5-a 规则效用打分，保留 `decide(world, mask)` 签名
- [x] 实现 L5-c 急停、状态有效性、时间戳、mask 与 IFF 的基础复核
- [x] 在具备 C++17 编译器的环境完成 P0 构建与执行测试
- [ ] 对齐 `foray_interfaces` 正式数据类型与时间戳约定
- [ ] 接入 ROS 2、导航/执行反馈、裁判系统和完整开火授权

验证记录：Windows 上的 CMake 4.3.4 已可配置项目；现有 ARM 交叉编译器已将
`foray_decision_core` 编译为静态库，全部源文件与测试文件通过 C++17 语法检查。
随后用户在 Ubuntu VMware 中完成 P0 原生构建，CTest 1/1 通过，五个 demo 场景
输出符合预期（对话截图验证）。ARM 交叉工具链本身不能在 Windows 上运行该程序。

## P1 决策原因（2026-10-30）

- [x] README 定义本轮原因语义与范围
- [x] 新增获胜技能原因，保留原有枚举值、评分与函数签名
- [x] demo 同时打印意图和原因，覆盖补给、急停和无正分候选
- [x] 增加意图/原因一致性、同分、mask 排除、安全门覆盖测试
- [x] 在 Ubuntu 重新构建并执行决策原因测试：2026-10-30 用户截图确认 1/1 通过、九个 demo 场景正常

P1 本机验证：现有 ARM GCC 对四个核心源文件、demo、测试执行 C++17
`-Wall -Wextra -Wpedantic -fsyntax-only` 检查通过，无诊断。
此结果仅为编译前端检查，尚未运行新增测试；Windows 未发现原生 C++ 编译器，
WSL 未安装发行版；随后用户已在 Ubuntu VMware 完成原因版本的运行验证。

## P1 撤退滞回（2026-10-30）

- [x] README 明确双阈值、异常保留、导航失效和配置校验语义
- [x] 增加调用者持有的 DecisionState 和有状态入口，旧入口行为保持
- [x] 增加连续血量 demo 与独立场景测试，所有代码注释改为中文
- [x] 五个核心源文件、两个 demo 和两个测试通过 ARM GCC C++17 语法检查，无警告诊断
- [x] Ubuntu P2 截图中滞回测试通过，连同决策与巡逻测试共 3/3

P0/P1 已保存到本地提交 `9737f92`，作者 YL808925，未推送。

## P2 巡逻技能树与调度（2026-10-31）

- [x] README 明确巡逻、异步取消、失败锁存与未实现技能的边界
- [x] 定义非阻塞导航后端与可注入反馈的 MockNavigation
- [x] 实现 BehaviorTree.CPP 4 XML 与节点、技能调度器
- [x] 增加巡逻循环、有限重试、超时取消、急停和不支持技能测试
- [x] Windows 便携 Zig/Clang + BT.CPP 4.6.2 完整构建，CTest 三程序全部通过
- [x] 按仓库 .clang-format 统一 C++ 排版，clang-format 18 检查通过
- [x] 用户 Ubuntu Jazzy BT.CPP 4.10.0 配置修复后 CTest 3/3（对话截图）

Ubuntu 配置反馈：已找到 BT.CPP 4.10.0，但硬编码的 BT::behaviortree_cpp 不存在。
已改为检测 ROS 命名空间、独立安装命名空间和无命名空间目标，打印实际选项。
根因是安装导出目标差异，不能把本机独立构建的别名当作 ROS 的导出契约。
修复验证：独立目标配置重新构建后 3/3 测试通过；仅含 ROS 命名空间目标的本机
夹具配置和链接成功，巡逻测试通过，另两项在该临时路径被系统阻止启动。
夹具使用 4.6.2 库，只验证目标名称分支，不代替用户 Ubuntu 4.10.0 的实际构建。

技能树构建为可选开关，默认关闭，现有离线核心继续独立构建。
本轮暂不实现 Nav2 适配器及 Retreat/Pursue/Resupply 技能，不假报执行成功。
P1 滞回已在本机原生运行通过，不再只有语法验证；Ubuntu 确认仍待补充。
本机临时第三方依赖补了 minitrace 静态安装导出以支持 Windows 工具链，
没有修改行为树运行代码。巡逻 demo 被 Windows 应用控制策略阻止启动，未绕过；
执行逻辑已由 patrol_test 覆盖，Ubuntu demo 待验证。

当前正式源码：`D:\ZQU-Foray\foray_decision`，后续在此目录持续迭代。
Ubuntu 源码：`/mnt/hgfs/ZQU-Foray/foray_decision`。
迁移后 Ubuntu 本地构建：`/home/yilon/foray_build/p1`（首次使用 `cmake --fresh`）。
`foray_decision_v1` 保留为恢复副本。
用户验证 `~/ZQU-Foray/foray_decision` 是指向正式共享目录的软链接，
因此 CMake 记录主目录下的软链接路径也仍读取同一份 Windows 源码。

本版只覆盖算法原型。原任务列表中的 3v3 哨兵技能、完整安全门、区域矩阵、
轻量仿真仍未完成，不能因为原型存在而勾选整项。

## P3 五技能与 ROS 原型（2026-11-01）

- [x] 新增 Hold/Retreat/Resupply/Pursue XML，保留 Patrol
- [x] 配置撤退/补给点、等待确认与超时、追击目标有效性与取消后重规划
- [x] 有状态决策保持补给意图，低血量撤退优先，完成反馈解除保持
- [x] 增加本仓 PrototypeWorld/PrototypeDecision 消息、C++ ROS 节点
- [x] 增加 YAML、launch、模拟发布器和 ROS 话题冒烟测试
- [x] Windows 原生四组离线 CTest 全通过；Python ruff/black 与 C++ 格式检查通过
- [x] Ubuntu 编译 FORAY_BUILD_ROS=ON，四组 CTest 通过，ROS 冒烟测试 OK（2026-11-01 用户截图）

ROS 环境位于用户 Ubuntu 虚拟机，用户已完成 ROS 节点编译和通信冒烟测试；
四组离线 CTest 与独立 ROS 冒烟测试均通过，两者的验证范围不同。
新增 ros-runtime.yml 用于后续 PR/手动构建验证，尚未推送或执行。
P3 源码仍在正式共享目录，Ubuntu 使用独立 ~/foray_build/p3 构建安装。
本轮未接平台 RoboLink、正式 foray_interfaces 或真实 Nav2，不驱动硬件。

## P4 有限失败恢复（2026-11-01）

- [x] README 明确恢复预算、取消屏障、会话重置与诊断消息变更
- [x] 新增独立 FailureRecovery，接入 ROS 运行层的执行反馈
- [x] 新增树级失败去重、冷却边界、预算耗尽、技能隔离与真实执行器闭环测试
- [x] 整理 integration.md 对接讨论清单，不冻结外部契约
- [x] Windows 原生五组 CTest 全通过，新增测试覆盖实际技能树与取消超时后恢复
- [x] Ubuntu p4 五组 CTest 通过（0.11 s），ROS 冒烟测试 OK（1.400 s），2026-11-01 用户截图确认

预算耗尽仅保持并提供诊断，当前无在线恢复服务；ROS 节点重启会开启新会话。
真实换路、换点、平台桥接与 Nav2 适配不属于本轮实现。

## P5 比赛与机器人生命周期安全门（2026-11-06）

- [x] 在内部 WorldSnapshot 与 PrototypeWorld 增加比赛阶段、存活/阵亡/虚弱状态
- [x] L5-b mask 与 L5-c 安全门均按 Running + Alive 失败闭合
- [x] 增加未知值、未开赛/结束、阵亡、虚弱和伪造 mask 的离线测试
- [x] 阵亡、虚弱或离开运行阶段时清除上一生命阶段的行为锁定
- [x] 模拟发布器、ROS 冒烟输入、demo 与既有技能测试补齐生命周期字段
- [x] ARM GCC C++17 严格语法检查通过，无诊断
- [x] Ubuntu p5 离线 CTest 5/5 与 ROS 冒烟测试 OK（2026-11-07 用户截图）
- [ ] 定义正式裁判系统 ROS 业务消息并替换 PrototypeWorld 边界
- [ ] 实现虚弱解除任务；点位与解除反馈未确认前保持 Hold

## 原有长期任务

优先推进用户确认的 RMUL 2027 3V3 适配（规则基线与页码见 README）：

- [x] 比赛阶段、存活/阵亡/复活虚弱状态与基础权限约束
- [x] 删除哨兵低弹药补弹原型；低弹量不再触发补弹导航
- [ ] 区分允许发弹量与物理存弹量，并接正式裁判字段
- [ ] 三控制区、占领反馈和控制度驱动的任务与路线选择
- [x] 开局任务原型：入口→出口→主控制区点位→等待独立占领反馈；默认关闭
- [ ] 对接真实地图点位、隧道走廊约束、正式占领反馈与真实导航后端
- [ ] 确定占领后留守/巡逻、受阻替代路线与追击中断策略
- [ ] 禁区与非冲撞追击目标约束，火控锁定及热量接口
- [ ] 核对正式通信协议的字段可用性；3V3 不启用多机通信

- [ ] 定义 `WorldSnapshot` / `ActionMask` / `Decision`（对齐 `foray_interfaces`）
- [ ] 实现 L5-b 技能层与 mask 计算函数（含 3v3 哨兵 4–5 态技能）
- [ ] 实现规则决策器（效用打分），跑通统一签名
- [ ] 实现 L5-c 安全门（指令仲裁 + 开火授权 + IFF）
- [ ] 起草区域划分表 + 转移时间矩阵
- [ ] 搭轻量对局仿真最小模型

## P6 开局任务原型（2026-11-07）

- [x] 核心开局优先级、单局完成标志、安全中断与新局重置
- [x] 行为树分段路点与占领反馈等待；导航失败复用原有恢复流程
- [x] ROS 原型字段和默认关闭的参数入口
- [x] 新增独立路点、占领反馈、超时和中断测试
- [x] Ubuntu 全新 p7 构建目录完成 P6 源码编译，CTest 6/6 通过（2026-11-07 用户截图）
- [ ] P6 版本 ROS 冒烟测试（p7 安装环境）
- [ ] 真机地图点位、走廊约束和裁判占领数据适配

## P7 导航 dev 核心适配（2026-11-14）

- [x] 可选编译导航 dev 源码并实现 NavigationBackend 的启动、反馈、取消映射
- [x] ROS 节点可选消费 map/odom 并发布 cmd_vel；默认仍使用 mock
- [x] 加载导航参数与隧道区域表，新增离线适配器测试
- [x] ARM GCC C++17 语法检查通过（适配器与测试）
- [x] 修复 p8 首次链接失败：静态导航核心以 PIC 构建，供共享适配器链接
- [x] Ubuntu p8 编译成功，CTest 7/7 通过（2026-11-14 用户截图）
- [x] 新增隔离 ROS 域冒烟脚本，发送模拟地图/位姿/状态，检查速度与急停归零
- [x] Ubuntu p8 CTest 7/7 和隔离域 ROS 冒烟 PASS：速度输出、急停归零（2026-11-14 用户截图）
- [ ] 到达反馈和连续任务切换端到端验证
- [ ] 动态障碍、定位坐标与底盘速度接口联调

## P8 哨兵补弹原型清理（2026-11-14）

- [x] 删除补弹意图、评分、状态锁定、行为树与 ROS 原型补弹字段
- [x] 更新低弹量测试：低弹量不触发补弹，零弹量禁止追击
- [x] ARM GCC C++17 核心与测试语法检查通过；Python 脚本语法检查通过
- [x] Ubuntu p9 全量 colcon 构建、CTest 7/7 与两个 ROS 冒烟测试通过（2026-11-16 用户截图）
- [ ] 后续独立设计补给区回血和复活虚弱解除任务

## 当前 Agent State

P8_RESUPPLY_REMOVAL_UBUNTU_VALIDATED

## Before Snapshot

历史基线 commit hash: 300b886（恢复前记录）
当前分支: feat/offline-decision-reasons（从 origin/dev 创建）
P5 基线提交: ae2e2aa；Ubuntu p5 五组 CTest 和 ROS 冒烟测试通过（用户截图）。
P6 功能提交: 15324fc；全新 p7 目录编译并通过 CTest 6/6。先前 p6 构建的技能测试异常，
可能与旧环境或产物混用有关；未经定位，不记录为已确认根因。
risk level:    L1

## 模糊点与待确认项

- 本仓接口尚未冻结，任务清单为**方向性**的，落地顺序以 `foray_docs/algorithm_structure.md` §9 演进阶段为准
- 本工作区无法访问 `foray_docs` 正文；须由维护者核对全局算法和仓库结构约束
- P0 的世界状态字段、阈值和优先级均为演示假设，不能直接上车
- 依赖的自研仓尚未建齐，跨仓任务需等对方 `README.md` 明确接口后再启动

## Vector Backend Status

Backend: Markdown
Status:  ready
Environment: 仓库内 Markdown 文档（无外部向量后端）
Index: 本仓 `README.md` / `tree.md` / `decision.md`
Initialization: 2026-02-19
Commit: （首次提交）

## Acceptance Criteria

- [ ] 本仓能独立 `colcon build`（无代码时跳过）
- [ ] CI 绿灯
- [ ] 每个新增模块带独立可执行测试

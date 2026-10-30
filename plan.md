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
- [ ] 在 Ubuntu 编译运行新增滞回测试（预期 CTest 2/2）

本轮仍在原功能分支工作区迭代；未提交未推送，不能视为已保存的 Git 版本。

当前正式源码：`D:\ZQU-Foray\foray_decision`，后续在此目录持续迭代。
Ubuntu 源码：`/mnt/hgfs/ZQU-Foray/foray_decision`。
迁移后 Ubuntu 本地构建：`/home/yilon/foray_build/p1`（首次使用 `cmake --fresh`）。
`foray_decision_v1` 保留为恢复副本。
用户验证 `~/ZQU-Foray/foray_decision` 是指向正式共享目录的软链接，
因此 CMake 记录主目录下的软链接路径也仍读取同一份 Windows 源码。

本版只覆盖算法原型。原任务列表中的 3v3 哨兵技能、完整安全门、区域矩阵、
轻量仿真仍未完成，不能因为原型存在而勾选整项。

## 任务列表

- [ ] 定义 `WorldSnapshot` / `ActionMask` / `Decision`（对齐 `foray_interfaces`）
- [ ] 实现 L5-b 技能层与 mask 计算函数（含 3v3 哨兵 4–5 态技能）
- [ ] 实现规则决策器（效用打分），跑通统一签名
- [ ] 实现 L5-c 安全门（指令仲裁 + 开火授权 + IFF）
- [ ] 起草区域划分表 + 转移时间矩阵
- [ ] 搭轻量对局仿真最小模型

## 当前 Agent State

P1_HYSTERESIS_IMPLEMENTED_PENDING_RUNTIME_TEST

## Before Snapshot

历史基线 commit hash: 300b886（恢复前记录）
当前分支: feat/offline-decision-reasons（从 origin/dev 创建）
Git 状态: 正式仓库已重新克隆，P0/P1 已迁入工作区，尚未暂存、提交或推送。
modified files: 原因枚举、战术层、demo、测试与相关文档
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

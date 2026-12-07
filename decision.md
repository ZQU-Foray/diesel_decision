# 关键工程决策日志

## Decision

Date: 2026-12-07

Context: PR #2（`feat/rmul2027-m1-core`）经审稿人 `RyanZhangK` 代码审查指出三项需在合入前修复的真实代码缺陷，以及 PR 栈 base、旧历史提交数与 CI 覆盖口径问题：
1. `opening_enabled && opening_complete` 后，若中央区 1 Hz 裁判包（`0x0101`）单通道断流超过 2200 ms，`DefendCentral/RecaptureCentral/Pursue` 全部被 mask 掩掉且 `Patrol=false`，导致机器人在断流期间全程退回 `Hold + Stop` 站桩挨打（实测 28 s 561 帧中 516 帧 Hold）；
2. `tactical_layer.cpp` 与 `safety_gate.cpp` 在无已确认敌方目标（`!(enemy_visible && enemy_confirmed)`）时仍可输出 `FirePolicy::BurstFull`/`Conserve`，L5-c 缺少目标性 fail-closed 审核；
3. `tactical_layer.cpp` 的撤退效用仅使用了 `endgame` 与 `high_threat` 两个二值开关，缺少 `README.md` 承诺的剩余时间、控制度差与连续受击 DPS 调制项。

Decision: 在 `feat/rmul2027-m1-core` 原地分三步提交完成整改，同时保持对外协议兼容并同意 PR #2 使用 GitHub Squash 合入 `dev`：
1. **区分 `0x0101` 单通道丢包与数据损坏**：在 `types.hpp` 新增 `central_zone_fields_valid()` 与 `central_zone_corrupted()`；数据损坏（进度 > 5、非法枚举或未来时间戳）继续 fail-closed 停机 `Hold`；单通道丢包/过期且 10 Hz 主状态与导航正常时，放行显式降级保圈 `{DefendCentral, CentralZoneUnobserved, SpinVariable}`（严格屏蔽 `ShortPursue` 离区，L5-c 仅认可显式 `CentralZoneUnobserved` 原因、继续拦截伪造正常防守掩码，`MaintainCentralControl` 保持运行并在 `0x0101` 恢复后无缝自愈）；
2. **火控通道双层 fail-closed 目标性钳位**：在 `select_fire_policy()`（L5-a）与 `enforce_safety()`（L5-c）双重强制无已确认敌方目标或 `Skill::Hold` 一律钳位 `FirePolicy::HoldFire`；
3. **撤退连续效用公式**：引入 `[0, 1]` 连续残局权重 `compute_endgame_hold_weight()`（最后 30 s 线性窗 × 控制度领先 `0..120` 衰减，依据 RMUL 2027 往返补给+回满约 10.6 s 的实测耗时）与连续 `dps_norm + heavy_bonus` 威胁项，在 `Retreat`、`DefendCentral`、`RecaptureCentral` 评分中连续调制（同时在注释与测试中明确最后 10 s 打平 10% HP 留圈不撤退的 10.6 s 往返时间依据）；
4. **严格区分 CI 与本机验证口径**：在 `README.md` 明确列明 `ci.yml`（Humble 核心 3 项）、`skills.yml`（Jazzy 8 项）、`ros-runtime.yml`（Jazzy 8 项 + `smoke_ros_runtime.py`）与本机 Ubuntu 传 `-DDIESEL_NAV_SOURCE_DIR`（9 项 + `smoke_diesel_ros_runtime.py`）的各自边界。

Breaking Changes: 无破坏性 API 变更；`0x0101` 非损坏单通道断流的行为由 `Hold` 升级为降级 `DefendCentral (CentralZoneUnobserved)`，无确认目标时的 `fire_policy` 收紧为 `HoldFire`。

Validation: 已新增覆盖 28 s（561 帧）`0x0101` 断流 0 帧 Hold 与恢复自愈、L5-c 目标性钳位 `HoldFire`、连续时间/控制度差/DPS 三维度撤退调制单测；本机 `clang-format`（31 文件）、GCC 15 `-Wall -Wextra -Wpedantic`（22 源文件）与 `ruff` 全绿；2026-12-07 用户已在 Ubuntu ROS 2 Jazzy `~/foray_build/diesel_m1` 复测确认 `colcon build`、`ctest` **9/9 PASS（0.40 s）**、`smoke_ros_runtime.py`（OK，1.507 s）与 `smoke_diesel_ros_runtime.py`（PASS）全部通过。

## Decision

Date: 2026-12-06

Context: 组织仓库已统一更名为 `diesel_*`（`ZQU-Foray/diesel_decision` 的 `dev` 分支已合入 PR #1 `490fde0`，将 `.foray-layer` 改为 `.diesel-layer`），同时兄弟仓 `diesel_navigation` 采用 `include/diesel/nav/*.hpp`、`namespace diesel::nav`、`Apache-2.0` 许可及 `smoke_*.py` 冒烟脚本命名。原 `test/ros_runtime_test.py` 与 `test/diesel_ros_runtime_test.py` 命名会触发 `.github/workflows/ci.yml` 中无 ROS 环境的 `test-python`（`pytest -v`）作业导入 `rclpy` 失败。

Decision: 用户确认合入 `dev` 前执行全仓 `diesel_decision` 命名同步与 CI 阻碍项修复：
1. 将本地 `origin` 指向 `https://github.com/ZQU-Foray/diesel_decision.git` 并无冲突合并 `origin/dev`（`490fde0`），保留组织名 `ZQU-Foray` 与文档仓名 `foray_docs`；
2. 采用与 `diesel_navigation` 一致的主流命名规范：ROS 包名与 CMake 项目改为 `diesel_decision`，头文件迁至 `include/diesel/decision/*.hpp`，C++ 命名空间改为 `diesel::decision`，CMake 开关与导出目标改为 `DIESEL_BUILD_SKILLS`、`DIESEL_BUILD_ROS`、`diesel_decision_core`、`diesel_decision_skills`、`diesel_decision_nav_core`、`diesel_decision_nav_backend`、`diesel_decision::`、`diesel_decision_node`、`diesel_mock_world`；
3. 更新 `package.xml` 维护者为 `YL808925 <2455356265@qq.com>`、许可证为 `Apache-2.0`；
4. 将两个 ROS 冒烟脚本重命名为 `test/smoke_ros_runtime.py` 与 `test/smoke_diesel_ros_runtime.py`（并将 `os.environ` 移入 `main()` 消除 `ruff` E402），同步更新 `.github/workflows/skills.yml` 与 `.github/workflows/ros-runtime.yml`；
5. 本地执行全部静态校验后，交由用户在 Ubuntu `~/foray_build/diesel_m1` 完成全量 `colcon build`、`ctest`、两项冒烟及 `clang-format` / `ruff` / `black` 校验后再推送并发起目标为 `dev` 的 PR。

Breaking Changes: ROS 2 包名（`foray_decision` → `diesel_decision`）、头文件路径（`foray_decision/*.hpp` → `diesel/decision/*.hpp`）、C++ 命名空间（`foray_decision` → `diesel::decision`）、CMake 选项/目标/导出命名空间（`FORAY_BUILD_*` → `DIESEL_BUILD_*`，`foray_decision::` → `diesel_decision::`）、节点与参数 YAML 根键（`foray_decision_node` → `diesel_decision_node`、`foray_mock_world` → `diesel_mock_world`）以及冒烟脚本路径全部变更；调用方与下游工作空间须全新构建并更新引用。

Validation: 本机已完成全部 22 个 C++ 源文件/示例/测试的 `arm-none-eabi-g++ -std=c++17 -Wall -Wextra -Wpedantic -fsyntax-only` 零警告检查、XML/YAML/ROS 消息/Python/命名卫生交叉校验，以及 `clang-format --dry-run --Werror` / `ruff check .` / `black --check --diff .` 全部通过；2026-12-06 用户已在 Ubuntu ROS 2 Jazzy 全新目录 `~/foray_build/diesel_m1` 确认 `colcon build`、`ctest`（9/9）及 `smoke_ros_runtime.py` / `smoke_diesel_ros_runtime.py` 全部通过。

## Decision

Date: 2026-12-06

Context: 结合《2027 RMUL 比赛规则手册 V1.0.0（20261015）》与《2027 通信协议 V1.0.0（20261029）》以及本机五个 `diesel_*` 仓源码审计，发现现有原型存在五处关键错配与赛场风险：(1) `0x0101` 为 1 Hz 且不下发 0–5 占领进度，现有 250 ms 统一超时会触发周期性误报 Hold；(2) `hysteresis.cpp` 在 `opening_enabled` 下绕开了 `decide(world, mask)` 统一策略层；(3) `FailureRecovery` 会话级累计 3 次永久 `RecoveryExhausted` 会导致整局变砖；(4) `Weak` 写死 Hold 未实现无敌冲补给区解虚弱闭环；(5) `OpeningCapture` 打断即回隧道入口、`DefendCentral` 站桩不躲 42mm、缺少剩余时间/控制度差/受击 DPS/多通道正交意图。此外用户评估过 421M 文本模型 `Jev/Laya` 与无独显 Ryzen 7840HS 平台的算力/模态匹配度。

Decision: 用户拍板冻结 M1 重构方向并接受破坏性升级内部原型契约与测试：
1. 在 `feat/rmul2027-m1-core` 分支推进 M1（先将 12-02 文档改动独立提交至 `feat/offline-decision-reasons`）；
2. 保留 `BehaviorTree.CPP 4`，将 7 棵割裂小树重构为 1 棵 `ReactiveFallback` 主树（`sentry_main.xml`）+ Blackboard + 子技能树；
3. 放弃 `Jev/Laya` 421M 文本模型，锁定“动态连续效用打分 + 区域候选点评分”为主力，M3 视轻仿真收益决定是否在同源 `ActionMask` 上接入轻量 Masked PPO/MLP；
4. 保留 `decide(world, mask)` 统一签名，升级 `WorldSnapshot`（真实 2027 字段与分级看门狗）、4 通道正交 `Decision`（`NavIntent + ChassisMode + AimPolicy + FirePolicy`）、`PrototypeWorld/Decision.msg` 与全部离线测试；底盘变速小陀螺采用高层 `ChassisMode` 交由 MCU 功率闭环执行；
5. 补给区回血与解虚弱统一采用“回满血（100%）再出山”；短距前压默认离中央区中心 ≤2.5 m、禁入对方补给禁区、单次 ≤5 s；M1 防守躲弹先使用 YAML 候选点集闭环，M2 再接 Costmap 动态评分；
6. 同步在 `integration.md` 输出面向 `diesel_interfaces / diesel_platform / diesel_navigation / diesel_localization / diesel_vision_backend` 的源码核实接口诉求清单。

Breaking Changes: `WorldSnapshot`、`Decision`、`DecisionConfig`、`Skill`、`DecisionReason`、`SkillExecutorConfig`、`FailureRecoveryConfig`、`PrototypeWorld.msg`、`PrototypeDecision.msg` 及行为树 XML 结构将在 M1 各逻辑单元中同步演进，调用方与消息使用者须重新构建。

Validation: 本条为需求冻结与跨仓接口清单提交，尚未改动 C++ 运行代码；后续每完成一个代码单元执行 `arm-none-eabi-g++ -std=c++17 -Wall -Wextra -Wpedantic -fsyntax-only` 检查并交付 Ubuntu `colcon build` + `ctest` 复核。

2026-12-06 Commit 2 落地：`types.hpp` 新增 4 通道正交意图（`ChassisMode / AimPolicy / FirePolicy`）、2027 真实协议分通道观测与分级看门狗参数（1 Hz=2200 ms、3 Hz=1000 ms、10 Hz=400 ms、定位=250 ms）；新增 `state_estimator` 实现红蓝方中心对称镜像、复活虚弱 30 s 无敌推导机、中央区 0–5 进度积分校准与 42mm 受击 DPS 估计，并新增 `foray_state_estimator_test`。全部 21 个 C++ 源文件/测试通过 `arm-none-eabi-g++ -std=c++17 -Wall -Wextra -Wpedantic -fsyntax-only` 零警告检查；运行时 `ctest` 待 Ubuntu 执行。

2026-12-06 Commit 3 落地：统一 L5-b/a/c 链路，彻底消除 `hysteresis.cpp` 绕开 `decide()` 的架构分裂；`Weak` 安全门放行 `RecoverWeakness` 且强制 `AimPolicy::None + FirePolicy::HoldFire`；撤退与解虚弱默认回满血（100%）出山；中央区观测切至 1 Hz `max_event_age_ms=2200 ms`；实现残局最后 15 s 拼控区调制、42mm 高威胁提前撤退、有条件短距前压（2.5 m 半径 + R45 禁区围栏 + 5 s 上限）与 4 通道硬安全钳位（隧道禁陀螺、低缓冲能量切 `EcoSave`、近 260 热限软停火）。全部核心源码与测试通过 ARM GCC C++17 严检。

2026-12-06 Commit 4 落地：重写自愈型 `FailureRecovery v2`——以 20 s 滑动时间窗 + 2s→4s→8s 指数退避替代整局永久耗尽锁死；保留 Hold/Idle 取消确认屏障；任务成功、复活与新局自动清理失败窗口；`OpeningCapture` 连续失败自动输出 `should_bypass_tunnel()` 建议切换绕外路；冷却期间仅停底盘、不切断云台自卫索敌与火控建议。通过 ARM GCC C++17 严检。

2026-12-06 Commit 5 落地：将 7 棵割裂原型 XML 收束为单一 `behavior_trees/sentry_main.xml`（`ReactiveFallback` 主树 + 标量黑板端口 `{requested_skill}/{goal_frame}/{goal_x}/{goal_y}/{goal_yaw}` + 8 个 `_autoremap="true"` 子技能树，支持 Groot2 可视化）；`SkillExecutor` 补齐 `RecoverWeakness` 回满等待、开局按定位断点续行与 `TunnelBypassed` 绕外路、中央区离区自动拉回与多点躲 42mm 轮换、蓝方坐标自动中心对称镜像；修复 `DieselNavigationBackend` 位姿超时硬编码与运行中重发静态图误取消问题；同步升级 `PrototypeWorld/Decision.msg`、`decision_node.cpp`、`decision.yaml`、模拟脚本与全部 C++/Python 测试。全量 C++17 严检、XML 节点交叉校验、YAML 参数核对、ROS 消息字段核对与 Python 编译检查全部通过；待 Ubuntu 虚拟机执行 `colcon build`、`ctest`（预期 9 组）与两项 ROS 冒烟验收。

2026-12-06 Ubuntu M1 首次联测反馈：`colcon build` 一次通过，`ctest` 8/9 通过、`ros_runtime_test.py` 返回 OK；仅 #7 `foray_all_skills_test` 在 `full HP after weakness clear must succeed` 失败。根因：无状态 `compute_action_mask` 与 `enforce_safety` 在 `hp_ratio == 1.0` 时提前屏蔽了 `RecoverWeakness`，导致 `SkillExecutor` 在 `WaitForWeaknessCleared` 收到满血帧返回 `SUCCESS` 前就把请求拦成了 `Hold`。修复：无状态前置放行与 `Retreat` 保持一致（`Alive && navigation_available`），继续由有状态 `compute_action_mask(world, state, ...)` 严格门控 `weakness_recovery_active`。

2026-12-06 Ubuntu M1 复测验收（用户确认，基于 `b8aa42f`）：`~/foray_build/m1` 构建成功，`ctest` 9/9 全部通过，`ros_runtime_test.py` 与 `diesel_ros_runtime_test.py` 两项 ROS 冒烟均通过。验证范围覆盖 M1 离线决策核心、态势估计器、自愈恢复、单主树 `sentry_main.xml` 与模拟 ROS/导航闭环；真实裁判串口、真实电控 RoboLink、定位 TF/动态障碍与场地标定点位仍在后续跨仓联调范围。

## Decision

Date: 2026-12-02

Context: 源码级接口审计发现定位健康契约有明确 pose_valid，但当前导航 ROS adapter 尚未接 localization TF 或任务 action/cancel feedback；视觉 wire schema 的绝对时间与后端单调时间不同，后端快照结构缺 schema 中 track id/target_class，且无 IFF。

Decision: 不直接序列化视觉 backend 内部结构为协议消息，也不把当前 goal_pose/cmd_vel demo 视为可接入决策执行器的完整导航契约。先定义时钟域映射、轨迹 ID/类别来源、敌我身份来源和导航任务终态反馈，再进入 ROS adapter 实现。

Validation: 核对 localization 的 LocalizationState.msg、MapMeta.msg、conversion.cpp 与 localization_node.cpp；navigation 的 README、nav_node.cpp；interfaces 的 vision.yaml/生成消息；vision backend 的 world_snapshot.hpp 和 tracker 接口。当前 Windows 环境未发现 C++ 编译器及 ROS 2，未运行构建或测试。

## Decision

Date: 2026-12-02

Context: 用户确认决策仓需保留，其余旧名依赖 checkout 可删除并按新名重克隆。本机原有定位、导航、视觉、接口和 platform checkout 与正式仓名/当前 dev 存在差异。

Decision: 清理旧名依赖目录并将 `diesel_interfaces`、`diesel_platform`、`diesel_localization`、`diesel_navigation`、`diesel_vision_backend`、`diesel_simulation`、`diesel_ws` 的 dev 分支浅克隆到规范名目录。保留 `foray_decision`。以新 checkout 为后续审阅基线，并在 integration.md 起草跨仓接口矩阵。

Validation: 七个 checkout 均在 dev，HEAD 与远端核实 SHA 一致，`git status --short` 无修改。克隆/重检未运行 ROS/Gazebo 构建。

## Decision

Date: 2026-12-02

Context: 当前 `diesel_ws/dev` 的 `.repos` pin platform `58e617f`，但远端 platform dev 已到 `467e9d1`；manifest 尚未收录 localization/navigation/simulation/decision/robots。`diesel_decision/dev` 仍为初始化状态，接口契约尚未冻结；导航、视觉 ROS 接线也有明确缺项。

Decision: 不在决策仓内直接修改 workspace 仓或把临时 pin 当成已批准基线。先记录经远端核实的 dev SHA 与接口边界，形成供 workspace/接口 owner 评审的提案；接口冻结并通过 workspace 固定版本构建后，再进行字段适配和整链优化。

Validation: 对 `diesel_interfaces`、`diesel_ws`、`diesel_simulation`、`diesel_localization`、`diesel_navigation`、`diesel_platform`、`diesel_vision_backend`、`diesel_decision` dev 做远端 SHA 核验并浅克隆/审阅 README、计划、依赖清单、构建入口和相关源目录。未运行 ROS 2 Humble/Gazebo 构建。

## Decision

Date: 2026-12-02

Context: 远端 refs 核验后审阅了当前 `diesel_interfaces`、`diesel_ws` 与 `diesel_simulation` 的 dev 源码。接口仓的决策接口和裁判消息仍未冻结；workspace `.repos` 已 pin platform 58e617f，但当前 platform dev 为 467e9d1，且尚未纳入定位/导航/仿真/决策/装配仓。仿真明确提供定位和导航的整链验收入口。

Decision: 阶段 0 的接口基线以当前 dev 源码状态为准，不沿用旧名接口 README 的描述作为最新事实。仿真验收采用 diesel_simulation 的 A2/A3/A6 既定口径。跨仓构建前需由 workspace 维护流程评审 `.repos` 更新和新增自研仓 pin，不能仅把分支名当作可复现集成版本。

Validation: 三仓以 shallow clone 检出各自 dev SHA，审阅 README、接口计划、`.repos`、VERSIONS.md、仿真需求与源文件列表。未运行 ROS/Gazebo 构建，当前 Windows 执行环境不能据此宣称仿真验收通过。

## Decision

Date: 2026-12-02

Context: 用户明确算法组依赖仓库位于 ZQU-Foray 组织，开发以各仓 `dev` 分支为基线；指定 `diesel_localization`、`diesel_navigation`、`diesel_vision_backend`、`diesel_platform` 与 `diesel_simulation` 的 `dev` 链接，并补充历史仓库已改名，当前仓统一使用 `diesel_*` 命名。通信协议由 `diesel_platform` 承载。用户希望按阶段执行、验收并持续优化，并提出本地部署决策模型。

Decision: 新增跨仓哨兵集成总计划，按仓库基线、接口契约、离线规则基线、platform/裁判状态、定位导航、视觉态势、仿真优化、本地模型评估、整车验收排序。决策模型先离线评估和影子运行，只有达到目标硬件时延/资源及相对规则基线收益门槛后才允许进入受约束的战术意图链路。正式跨仓接口和仿真入口需从各仓 `dev` 源码核实并在 workspace 清单锁定。

Validation: 计划对照本仓 README、plan.md、integration.md 与用户提供的仓库职责、链接和迁名说明编写。正式仓库名称及职责映射依据用户提供的信息；本机旧名 checkout 的 remote 对应关系、消息字段、构建入口和运行测试仍需源码核实。

## Decision

Date: 2026-12-02

Context: 阶段 0 本机审计发现多个旧名 checkout 的 Git remote 仍指向 `foray_*` URL，与用户提供的当前 `diesel_*` 仓库链接不一致。部分历史 README 还反映接口初始化中、协议候选并存和导航/视觉接线未完成。

Decision: 将这些本机快照仅作为历史实现参考，不把其提交 SHA 当作 diesel 仓库基线。正式集成基线须来自当前 diesel remotes 的 `dev` 分支，并由 workspace 元仓锁定。先核实接口仓和 platform 的权威协议状态，再进入跨仓字段冻结。

Validation: `git remote -v` 与 `git rev-parse` 已对本机 `diesel_platform`、旧名接口/定位/导航/视觉仓核验；未执行 fetch 或修改任何依赖仓。仿真和 workspace checkout 本机未发现。

## Decision

Date: 2026-11-18

Context: 用户在 Ubuntu 完成平台/自瞄联合构建命令后的截图显示自瞄后端
CTest 13/13 通过。现有自瞄 `WorldSnapshotData` 含单目标世界系轨迹、装甲板号、
置信度、跟踪状态和单调时间戳；本仓 Pursue 需要地图目标及明确敌我确认。

Decision: 记录自瞄离线测试结果，但不将装甲板号推断为敌我身份，
也不在缺少 world→map 变换约定时填充导航目标。先与视觉/态势装配层确认
敌我、坐标系、源失效语义，再实现边界适配与 ROS 测试。

Validation: 截图显示自瞄 CTest 13/13；没有显示平台核心 CTest 完整结果，
也不证明 ROS 自瞄节点或发射链路已接通。

## Decision

Date: 2026-11-18

Context: 用户指出 `foray_platform` 已改为 `diesel_platform`。先前检查只比较
旧本地 `foray_platform` 副本与新自瞄仓，因此误判平台依赖名不匹配。

Decision: 以 GitHub 当前 `diesel_platform` dev 为依据复核，确认
`src/diesel_platform_core` 定义 `diesel_platform_core` 包，并导出
`diesel_platform::link`；两者与自瞄 dev 的 `find_package` 和链接目标一致。
保留旧目录作为历史副本，不修改或删除；后续集成以新仓为准。

Validation: 已克隆 `diesel_platform` dev（`58e617f`）并核对 CMake/包文件；
名称层面的阻碍不存在。Ubuntu 联合构建与运行尚未执行。

## Decision

Date: 2026-11-18

Context: 用户确认哨兵主要在中央区占领、防守并对敌输出。接口草案写入时
自瞄仓尚未克隆；随后已在本地检查 `foray_auto_aim` 的 `dev` 分支。

Decision: 先在 README 和 integration.md 定义留守与输出并行的边界。
决策器只提供高层搜索/跟踪或目标偏好意图；自瞄反馈目标状态与健康度，
发射许可由独立火控安全链判定。现阶段不新增未确认的 ROS 话题、协议字段
或直接开火动作，也不让 `Pursue` 默认抢占中央区控制任务。

Validation: 对照当前 `WorldSnapshot`、`PrototypeDecision` 与对接清单确认
现有接口只有目标导航与诊断输出，没有自瞄/发射契约。自瞄 dev 版提供
`AimPipelineResult.snapshot` 和 `NativeControlFeedback` 的 C++ 接口，但未提供决策器
可直接订阅的 ROS 节点，且控制环仅发送云台有效位，不发送发射命令。
此处曾以旧本地 `foray_platform` 副本误判包/目标名冲突；上方 2026-11-18
更正条目已按当前 `diesel_platform` dev 核对。此条未修改运行代码。

## Decision

Date: 2026-11-16

Context: 用户补充本队哨兵不上台，另外两个非中央控制区有台阶；哨兵主要负责
中央控制区占领及对敌方输出伤害。这是本队机器人能力与任务分工信息，
不能直接推广为赛规对所有哨兵的限制。

Decision: 后续哨兵策略不分配两侧台阶控制区占领任务；中央区控制与对敌输出
作为并行目标设计。离区追击与发射许可仍需自瞄、裁判状态、安全约束及队内
策略确认；现阶段不把“输出伤害”误实现为自动离区或直接开火。本条只更新需求，
未改变 P10 技能树或 ROS 接口。

Validation: 与用户当前补充的队内任务说明一致；导航通行区域和射击链路待实测。

## Decision

Date: 2026-11-16

Context: 开局成功后原有策略会回到通用巡逻/追击，中央区失控也不会回占。
单独的 `main_zone_captured` 布尔值不能表达当前控制状态或观测时效。

Decision: 在内部快照与 ROS 原型消息中增加独立中央区观测，含双方进度、激活、
己方控制状态、有效性及源时间戳；进度依比赛规则 V1.0.0 §3.3.4 限定为 0～5。
开局完成需旧占领确认与新鲜己方控制反馈同时成立。之后己方控制选择
`DefendCentral`，失控选择 `RecaptureCentral`；两者以开局路线末点为暂定目标，
回占无需再次穿隧道，到达不等于控制成功。缺失、过期或非法观测保持，
低血量、急停和生命周期门控优先。未修改外部导航与裁判仓。

Validation: ARM GCC C++17 对核心及离线测试完成语法检查；新增行为树与
ROS 节点随后在用户 Ubuntu p10 环境运行验证：2026-11-16 截图显示 CTest 8/8
通过，原型 ROS 冒烟 OK，导航速度输出及急停归零 PASS。新增 XML 已通过解析检查，
既有 Python 测试脚本语法检查通过。截图未包含完整构建日志；正式裁判字段映射、
自瞄输出与赛场点位仍未验证。

## Decision

Date: 2026-11-16

Context: 用户确认哨兵开局经过隧道占领中央控制区，之后优先留守防守。
现有 OpeningCapture 完成后返回通用评分，复活虚弱状态只允许 Hold；两者
均不能覆盖已确认的赛季任务。

Decision: 先在 README 固定任务边界，再分逻辑单元补中央区观测、防守、失控
回占与虚弱解除。占领/解除虚弱必须靠独立新鲜反馈确认，导航到达不能代替。
中央区失控不重新执行仅用于开局的隧道路线。保留急停、异常状态和导航取消
优先级；追击不得默认抢占中央区任务。场地坐标和阈值待实测与团队决策。

Validation: 对照用户提供的 2027 比赛规则 V1.0.0 §3.3.2、§3.3.4、
§3.3.5.2 与当前技能代码完成设计审查；本条未修改运行逻辑。

## Decision

Date: 2026-11-14

Context: 2027 RMUL 3V3 哨兵的弹丸在准备阶段预装，比赛阶段初始允许发弹量
750，局内不能增加。原型 Resupply 将低弹量误解为可返回补给点补弹。

Decision: 移除 Resupply 意图、效用分数、持续锁定、行为树、补弹点配置和
PrototypeWorld 的补弹可用/完成字段。低弹量继续普通任务，零弹量屏蔽追击；
保留原型 ammo 输入供追击门控。补给区回血和复活虚弱解除需要独立任务及反馈，
不能复用补弹完成条件。本次修改内部 C++ 和 ROS 原型接口，使用方须重编译。

Validation: ARM GCC C++17 对核心、示例和对应测试语法检查通过；Python 脚本
语法检查通过。2026-11-16 用户截图确认 Ubuntu p9 的 CTest 7/7 通过，
`ros_runtime_test.py` 返回 OK，`diesel_ros_runtime_test.py` 返回导航输出速度与
急停归零 PASS；截图未显示完整构建日志，不能据此断言所有构建选项均已验收。

## Decision

Date: 2026-11-14

Context: 导航 dev 已有 NavEngine 状态机与 ROS map/odom/cmd_vel 原型，现有
goal_pose 话题没有任务 ID、取消确认或完成反馈，无法直接满足决策器导航契约。

Decision: 在决策仓新增可选的进程内 NavEngine 适配器，不改导航仓 ROS 话题协议。
保留 mock 为默认；显式启用 diesel 时要求导航参数、车种参数和隧道区域表，
由单线程 ROS 节点提供地图和 map 位姿，适配器负责开始、轮询与同步取消清零。
位姿超过原型 250 ms 看门狗后报失败并清零速度。动态障碍和底盘控制接口暂不接入。

Validation: ARM GCC 对适配器与独立测试完成 C++17 严格语法检查；Ubuntu ROS 编译、
CTest 和运行时端到端尚待验证。

2026-11-14 Ubuntu p8 首次构建在链接 `libforay_diesel_backend.so` 时失败：
`libforay_diesel_navigation.a` 中 `nav_engine.cpp.o` 的 `R_X86_64_PC32` 重定位
不能用于共享库。将本仓封装的静态导航目标设为 `POSITION_INDEPENDENT_CODE ON`；
修复后仍需 Ubuntu 重新编译和测试，不能把 CTest 的 `Not Run` 视作逻辑测试失败。
随后用户在同一 p8 目录重新编译成功，CTest 7/7 全通过（2026-11-14 截图）。
这是适配器离线与构建验证，尚不能证明 map/odom/cmd_vel 的 ROS 运行链路。

安装闭环复核发现 `foray_diesel_backend` 受 ament 的共享库设置影响，原型只把
节点安装进 install，运行时可能缺该共享库；改为静态链接进节点。
新增本机隔离 ROS 域冒烟脚本，验证速度输出与急停归零；Ubuntu 结果待反馈。
2026-11-14 用户截图确认 p8 CTest 7/7 与该脚本 PASS。可认定模拟环境里的
“决策状态 → 导航目标 → 导航速度 → 急停归零”链路已接通；到达反馈、换目标、
真实地图和实车运动不在此次测试覆盖范围。

## Decision

Date: 2026-11-07

Context: 哨兵开局经过隧道占主控制区为已确认战队任务；导航与裁判正式接口尚未完成。

Decision: 新增默认关闭的 OpeningCapture 原型意图，用三个可配置地图位姿分别表示
隧道入口、出口与占领点；到达后必须等待独立占领反馈，超时算执行失败。
普通追击不抢占，低血量撤退和生命周期安全门可中断；重新进入从入口执行。
占领反馈在本局锁存完成，下一局在非 Running 阶段清除。完成后暂交还原通用策略。
导航失败复用现有 FailureRecovery。当前路点顺序无法证明导航路径遵守隧道走廊，
正式导航适配需提供路径约束或路径验收。所有坐标和等待阈值均非赛规规定值。

Validation: 独立开局测试覆盖策略优先级、路点顺序、占领等待/超时和撤退中断。
2026-11-07 用户截图确认全新 `~/foray_build/p7` 编译成功，CTest 6/6 通过。
此前 p6 构建发生旧技能测试 `invalid pointer` 与开局断言失败；新目录正常，
提示环境或增量产物混用，但尚未定位确切原因。p7 的 ROS 冒烟测试尚未执行。

## Decision

Date: 2026-11-06

Context: 真实导航尚未形成可替换后端，但 3V3 决策仍缺比赛阶段、阵亡和复活虚弱约束。
裁判系统计划直接接入上位机，正式 ROS 业务消息尚未冻结。

Decision: 先在内部快照与 PrototypeWorld 增加比赛阶段和生命状态；默认 Unknown，
只有 Running + Alive 才开放非 Hold 技能。L5-b 与 L5-c 双重检查，未知数值失败闭合。
阵亡、虚弱或离开运行阶段会清除上一生命阶段的连续行为锁定。虚弱阶段暂时 Hold，
不复用语义不匹配的 Retreat/Resupply；待己方补给区点位和解除反馈确定后新增任务。
正式链路由上位机裁判数据解析器产生 ROS 业务状态，再由适配器构造 WorldSnapshot；
决策仓不解析裁判底层帧，PrototypeWorld 仍仅用于原型验证。

Reason: 生命周期权限不依赖真实导航，能先阻止未开赛、阵亡或虚弱机器人继续执行
旧技能；Unknown 默认值也会暴露遗漏字段，而不是静默沿用 P4 行为。

Validation: ARM GCC 对核心、两个核心测试和 demo 执行 C++17 严格语法检查通过。
Windows 缺少可运行的本机 C++ 编译器；Ubuntu P5 CTest 和 ROS 冒烟测试待执行。

## Decision

Date: 2026-11-01

Context: 用户明确哨兵开局经过隧道占领主控制区，“洞”指隧道。

Decision: 将路线与占领目标作为赛季开局任务记录于 README；暂不将“主控制区”
自动绑定某个官方区域或坐标。后续以分段导航和占领反馈实现，不用导航到达替代占领。
追击中断、受阻替代路线与占领后行为保持待确认，本轮未修改代码。

## Decision

Date: 2026-11-01

Context: 用户确认参加 2027 联盟赛 3V3，并提供 20261015 V1.0.0 比赛规则与制作规范。

Decision: README 记录此赛制为适配基线，明确局内不可增加哨兵允许发弹量、
不允许多机通信、三个控制区和复活虚弱机制。现有 Resupply 与 X5 仅保留通用原型
语义，不宣称可用于本赛制；本轮不改运行代码或既有测试。
后续先实现比赛与机器人生命周期、权限约束、区域任务，再联调正式业务消息。

Validation: 已提取相关完整页面，并渲染核对哨兵参数表、回血复活和控制区机制原页。
规则参数来源见 README；尚未获得 2027 官方通信协议，不能据赛规推断字段均可读。

## Decision

Date: 2026-11-01

Context: 外部导航与自瞄未齐备，现有执行器失败锁存没有运行层恢复闭环。

Decision: 在战术与执行之间加入 FailureRecovery，按技能累计会话失败预算。
首次失败后派发 Hold，等待实际 Hold/Idle 和冷却后有限重试；耗尽则保持。
重复失败报告不重复计数，取消超时不释放后端、不消耗新一轮重试。
不修改撤退/补给锁定，不实现未经地图验证的自动换点；成功和意图切换不重置预算。
ROS 原型状态追加 dispatch_reason 与 skill_failures，需要重建全部消息使用者。
integration.md 仅为接口讨论稿，正式跨仓定义仍归 foray_interfaces。

Reason: 用明确预算防止永久失败被无限重试，同时保留执行器的取消确认屏障。

Validation: Windows 原生五组 CTest 全部通过。新增测试覆盖预算边界、重复反馈、
取消确认前禁止恢复、取消超时不反复扣预算，以及实际 XML 失败后重试成功。
首次测试错误假设树内三次重试在同一 tick 完成，已按跨周期语义修正测试。
2026-11-01 用户 Ubuntu p4 五组 CTest 全通过（0.11 s），ROS 冒烟测试 OK
（1.400 s，对话截图确认）。未包含真实 Nav2、平台或硬件联调。

## Decision

Date: 2026-11-01

Context: 用户要求补齐五技能并接入 ROS，但正式跨仓接口和 Nav2 适配尚未提供。

Decision: 保留战术核心无 ROS 依赖，扩展同一调度器与导航抽象。
新增四个技能 XML；补给和恢复等待有明确反馈与超时，追击只导航到新鲜地图目标。
补给意图在有状态入口保持至确认或不可用，撤退优先。
使用 FORAY_BUILD_ROS 开关构建本仓局部原型消息和 rclcpp 节点，默认模拟导航。
源 ROS 时间只用于检验消息年龄，核心看门狗使用本机 steady 接收时间；过期数据不伪装新鲜。
正式接口确定后由边界适配替换原型消息，不修改平台协议或驱动执行器。

Validation: Windows 四组离线 CTest 通过，含五技能与状态保持；2026-11-01 用户
Ubuntu Jazzy 编译安装成功，四组 CTest 通过，独立 ROS 冒烟测试返回 OK。
ROS 冒烟测试覆盖节点通信、源过期、断流与急停，不包含真实导航与电控联调。
clang-format 关闭自动生成英文命名空间注释，避免覆盖用户要求的中文注释。

## Decision

Date: 2026-10-31

Context: 用户 ROS Jazzy 已找到 BT.CPP 4.10.0，但 BT::behaviortree_cpp 链接目标不存在。

Decision: 在 find_package 后使用 TARGET 检测 ROS/ament 命名空间、独立构建命名空间
以及无命名空间目标，选用真实存在的导出目标。缺失时打印包导出列表并明确失败。

Reason: 上游源码构建的 ALIAS 与安装包导出的 IMPORTED 目标不是同一契约，
Windows 独立构建测试不能证明 ROS 打包目标名称相同。

Validation: 独立安装路径 3/3 测试通过；只有 ROS 命名空间目标的夹具完整构建、
巡逻测试通过。夹具其余两项未能启动；Ubuntu 4.10.0 修复后结果仍待用户验证。

## Decision

Date: 2026-10-31

Context: 用户要求先保存当前版本，再实现巡逻技能树、调度器与模拟导航闭环。

Decision: P0/P1 已提交为 9737f92。技能执行作为可选库依赖 BehaviorTree.CPP 4，
不让战术核心依赖树框架。导航后端接口隔离真实 ROS/Nav2；模拟器由调用时间推进。
先实现 Patrol；其他意图取消旧任务后报告 Unsupported，避免声称已经执行撤退。
取消确认前始终占用后端，即使取消超时也不释放；失败锁存直到意图改变。
RL 后续通过相同 Decision 接口复用技能执行层。

Reason: 先验证异步生命周期和中断语义，再接跨仓正式接口，保留已有离线测试。

Alternatives: 发送新目标覆盖旧目标；在 halt 回调里阻塞等待取消。

Rejected: 覆盖目标难以确定旧任务是否停止；阻塞 halt 会拖慢安全响应与决策周期。

Validation: Windows 便携 Zig/Clang + BT.CPP 4.6.2 完整构建，三个测试程序通过。
临时依赖静态导出修正仅用于本机，第三方源码不进入本仓；Ubuntu 依赖包待验证。
现有与新增 C++ 代码按仓库 .clang-format 做机械格式化，未改变原有决策行为。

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

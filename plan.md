# 开发计划

系统集成的阶段顺序、跨仓依赖和验收门槛见 [execution_plan.md](execution_plan.md)。后续执行以该文档为总路径，本文件继续记录逐阶段进度与证据。

## M3.6.1：实车调车加固与选做项 5 隧道考核（2026-12-31 启动）

分支：`feat/rmul2027-onboard-prep`（接续 M3.6 基线 `515ab0f`，面向真车下地渐进调速、现场建图快速标定与选做项 5 隧道 × 3 考核）。

- [x] Commit 1（`bc3ada7`）：在 `README.md`、`plan.md`、`decision.md` 冻结 M3.6.1 需求与工程决策
- [x] Commit 2（`0e08d4a`）& Commit 5（`3b97b1f`）：`decision.yaml` 与 `decision_node.cpp` 新增 `assessment_start_paused`、运行时速度/加速度覆盖、`assessment_frame_offset`、`/cmd_vel` 非有限拦截与禁用默认信号处理器后的 `SIGINT`/`SIGTERM` 双发零速刷出
- [x] Commit 3（`68297ed`）：修复 `assessment.launch.py` `nav_dir` 与扩展参数，新增 `assessment_tunnel.yaml`（`scenario:=tunnel` 离散往返 3 次）、现场绕桩标定 CLI `scripts/generate_slalom_profile.py` 与 `test/test_generate_slalom_profile.py`，同步 `CMakeLists.txt` 与 `tree.md`
- [x] Commit 4（`825934b`）& 验收：扩展 `smoke_assessment_ros_runtime.py` 覆盖启动暂停/放行与 `2.2 m/s` 限速，在 `ubuntu22-vm`（Ubuntu 22.04.5 + ROS 2 Humble）完成 Suite A（12/12 `0.93 s` + `smoke_ros_runtime.py` OK `1.965 s`）、Suite B（干净无定位构建 14/14 `8.33 s` + `smoke_assessment_ros_runtime.py` PASS + `assessment.launch.py` `slalom`/`field`/`tunnel` 3 趟通关 `21.22 s`/自定义 `start_paused` 全通）、Suite C（14/14 `8.52 s` + `SUITE_C2_PASS` 含 `SIGINT` 瞬时刷零）、Suite D（`clang-format` 47/47、`black` 11/11、`ruff`、`pytest` 7/7 `0.28 s`、`verify_m1.py` 5/5 66 参数全绿，残余节点 `0`），补充实车 5 步调车清单并推送分支

## M3.6：2027.1.6 完整形态考核包（2026-12-26 启动）

分支：`feat/rmul2027-onboard-prep`（接续 M3.5 基线 `c9c6ca2`，落实用户拍板的方案 A：内嵌 `NavEngine` 跑全自动绕桩 + RViz2 四要素可视化 + 开源合规）。

- [x] Commit 1（`210d491`）：在 `README.md`、`plan.md`、`decision.md` 冻结 M3.6 需求与工程决策，补齐仓根 Apache-2.0 `LICENSE` 与第三方开源依赖声明
- [x] Commit 2（`1293846`）：扩展 `DieselNavigationBackend` 支持连续多航点 A* 拼接 + 前向单调滑窗跟踪、动态障碍自动重规划、`invalidate_pose()` 与膨胀代价图只读导出 + 6 m × 1 m 绕桩闭环单测
- [x] Commit 3（`34a8c21`）：升级 `diesel_decision_node` 接入免裁判考核模式、`cmd_vel_frame` 车体系旋转、可选 `diesel_localization_ros`（`localization/state` + `dynamic_obstacles`）、`/decision/emergency_stop` 与 RViz2 四要素可视化话题
- [x] Commit 4（`8c745a5`）：新增 `assessment_slalom.yaml` / `assessment_field_demo.yaml`、`sentry_nav_assessment.rviz`、`launch/assessment.launch.py`、`scripts/assessment_sim_harness.py` 与 `test/smoke_assessment_ros_runtime.py`
- [x] Commit 5（`f46f117`）& Commit 6（`5525ad6`）：实测优化 2.5 cm 大图 `route_guard_` 代价图缓存（4× 加速）与 `ros2 launch` 参数解析，并修复 `diesel_localization_ros` 仅链接 `rosidl_typesupport_cpp` 目标避免上游可执行目标导出冲突
- [x] Ubuntu 22.04.5 + ROS 2 Humble（`ubuntu22-vm`）全量实测验收：Suite A（`ci-ros2.yml` `AUTO` **12/12 PASS** `0.85 s` + `smoke_ros_runtime.py` OK `1.828 s`）、Suite B（Release **14/14 PASS** `7.52 s` + `smoke_assessment_ros_runtime.py` PASS `min_cone=0.508 m / min_dyn=0.550 m` + `assessment.launch.py` `slalom`/`field` 联跑通过）、Suite C（`diesel_localization_ros` 联合构建 **14/14 PASS** `7.60 s` + 活体 `LocalizationState` 失定位 fail-closed/恢复与 `DynamicObstacleArray` 清零 PASS）、Suite D（`clang-format` 47/47、`black` 9/9、`ruff`、`pytest` 3/3、`verify_m1.py` 5/5 全绿，残余节点 `0`），同步更新文档并推送远端

## M3.5：跨进程局部代价查询与结构化视觉语义预置（2026-12-19 启动）

分支：`feat/rmul2027-onboard-prep`（切自 PR #6 已审阅基线 `cde6cf8`，与 PR #6 隔离，待 PR #6 合入 `dev` 后同步）。

- [x] Commit 1：在 `README.md`、`plan.md`、`decision.md` 冻结 M3.5 需求与工程决策
- [x] Commit 2：实现纯 C++17 `LocalCostmapQuery`（`OccupancyGrid2D` 精确欧氏膨胀 + `DynamicObstacleCircle` 500 ms TTL/空数组清空/重复时间戳不续期/全量 fail-closed）与 `diesel_local_costmap_query_test`，并补充真实 STEP 地图验证与 `tree.md` 同步
- [x] Commit 3：升级结构化视觉目标语义（`types.hpp` fail-closed 枚举与字段、`StateEstimator` 本地 IFF/Heavy42mm/高台识别、L5-b/a/c 高台禁追击留守可射击、`DefendPointScorer` 速度提前量与蓝方对称）及回归单测
- [x] Commit 5（2026-12-20）：对齐 2027 常规链路无敌方血量事实，将 `AimPolicy::PreferLowHp` 更名为 `AimPolicy::PreferNearest` 并同步 `analyze_trace.py` 与文档复测
- [x] Ubuntu 22.04.5 + ROS 2 Humble 全量实测验收（`ci-ros2.yml` `AUTO` **12/12 PASS** `0.83 s` + `smoke_ros_runtime.py` OK `2.051 s`；`M3-A` Release **14/14 PASS** `6.74 s` + `diesel_real_map_demo` 4 场景 0 碰撞 + 双 ROS 冒烟 PASS + `pytest` **3/3 PASS** `0.08 s`；`clang-format 23.1.5` 47/47、`black 26.10.1` 6/6、`ruff`、`check_naming.sh` `rc=0`、`verify_m1.py` 全绿，2026-12-19 实测）

## PR #3 / PR #4 审阅缺陷清零（2026-12-07，整合于 `feat/rmul2027-m3a-realmap`）

分支：`feat/rmul2027-m3a-realmap`（PR #3/#4 已按减少零碎 PR 约定撤回，全部已核实缺陷直接在本分支清零；PR #2 `feat/rmul2027-m1-core` 保持独立等待 Review/合并至 `dev`）。

- [x] Commit 1（`f4fc203`）：同步 PR #2 核心修复（`0x0101` 单通道超时降级、`HoldFire` fail-closed、连续撤退效用）并修复 `tactical_layer` 弹量节流死代码与隧道仅 X 轴外扩、`hysteresis` 急停/失鲜清 `eco_save_active`
- [x] Commit 2（`a1a009a`）：`MapCellCost` 默认 fail-closed、`MaintainCentralControl` 独立计时 `last_defend_shift_ms`、`no_tunnel.yaml` 补全开局路线、`decision_node.cpp` 补全中文参数 Doxygen 与 `mock` 告警
- [x] Commit 3（`e40f3a0`）：`BattleSim` 独立地面真值安全预言机、`TunnelBlocked` 隧道走廊命中与 `tunnel_corridor_ticks`、真实障碍 `CostQuery`、物理底盘陀螺角速度 `spin_omega_rad_s` 模型与 CLI 构建模式/边界标注
- [x] Commit 4（`d3cf523`）：`trace_logger_test` 补齐磁盘 JSONL 解析离线重放测试；`analyze_trace.py` 拆分安全门/恢复层统计并对缺失/负值延迟显式告警（3/3 Python 单测通过）
- [x] Commit 5（`ec57bb9`）：补齐 `InvalidWorld`/`StaleWorld`/`LifecycleUnknown` 清零 `eco_save_active` 与 ROS 战术阈值参数启动全量校验
- [x] Commit 6（`8e11a84`）：同步修正 `README.md`、`decision.md`、`plan.md` 口径（`40 J → 32 J`、撤除失效 `n=40` 与非 Release 耗时结论、明确 CI 与本机范围边界）
- [x] Commit 7（`d9fd98a`）：修复新独立安全预言机捕获的 `StateEstimator` 滞后 10 Hz 血量 fail-open 覆写 `Dead` 缺陷并补充回归测试
- [x] 本机 Ubuntu ROS 2 Jazzy 以 `-DCMAKE_BUILD_TYPE=Release` 全量复测通过（`ctest` 13/13 `5.74 s`、`pytest` 3/3、`diesel_battle_sim_cli 20` 与 `--compare 4000` 全组 0 违规、`diesel_real_map_demo` + `analyze_trace.py` 与两项 ROS 冒烟通过，2026-12-08 SSH 实测）

## M3-A：真实 RMUL 2027 STEP 地图全链路闭环（2026-12-06 启动）

分支：`feat/rmul2027-m3a-realmap`（基于 `feat/rmul2027-m2-tuning` `53edf28`，M2.5 已 6/6 CI 全绿）。

- [x] 盘点 `diesel_navigation` 核心引擎源码（`nav_engine.cpp` / `costmap.cpp` / `regions.cpp` / `astar_planner.cpp`）并实测真实 `rmul_2027.pgm` 各关键点离墙净空
- [x] Commit 1：冻结 M3-A 需求与工程决策，按官方 `RMUL2027_3V3_V1.0.0.stp` 校准 `retreat_point`、`enemy_supply_forbidden` 与参考开局路点
- [x] Commit 2：扩展 `DieselNavigationBackend`（静态底图与动态障碍分离、运行时 `set_tunnel_enabled`、膨胀 `query_map_`、`current_path()`），同步接入 `diesel_decision_node` 与单测
- [x] Commit 3：新增真实 STEP 地图全链路闭环测试 `test/real_map_integration_test.cpp` 与中文诊断 CLI `examples/real_map_demo.cpp`（4 场景 + 黑匣子导出）
- [x] 本机 `clang-format` / `ruff` / GCC 15 全量严检与 Ubuntu ROS 2 Jazzy `~/diesel_build/diesel_m3a` `colcon build` + `ctest` **13/13 PASS**（22.81 s）+ `diesel_real_map_demo` + `analyze_trace.py` + 两项 ROS 冒烟实测验收（2026-12-07 用户截图确认）
- [x] 完成 Discussion #15 就绪改造：`CMakeLists.txt` 改为 `AUTO`/`ON`/`OFF` 自适应 + `$ORIGIN/..` RPATH 硬化；清零全仓 `check_naming.sh` 命名残留并对齐文档漂移（2026-12-08 Ubuntu 四矩阵 `ws_auto` 11/11、`OFF/OFF` 6/6、无 BT4 降级 6/6、`diesel_m3a` 13/13 + 3/3 pytest + 双 ROS 冒烟 + `clang-format 23.1.5` / `black` / `ruff` / `check_naming.sh` 全绿）
- [x] 响应 PR #6 审阅完成全仓 **ROS 2 Humble** 统一：合并 `origin/dev`（`03f5bd6` 组织可复用 `ci.yml`），将 `skills.yml` / `ros-runtime.yml` 与文档统一至 `ubuntu-22.04` + `ros:humble` + `ros-humble-behaviortree-cpp`（4.11.1），并在全新 Ubuntu 22.04.5 LTS + ROS 2 Humble 开发机通过 `ci-ros2.yml` 复现（11/11）、`skills.yml`（11/11）、`M3-A`（13/13 + 3/3 pytest + 双冒烟）与全量静态门禁（2026-12-13）
- [x] 完成全链路对抗性审查并清零 8 项安全门/位姿有限性/受击去重/配置校验/时钟倒退/取消超时归因/ROS `0x0101` fail-closed 缺陷及回归单测；在 Ubuntu 22.04 ROS 2 Humble 验证 `ci-ros2.yml`（11/11 PASS + `smoke_ros_runtime.py` OK `4.562 s`）与 `M3-A`（13/13 PASS `8.54 s` + `pytest` 3/3 + 双冒烟 PASS，0 残余节点）及全量门禁通过（2026-12-13）

## M2.5：策略精调与黑匣子中文复盘工具（2026-12-06 启动）

分支：`feat/rmul2027-m2-tuning`（基于 `feat/rmul2027-m2` `09a006a`，M2 PR 已 6/6 CI 全绿）。

- [x] Commit 1：冻结 M2.5 需求与工程决策（`README.md`、`plan.md`、`decision.md`）
- [x] Commit 2：实现底盘缓冲能量滞回防抖（`eco_save_active` / `buffer_energy_eco_exit_j`）与 1 号重装 42mm 集火压制 + 单元测试 + YAML 同步
- [x] Commit 3：升级 `diesel_battle_sim_cli` 支持中文场景战报、同种子对照（`--compare`）与黑匣子导出（`--dump-trace`）
- [x] Commit 4：新增纯 Python 标准库黑匣子中文复盘脚本 `scripts/analyze_trace.py` 与 `test/test_analyze_trace.py`（接入 CI `pytest`）
- [x] Commit 5：修复黑匣子时间轴暴露的出隧道禁陀螺 Bug、删除 `BattleSim` 硬编码 `0.70` 减伤偏置改用 0.35 s 弹道飞行位移判中、收窄节能滞回带至 `25 J → 32 J`（`e236cc9`、`20f201f`）
- [x] Ubuntu `~/diesel_build/diesel_m2` 全量构建、`ctest` **12/12 PASS**（1.96 s）、去偏 40 局对照与 `scripts/analyze_trace.py` 中文复盘实跑通过（2026-12-06 用户截图确认）
- [x] 本机 `clang-format --dry-run --Werror`（41 文件）、`ruff` 与纯 Python 复盘单测全部通过

## M2：动态防守评分、轻量 2D 对局仿真、黑匣子与战术包（2026-12-06 启动）

分支：`feat/rmul2027-m2`（基于 `feat/rmul2027-m1-core` `1675504`，PR #2 已 6/6 CI 全绿）。

- [x] Commit 1：冻结 M2 需求与架构决策（`README.md`、`plan.md`、`decision.md`）
- [x] Commit 2：实现中央区动态候选点评分器（`DefendPointScorer` + `CostQuery` 抽象 + `DieselNavigationBackend` 代价桥接 + `SkillExecutor` 集成）+ 独立单测
- [x] Commit 3：实现 2027 RMUL 3V3 轻量 2D 对局仿真（`diesel_battle_sim` 库 + 场景库 + 100 局蒙特卡洛基线 CLI + 回归 CTest）
- [x] Commit 4：实现结构化 JSONL 决策黑匣子记录与离线回放验证，并接入 `diesel_decision_node`（`trace_log_path`）
- [x] Commit 5：新增多套赛场战术包（`config/profiles/{balanced,aggressive,no_tunnel}.yaml`）与 `launch` `profile` 参数支持
- [x] 修复 `BattleSim` 敌方压制血量与 100 W 功率闭环模型（`c45be0c`）
- [x] Ubuntu `~/diesel_build/diesel_m2` 全量构建、`ctest` **12/12 PASS**（1.84 s）、`diesel_battle_sim_cli 20`（120 局 `violations=0`，单周期 ~2.1 μs）及两项 ROS 冒烟通过（2026-12-06 用户截图确认）
- [x] 本机 `clang-format --dry-run --Werror`（41 文件）与 `ruff` 全绿通过
- [ ] 待 PR #2 合入 `dev` 后合并 M2（或发起 M2 PR 指向 `dev`）

## M1：2027 RMUL 3V3 哨兵决策重构（2026-12-06 启动）

分支：`feat/rmul2027-m1-core`（基于 `750fde5`）。

- [x] Commit 0：归档 12-02 阶段 0 文档改动并切出 M1 分支
- [x] Commit 1：同步 `README.md` M1 需求、`integration.md` 五仓接口诉求清单、`decision.md` 破坏性演进留痕与 `plan.md`
- [x] Commit 2：重构 2027 真实协议类型、分级看门狗与态势估计器（红蓝镜像、虚弱推导、中央区进度、受击 DPS）+ 单测
- [x] Commit 3：统一 L5-a/b/c（消除 `hysteresis.cpp` 分裂）、实现 6 态动态效用与 4 通道正交 `Decision` + 单测
- [x] Commit 4：重写自愈型 `FailureRecovery v2`（滑动窗退避、穿洞切外路、复活/新局重置）+ 单测
- [x] Commit 5：重构单一 `ReactiveFallback` 主行为树（`sentry_main.xml` + Blackboard）、开局断点续行、圈内躲弹、ROS 原型节点与全量测试
- [x] 修复 `RecoverWeakness` 满血完成帧门控（`b8aa42f`）
- [x] Ubuntu 虚拟机执行 `colcon build` + 全量 `ctest`（9/9 PASS）+ `ros_runtime_test.py`（OK）+ `diesel_ros_runtime_test.py`（PASS）（2026-12-06 用户确认）
- [x] 切换 `origin` 至 `ZQU-Foray/diesel_decision.git` 并无冲突合并 `origin/dev`（`490fde0`，同步 `.diesel-layer`）
- [x] 全仓命名迁移至 `diesel_decision`（`include/diesel/decision/`、`diesel::decision`、`DIESEL_BUILD_*`、`diesel_decision_node`、`diesel_mock_world`、`package.xml` Apache-2.0），通过 22 个 C++ 源文件 GCC 15 严检（`c338ecc`）
- [x] 重命名 ROS 冒烟脚本为 `test/smoke_ros_runtime.py` 与 `test/smoke_diesel_ros_runtime.py` 并同步 `.github/workflows/*.yml` 与项目文档
- [x] Ubuntu `~/diesel_build/diesel_m1` 复测 `colcon build` + `ctest`（9/9 PASS）+ `smoke_ros_runtime.py`（OK）+ `smoke_diesel_ros_runtime.py`（PASS）（2026-12-06 用户确认）
- [x] 本机通过 `clang-format --dry-run --Werror`、`ruff check .` 与 `black --check --diff .`
- [x] 推送分支并发起指向 `dev` 的 PR（PR #2，6/6 CI 全绿，`1675504`）

## 系统集成计划启动（2026-12-02）

### 规范名 dev 依赖 checkout

- [x] 清理旧名依赖 checkout，保留决策仓（现已统一为 `diesel_decision`）
- [x] 在 `D:\ZQU-Foray` 按规范仓名重克隆七个依赖仓 `dev`，核验 SHA 与工作区干净
- [x] 基于当前源码在 `integration.md` 起草跨仓接口矩阵
- [x] 从消息和 ROS adapter 源码核实定位有效性、TF、导航反馈、视觉时间域/轨迹字段差异
- [ ] 接口 owner 评审矩阵并冻结正式消息契约
- [ ] workspace owner 评审 `.repos`/`VERSIONS.md` pin 更新并纳入定位、导航、仿真、决策仓

### 阶段 0 远端基线和源码入口复核

- [x] 查询正式 `diesel_*` 依赖的 `dev` SHA，并与本机可用 checkout 对照
- [x] 审阅 `diesel_interfaces`、`diesel_ws`、`diesel_simulation` 的 README、计划/依赖清单与仿真验收入口
- [x] 审阅 `diesel_localization`、`diesel_navigation`、`diesel_platform`、`diesel_vision_backend`、`diesel_decision` 当前 `dev` 入口与边界
- [x] 形成 `diesel_ws` 版本 pin 和跨仓接口状态的审查提案
- [ ] workspace 维护者评审并更新 `.repos`/`VERSIONS.md`，纳入经确认的定位、导航、仿真、决策集成版本
- [ ] 以评审后的固定版本执行 Humble 干净构建和仿真验收
- [ ] 接口 owner 冻结决策/裁判与定位、导航、视觉状态契约，再进入阶段 1 字段矩阵

- [x] 建立依赖阶段、逐阶段验收和反馈闭环总计划
- [x] 将本地部署决策模型纳入阶段路径，明确前置条件、影子运行和回退验收
- [x] 阶段 0：盘点本机可用依赖快照的分支、提交 SHA、干净状态及 README 构建/接口摘要
- [x] 阶段 0：核实本机旧名导航、视觉、定位、接口 checkout 的 Git remote，确认它们仍指向更名前的历史仓库 URL
- [x] 阶段 0：只读核验正式仓 `dev`/`main` SHA，确认导航/视觉旧 checkout 与新仓 dev 精确匹配
- [x] 阶段 0：浅克隆并审阅 `diesel_interfaces`、`diesel_ws`、`diesel_simulation` 的当前 dev README/计划/清单
- [ ] 阶段 0：修订前确认 `diesel_ws/.repos` 中 platform 旧 pin，并按元仓规则评审依赖版本组合
- [ ] 阶段 0：将 localization、navigation、simulation、decision、robots 的集成版本纳入可构建 workspace 组合
- [x] 阶段 0：确认 `diesel_simulation` 仿真入口为 `diesel_simulation_bringup navigation_sim.launch.py`，workspace 文档给出 `accept.py ready`
- [x] 阶段 0：确认 `diesel_interfaces` 决策接口待冻结、裁判消息待迁入，platform 候选协议仍有待裁决项
- [ ] 阶段 1：整理逐字段接口矩阵并由接口 owner 评审
- [ ] 阶段 2：统一离线回放场景与规则策略基线指标

## P0 草稿进度（2026-10-28）

- [x] 建立离线 C++17 决策核心与独立测试
- [x] 实现 L5-b 基础动作 mask（五个演示技能）
- [x] 实现 L5-a 规则效用打分，保留 `decide(world, mask)` 签名
- [x] 实现 L5-c 急停、状态有效性、时间戳、mask 与 IFF 的基础复核
- [x] 在具备 C++17 编译器的环境完成 P0 构建与执行测试
- [ ] 对齐 `diesel_interfaces` 正式数据类型与时间戳约定
- [ ] 接入 ROS 2、导航/执行反馈、裁判系统和完整开火授权

验证记录：Windows 上的 CMake 4.3.4 已可配置项目；现有 ARM 交叉编译器已将
`diesel_decision_core` 编译为静态库，全部源文件与测试文件通过 C++17 语法检查。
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

当前正式源码位于本工作区 `diesel_decision` 目录，后续在此持续迭代；
迁移后 Ubuntu 本地构建使用 `~/diesel_build/` 隔离目录（首次使用 `cmake --fresh`）。
早期迁移前恢复副本另行归档，不再作为构建或索引依据；
构建目录仅保存本地编译产物，不纳入仓库版本控制。

本版只覆盖算法原型。原任务列表中的 3v3 哨兵技能、完整安全门、区域矩阵、
轻量仿真仍未完成，不能因为原型存在而勾选整项。

## P3 五技能与 ROS 原型（2026-11-01）

- [x] 新增 Hold/Retreat/Resupply/Pursue XML，保留 Patrol
- [x] 配置撤退/补给点、等待确认与超时、追击目标有效性与取消后重规划
- [x] 有状态决策保持补给意图，低血量撤退优先，完成反馈解除保持
- [x] 增加本仓 PrototypeWorld/PrototypeDecision 消息、C++ ROS 节点
- [x] 增加 YAML、launch、模拟发布器和 ROS 话题冒烟测试
- [x] Windows 原生四组离线 CTest 全通过；Python ruff/black 与 C++ 格式检查通过
- [x] Ubuntu 编译 ROS=ON 开关（已统一更名为 `DIESEL_BUILD_ROS=ON`），四组 CTest 通过，ROS 冒烟测试 OK（2026-11-01 用户截图）

ROS 环境位于用户 Ubuntu 虚拟机，用户已完成 ROS 节点编译和通信冒烟测试；
四组离线 CTest 与独立 ROS 冒烟测试均通过，两者的验证范围不同。
新增 ros-runtime.yml 用于后续 PR/手动构建验证，尚未推送或执行。
P3 源码仍在同一工作区维护，Ubuntu 使用独立 `~/diesel_build/p3` 构建安装。
本轮未接平台 RoboLink、正式 `diesel_interfaces` 或真实 Nav2，不驱动硬件。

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

- [ ] 定义 `WorldSnapshot` / `ActionMask` / `Decision`（对齐 `diesel_interfaces`）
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
- [x] Ubuntu p9 CTest 7/7 与两个 ROS 冒烟测试通过（2026-11-16 用户截图）；截图未覆盖完整构建日志
- [ ] 后续独立设计补给区回血和复活虚弱解除任务

## P9 2027 哨兵技能树任务定义（2026-11-16）

- [x] 确认主控制区为中央控制区，占领后优先留守防守
- [x] 对照赛规梳理开局、控制区防守、失控回占、虚弱解除与安全中断边界
- [ ] 定义中央区与补给区正式观测字段、有效性和独立时间戳
- [ ] 实现中央区留守/失控回占技能与测试；开局三段路线仍需实测卡位
- [ ] 实现复活虚弱解除技能与测试；需修改当前 Weak 只允许 Hold 的安全门
- [ ] 确定追击打断防守、受阻改道、低血量撤退与重新入场参数
- [x] 记录本队哨兵不上台、不承担两侧台阶控制区占领；主要任务为中央区控制与对敌输出
- [ ] 明确留守时自瞄/火控状态输入、输出边界，以及离区追击许可条件
- [x] 写出留守与对敌输出并行的接口草案，明确决策意图不等于发射许可
- [ ] 与自瞄、平台及接口仓负责人逐字段确认后实现适配和联调
- [x] 克隆并审阅自瞄 dev 的 C++ 快照与健康反馈；按当前 `diesel_platform` dev 复核依赖名一致
- [ ] 在 Ubuntu 联合构建 `diesel_platform_core` 与自瞄后端，验证真实编译结果
- [x] 用户 Ubuntu 截图确认自瞄后端 CTest 13/13 通过（2026-11-18）
- [ ] 核对平台核心 CTest 与完整联合构建输出；截图未覆盖
- [ ] 确认敌我身份及 world→map 坐标映射后再实现目标快照适配

## P10 中央区持续控制与回占（原型验证通过）

- [x] 为中央区观测增加独立有效性、时间戳、双方进度/激活和己方控制状态
- [x] 增加留守与失控回占意图、行为树和安全门检查
- [x] 编写失控、过期、撤退、急停及导航取消的独立测试；ARM GCC 语法检查通过
- [x] Ubuntu p10 新增行为树测试与既有回归测试通过，CTest 8/8（用户截图）
- [x] Ubuntu 原型 ROS 与导航适配器隔离域冒烟分别返回 OK、PASS（用户截图）
- [ ] 核对完整 p10 构建日志及 CI；截图未覆盖全量构建输出
- [ ] 正式裁判状态映射和中央区点位由团队联调确定

## 当前 Agent State

M3_6_1_REAL_CAR_READY_HUMBLE_VERIFIED

## Before Snapshot

历史基线 commit hash: 300b886（恢复前记录）
M1 分支起点 commit hash: 750fde5
当前分支: feat/rmul2027-onboard-prep（切自 PR #6 已审阅基线 cde6cf8，含 M3.5 预置、M3.6 完整形态考核包与 M3.6.1 实车调车加固/隧道考核，Ubuntu 22.04 Humble 全量验证通过）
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

- [x] 本仓能独立 `colcon build`（零参数 `AUTO` 模式已在 ROS 2 + BT4 环境通过 `colcon build` 与 `ros2 pkg` 校验；无 BT4 的 Humble 环境自动告警降级至核心与轻量仿真）
- [x] CI 绿灯（核心测试 + Python 单测 + `skills` + `ros-runtime` 均在 `-DCMAKE_BUILD_TYPE=Release` 复验）
- [x] 每个新增模块带独立可执行测试

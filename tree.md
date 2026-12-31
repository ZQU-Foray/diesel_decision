# 目录结构说明

## 目录结构

```
.
├── README.md                本仓定位、接口、上下游
├── AGENTS.md                AI 协作规范
├── plan.md                  开发计划与进度
├── execution_plan.md        哨兵系统跨仓集成、阶段验收与模型评估总计划
├── decision.md              关键工程决策日志
├── tree.md                  本文件
├── LICENSE                  Apache-2.0 开源许可证正文
├── CODEOWNERS               Review 自动分派
├── .diesel-layer            所属层与依赖边界（CI 校验）
├── .gitignore
├── .clang-format            C++ 格式约定（4 空格）
├── CMakeLists.txt           离线构建、可选技能层、BT 导出目标探测与 ament 导出
├── package.xml              ROS 2/colcon 包元数据（diesel_decision，Apache-2.0）
├── msg/                     本仓局部消息，含原型比赛阶段、生命状态与 2027 裁判分通道观测
├── config/
│   ├── decision.yaml        基础运行参数、考核开关默认值与红方标准地图点位
│   ├── profiles/            赛场与考核战术包（balanced / aggressive / no_tunnel / assessment_slalom / assessment_field_demo / assessment_tunnel）
│   └── rviz/                RViz2 四要素考核可视化预设（sentry_nav_assessment.rviz）
├── launch/
│   ├── decision.launch.py   ROS 决策装配，支持 profile 战术包与可选模拟状态输入
│   └── assessment.launch.py 2027.1.6 完整形态考核一键启动（绕桩/场地演示/隧道往返 + 离线仿真 + RViz2）
├── scripts/
│   ├── mock_world.py        循环演示当前意图的 ROS 状态发布器（diesel_mock_world）
│   ├── assessment_sim_harness.py 脱离真车的绕桩/场地/隧道 50 Hz 运动学与 TF/动态障碍离线演练台（diesel_assessment_sim）
│   ├── generate_slalom_profile.py 现场标定 6 m x 1 m 绕桩 YAML 生成器（diesel_generate_slalom）
│   └── analyze_trace.py     纯 Python 标准库 JSONL 黑匣子中文复盘脚本
├── include/diesel/decision/
│   ├── types.hpp            内部快照、2027 裁判分通道与结构化视觉语义、4 通道意图、mask、原因与参数
│   ├── state_estimator.hpp  红蓝自动镜像、复活虚弱推导、中央区进度、受击 DPS 与本地 IFF/高台识别估计器
│   ├── defend_point_scorer.hpp 中央区动态候选点评分器、速度提前量与 CostQuery 地图代价抽象
│   ├── local_costmap_query.hpp 纯 C++17 轻量 2D 局部膨胀代价查询器（静态栅格 + 动态障碍 500 ms TTL）
│   ├── battle_sim.hpp       2027 RMUL 3V3 轻量 2D 对局仿真与蒙特卡洛基线接口
│   ├── trace_logger.hpp     结构化 JSONL 决策黑匣子记录与序列化接口
│   ├── decision.hpp         三层函数与组合入口声明
│   ├── navigation.hpp       非阻塞导航契约与坐标单位
│   ├── mock_navigation.hpp  模拟导航反馈接口
│   ├── failure_recovery.hpp 自愈型滑动时间窗失败恢复与穿洞绕外路接口
│   ├── skill_executor.hpp   技能生命周期与执行报告
│   └── diesel_navigation_backend.hpp 可选导航 dev 核心适配器
├── behavior_trees/
│   └── sentry_main.xml      统一 ReactiveFallback 主行为树 + Blackboard + 8 个子技能树（支持 Groot2）
├── src/
│   ├── skill_layer.cpp      L5-b：动作前置条件、虚弱解封与 2027 短距前压同源 mask
│   ├── tactical_layer.cpp   L5-a：统一 6 态动态效用评分与 4 通道正交意图生成
│   ├── safety_gate.cpp      L5-c：基础安全、生命周期与 4 通道硬安全钳位复核
│   ├── state_estimator.cpp  2027 态势估计器：红蓝镜像、虚弱/进度/受击压力推导
│   ├── defend_point_scorer.cpp 中央区动态候选点评分：障碍过滤、42mm 切向躲弹与滞回
│   ├── local_costmap_query.cpp 精确二维欧氏膨胀与动态障碍快照查询（fail-closed）
│   ├── battle_sim.cpp       2027 RMUL 3V3 轻量 2D 仿真引擎、故障注入与安全不变量核验
│   ├── trace_logger.cpp     单线程 JSONL 决策黑匣子序列化与文件写入
│   ├── decision_engine.cpp  无状态三层调用顺序
│   ├── hysteresis.cpp       有状态锁存编排（滞回/虚弱回满/开局/短距前压计时）
│   ├── mock_navigation.cpp  可控时延、失败与取消反馈
│   ├── failure_recovery.cpp 滑动窗自愈、指数退避、Hold 屏障与穿洞绕外路
│   ├── diesel_navigation_backend.cpp 导航引擎状态与速度指令适配
│   ├── skill_executor.cpp   行为树节点与单机器人调度
│   └── ros/decision_node.cpp 单线程 ROS 状态接入与模拟执行运行层（diesel_decision_node）
├── examples/
│   ├── decision_demo.cpp    常规、异常与生命周期场景的意图/原因示例
│   ├── hysteresis_demo.cpp  连续血量变化的撤退锁定演示
│   ├── patrol_demo.cpp      从巡逻到低血量取消的模拟演示
│   ├── battle_sim_cli.cpp   2027 轻量对局仿真批量蒙特卡洛基线 CLI
│   └── real_map_demo.cpp    官方 RMUL 2027 STEP 地图 4 场景全链路闭环中文诊断 CLI
├── test/
│   ├── decision_test.cpp    原因、生命周期权限与安全门绕过测试
│   ├── state_estimator_test.cpp 红蓝镜像、虚弱推导、中央区进度与受击 DPS 测试
│   ├── defend_point_scorer_test.cpp 动态防守点障碍过滤、42mm 切向规避与蓝方镜像测试
│   ├── local_costmap_query_test.cpp 2D 静态膨胀、未知格 fail-closed、动态障碍 500 ms TTL 与清空测试
│   ├── battle_sim_test.cpp  2027 轻仿真可复现性、红蓝对称性、故障注入与蒙特卡洛回归测试
│   ├── trace_logger_test.cpp JSONL 转义、NaN 安全序列化与仿真逐帧回放一致性测试
│   ├── hysteresis_test.cpp  滞回边界、生命周期重置与状态隔离测试
│   ├── patrol_test.cpp      导航反馈、有限重试、取消与调度测试
│   ├── failure_recovery_test.cpp 滑动窗自愈、指数退避、绕外路与取消屏障测试
│   ├── all_skills_test.cpp  当前技能、目标失效与虚弱/撤退恢复测试
│   ├── opening_capture_test.cpp 开局优先级、路线、占领等待、断点续行与中断测试
│   ├── central_zone_test.cpp 中央区防守、失控回占、观测时效与取消测试
│   ├── diesel_backend_test.cpp 地图、动态障碍、隧道开关、膨胀查询、6 m x 1 m 连续绕桩、取消与失定位测试
│   ├── real_map_scenarios.hpp 官方 2.5 cm rmul_2027.pgm 全链路 4 场景闭环运行器
│   ├── real_map_integration_test.cpp 真实 STEP 地图红/蓝穿隧道、堵洞绕外路与动态防守避障闭环测试
│   ├── smoke_assessment_ros_runtime.py 隔离 ROS 域 6 m x 1 m 绕桩、急停、动态避障与 8 路 RViz2 可视化冒烟
│   ├── smoke_diesel_ros_runtime.py 隔离 ROS 域的导航速度与急停闭环冒烟
│   ├── smoke_ros_runtime.py Ubuntu 安装环境中的 ROS 消息链路冒烟
│   ├── test_generate_slalom_profile.py 现场绕桩标定 YAML 生成器纯 Python pytest 单测
│   └── test_analyze_trace.py 黑匣子中文复盘脚本纯 Python pytest 单测
└── .github/
    └── workflows/
        ├── ci.yml           调用组织仓 ZQU-Foray/.github 可复用 CI 工作流（ROS 2 Humble）
        ├── skills.yml       启用行为树的 ROS 2 Humble 全量离线测试
        └── ros-runtime.yml  ROS 2 Humble 原型消息生成、ROS 构建与通信冒烟测试
```

> P3/M1 提供可选 ROS 原型节点；尚无真实 Nav2 或 MCU 执行适配器。

2026-12-06 全仓同步组织 `diesel_*` 命名规范：合并 `origin/dev`（`490fde0`）同步 `.diesel-layer`，
将头文件目录由旧命名目录迁至 `include/diesel/decision/`、命名空间迁至 `diesel::decision`、
ROS 包名与节点迁至 `diesel_decision` / `diesel_decision_node` / `diesel_mock_world`，并将两个 ROS 冒烟脚本
重命名为 `test/smoke_ros_runtime.py` 与 `test/smoke_diesel_ros_runtime.py` 以避免触发无 ROS 环境的 `pytest`。

P4 新增并在 M1 升级：`include/diesel/decision/failure_recovery.hpp` 与 `src/failure_recovery.cpp`
实现自愈型滑动时间窗失败恢复、指数退避、Hold 确认屏障、穿洞受阻切绕外路与新局/复活重置；
`test/failure_recovery_test.cpp` 验证滑动窗自愈、指数退避、绕外路触发与取消屏障；`integration.md`
保存跨仓接口诉求与讨论清单。

P5 未新增源文件：生命周期类型位于 `types.hpp`，PrototypeWorld 负责原型传输，
`skill_layer.cpp` 与 `safety_gate.cpp` 分别执行 mask 和出口复核。

P6 新增 `opening_capture.xml` 和独立测试；`types.hpp`、`hysteresis.cpp` 管理开局
意图与单局完成标志，`skill_executor.cpp` 顺序执行三个地图路点并等待占领反馈。
ROS 原型消息与 `config/decision.yaml` 增加占领字段和路线参数，默认不开启。

2026-11-14 清理哨兵补弹原型：删除 `resupply.xml`，移除相关评分、锁定、
参数、消息字段及测试场景。`ammo` 目前仍作为追击许可的原型输入。
2026-11-16 Ubuntu p9 的 7 组 CTest 与两项 ROS 冒烟测试已通过（用户截图）。
2026-11-16 README 新增 2027 哨兵任务边界；此阶段未新增技能 XML。
P10 新增两个中央区 XML 与独立测试；`types.hpp` 和 `PrototypeWorld.msg` 增加
中央区进度、激活、控制及独立时间戳，策略层在开局完成后选择防守或回占。
2026-11-16 补记本队哨兵不上台及中央区控制、对敌输出任务；本次无目录变动。
2026-11-16 用户 Ubuntu p10 截图确认 8 组 CTest 与两项 ROS 冒烟通过；
真实裁判数据和实车执行不在这些测试范围内。
2026-11-18 在 README 和 integration.md 记录中央区留守与对敌输出的接口草案；
尚无自瞄相关源文件或新目录。
同日克隆并审阅外部 `diesel_vision_backend`（原自瞄仓）dev；本仓目录结构未改变。
同日按当前 `diesel_platform` dev 更正旧平台副本造成的依赖名误判；本仓无代码变动。
同日用户 Ubuntu 截图确认自瞄后端 13 组 CTest 通过；本仓目录未变。

## 记录约束

MUST NOT 记录以下内容：

- `build/`、`install/`、`log/`、`.git/` 等依赖与产物目录
- 临时文件、缓存文件、日志文件

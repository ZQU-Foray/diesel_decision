# 关键工程决策日志

## Decision

Date: 2026-12-31

Context: 哨兵真车已出车进入场地调车阶段，冲刺 2027.1.6 15:00 完整形态考核。对 `diesel_decision`（`515ab0f`）进行实车就绪审计发现 4 处高频踩坑点：(1) `launch/assessment.launch.py` 未声明 `README.md` 中示例的 `nav_dir` 参数，且缺少 `profile_file` 与调车覆盖参数；(2) `assessment_mode` 启动即按 `2.5 m/s` 发速度，缺少上车前锁定等待的 `assessment_start_paused`、渐进提速用的运行时限速/限加覆盖、`publish_cmd_vel()` 非有限值拦截与 `SIGINT` 退出瞬时归零；(3) 现场 SLAM 建图原点与朝向任意，手算旋转 13 个绕桩航点与 4 个桩位极易出错；(4) 选做项 5（250 mm 隧道连续往返 3 次）尚无配置文件，且若沿用连续拼接 `assessment_continuous: true`，180° 往返路线会在 `4.5 m` 单调前向滑窗内产生自重叠与跳点。

Decision: 在 `feat/rmul2027-onboard-prep` 分支以完全向后兼容方式落地 M3.6.1 实车调车加固包：
1. 在 `decision.yaml` 与 `decision_node.cpp`（`#ifdef DIESEL_HAS_NAV_ENGINE` 之外无条件声明校验，保障无 `geometry_msgs` 的 `ros-runtime.yml` CI 零破坏）新增 `assessment_start_paused`、`assessment_max_linear_mps`、`assessment_max_accel_mps2` 与 `assessment_frame_offset`，并在 `publish_cmd_vel()` 增加非有限值归零与退出钩子瞬时零速发布；
2. 补齐 `launch/assessment.launch.py` 全部实车参数（`nav_dir`、`profile_file`、`start_paused`、`max_linear`、`max_accel`、`offset_x/y/yaw`、`tunnel_bypass`、`scenario:=tunnel`）；
3. 新增 `config/profiles/assessment_tunnel.yaml` 并明确采用 **`assessment_continuous: false`** 离散航点模式跑通官方红方隧道 `(2.40, 7.46) <-> (4.60, 7.46)` 往返 3 次（限速 `1.0 m/s` / `2.5 m/s²` 保护 7 mm 顶隙），同步扩展 `assessment_sim_harness.py` 支持 `--scenario tunnel` 与 `--nav-dir`；
4. 新增零外部依赖的现场标定 CLI `scripts/generate_slalom_profile.py`（安装为 `diesel_generate_slalom`）及纯 Python 单测 `test/test_generate_slalom_profile.py`，支持 `--start` + `--heading-deg` 或 `--cone1` 一键反算旋转生成严格 6 m × 1 m 绕桩 YAML（默认 `assessment_start_paused: true`）。

Breaking Changes: 无破坏性 API 或消息变更；所有新增 ROS 参数均有向后兼容默认值，既有比赛模式与 M3.6 默认配置行为不变。

Validation: 2026-12-31 在 `ubuntu22-vm`（Ubuntu 22.04.5 LTS + ROS 2 Humble + `ros-humble-behaviortree-cpp 4.11.1`）完成全部 4 套验证并实测修复 `SIGINT` 零速刷出时序（`3b97b1f`：首次用 `rclcpp::on_shutdown` 实测发现默认信号处理器会先关闭 DDS 导致零速未发出，改用 `SignalHandlerOptions::None` + 自定义信号标志 + 退出前双发零速 40 ms 刷出）：
- **Suite A（`ci-ros2.yml` Humble `AUTO --symlink-install` Release）**：`colcon test` **12/12 PASS**（`0.93 s`，`0 errors / 0 failures / 0 skipped`）、`smoke_ros_runtime.py` **OK**（`1.965 s`）；
- **Suite B（干净无定位环境 `m36_full`，`-DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation>` Release）**：`ctest` **14/14 PASS**（`8.33 s`，`#1 diesel_nav_backend_test` `0.44 s`、`#14 diesel_real_map_integration_test` `6.97 s`）、`smoke_ros_runtime.py` **OK**（`1.852 s`）、`smoke_diesel_ros_runtime.py` **PASS**、`smoke_assessment_ros_runtime.py` **PASS**（启动暂停 `start_paused=true` 保持零速 + RViz2 预显 + 放行 + `max_linear=2.2` 限速 + 中途急停 + 动态避障 + 8 路 RViz2 话题，`min_cone=0.487 m`、`min_dyn=0.537 m`、`peak_v=2.20 m/s`、`cmds=837`）；`assessment.launch.py` 纯传 `nav_dir:=` 验证：`slalom` 进入 `Running`（`2.97 s`，`max_v=0.60 m/s`）、`field` 实图进入 `Running`（`9.95 s`，`max_v=0.47 m/s`）、`tunnel` 官方红方隧道连续往返 3 次通关（`21.22 s`，`phase=Succeeded`，`wp=3`，`cmds=252`）、`diesel_generate_slalom` + `profile_file` + `start_paused:=true` 锁存 `EmergencyStop` 零速通过；
- **Suite C（`m36_loc_dec` 链接 `libdiesel_localization_ros__rosidl_typesupport_cpp.so`）**：`ctest` **14/14 PASS**（`8.52 s`）；活体 `SUITE_C2_PASS`（`LOC_OK | obs=1` `cmd=(0.46, -0.38)` → `STATE_LOST` `PoseInvalidOrStale` `0.00 m/s` `obs=0` → `STATE_OK` 恢复 `cmd=(0.29, 0.00)` → **`[C2 SHUTDOWN ZERO OK]` `SIGINT` 瞬时刷出零速**），残余节点 `0`；
- **Suite D（静态门禁与 Python 单测）**：`clang-format 23.1.5` 47/47 零差异、`black 26.10.1` 11/11 零差异、`ruff check --isolated .` PASS、`pytest -v test` **7/7 PASS**（`0.28 s`：`test_analyze_trace.py` 3/3 + `test_generate_slalom_profile.py` 4/4）、`verify_m1.py` 5/5 PASS（66 参数 / 17 BT 节点 / 0 非白名单命名残留）。

## Decision

Date: 2026-12-26

Context: 面向 2027.1.6 15:00 完整形态考核（必做 1：6 m × 1 m 全自动全速单趟绕 4 桩计用时；选做 3：比赛场地自主移动/定位/避障/路径规划 + 同步可视化；开源审查），用户拍板采用方案 A（由 `diesel_decision_node` 内嵌 `diesel::nav` 直接完成多航点闭环与 RViz2 可视化，不阻塞等待独立 `NavigateToGoal.action` 与 `diesel_navigation` 未合 PR）。同时源码审计发现两项实车关键隐患：(1) `diesel::nav::PursuitController` 输出的 `(vx, vy)` 处于 `map` 坐标系，直接发往 REP-103 车体系底盘会在非零偏航角下跑偏撞桩；(2) 若用单点 `NavEngine::set_goal` 逐个切换绕桩航点，每个中间点都会触发 `approach_scaling_dist` 减速与 `controller_.reset()` 归零停顿，且全局最近点搜索在 1 m 间距 S 弯/往返路径上存在跨腿跳点风险。

Decision: 在 `feat/rmul2027-onboard-prep` 分支以向后兼容方式落地 M3.6 考核突击包：
1. **连续多航点路径拼接 + 单调前向滑窗跟踪（`DieselNavigationBackend`）**：不修改 `diesel_navigation` 源码，直接复用 `AstarPlanner`、`PursuitController` 与同源 `query_map_` 膨胀代价图逐段拼接完整 S 弯/场地路径，以单调递增弧长滑窗（默认 `4.5 m`）驱动追踪——中途航点零停顿、数学杜绝跨腿跳桩，仅弯道曲率降速与最终终点平滑停机；动态障碍侵入前方走廊时自动触发重规划且不消耗停滞失败预算；新增 `invalidate_pose()` 与 `query_map()` 只读导出；
2. **底盘速度坐标系可配置与强健康安全门（`decision_node.cpp`）**：新增 `cmd_vel_frame`（默认 `"base_footprint"` 按 `-pose.yaw` 旋转，可选 `"map"` 透传）；新增 `assessment_mode`（默认 `false`）免裁判直启模式与 `/decision/emergency_stop` 锁存急停；CMake 可选探测 `diesel_localization_ros`（零破坏独立 CI 构建），就绪时强校验 `LocalizationState.pose_valid` 与 `state != LOST/INITIALIZING` 并消费 `DynamicObstacleArray`（`500 ms` TTL + 空数组即清），无定位包时同时兼容 `/odom` 与 `/decision/dynamic_obstacles_circles`；
3. **RViz2 四要素可视化与离线仿真演示台**：内置发布 `/decision/viz/{robot_trail,robot_footprint,inflated_costmap,dynamic_obstacles,planned_path,waypoints,cmd_vel_arrow,hud_text}`，配齐 `sentry_nav_assessment.rviz`、`assessment_slalom.yaml`、`assessment_field_demo.yaml`、`assessment.launch.py`、`scripts/assessment_sim_harness.py` 与 `test/smoke_assessment_ros_runtime.py`；
4. **开源审查清雷**：补齐仓根标准 Apache-2.0 `LICENSE` 与 `README.md` 第三方依赖许可表。

Breaking Changes: 无破坏性 API 或消息变更；所有新增 ROS 参数均提供向后兼容默认值（`assessment_mode=false`、`cmd_vel_frame="base_footprint"` 在 `yaw=0` 与原行为一致）。

Validation: 2026-12-26 在 `ubuntu22-vm`（Ubuntu 22.04.5 LTS + ROS 2 Humble + `ros-humble-behaviortree-cpp 4.11.1`）完成 M3.6 全量实测并修复实跑暴露的 4 项工程问题（发卡弯内切余量与重复急停续跑偏移 `8c745a5`、`Costmap::stamp_obstacles` 与 `/clock` 时钟域对齐 `8c745a5`、2.5 cm `rmul_2027.pgm` 18 万格 `route_guard_` 缓存与 `ros2 launch --ros-args` 解析 `f46f117`、`diesel_localization_ros` 仅链接 `rosidl_typesupport_cpp` 避开上游导出可执行目标冲突 `5525ad6`）：
- **Suite A（`ci-ros2.yml` Humble `AUTO --symlink-install -DCMAKE_BUILD_TYPE=Release`）**：`colcon test` **12/12 PASS**（`0.85 s`，`0 errors / 0 failures / 0 skipped`）、`smoke_ros_runtime.py` **OK**（`1.828 s`）；
- **Suite B（`-DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation>` Release）**：`ctest` **14/14 PASS**（`7.52 s`，`#1 diesel_nav_backend_test` `0.39 s`、`#14 diesel_real_map_integration_test` `6.28 s`）、`smoke_ros_runtime.py` **OK**（`1.838 s`）、`smoke_diesel_ros_runtime.py` **PASS**、`smoke_assessment_ros_runtime.py` **PASS**（`0.6 rad` 偏航绕 4 桩 + 中途急停 + 动态避障 + 8 路 RViz2 话题，`min_cone=0.508 m`、`min_dyn=0.550 m`、`cmds=590`）；`ros2 launch diesel_decision assessment.launch.py` `slalom`（`2.64 s`）与 `field`（实图 512×352 `rmul_2027.pgm`，`9.11 s`）带动态障碍注入联跑通过，残余节点 `0`；
- **Suite C（`diesel_localization_ros` 联合构建与活体测试）**：CMake 探测并直接链接 `diesel_localization_ros::diesel_localization_ros__rosidl_typesupport_cpp`（`DIESEL_HAS_LOCALIZATION_MSGS=1`），`ctest` **14/14 PASS**（`7.60 s`）；隔离域活体测试验证 `LocalizationState` `STATE_OK`（`yaw=0.4`、屏蔽冲突 `/odom`、`DynamicObstacleArray` 渲染红圈、`cmd=(0.23, -0.19)`、`LOC_OK | obs=1`）→ `STATE_LOST`（拒回退合法 `/odom`、空数组即清障碍、瞬时归零 `0.00 m/s`、`PoseInvalidOrStale`、`POSE_STALE | obs=0`）→ `STATE_OK` 自动恢复续行全部通过，残余节点 `0`；
- **Suite D（静态门禁与 Python 单测）**：`clang-format 23.1.5` 47/47 零差异、`black 26.10.1` 9/9 零差异、`ruff check --isolated .` PASS、`python3 -m pytest -v test/test_analyze_trace.py` **3/3 PASS**（`0.12 s`）、`verify_m1.py` 5/5 PASS（62 参数 / 17 BT 节点 / 0 非白名单命名残留）、7 份 YAML/RViz 解析通过。

## Decision

Date: 2026-12-20

Context: 起草 `diesel_interfaces#20` `AutonomyIntent.msg` 时复核发现：2027 RMUL 3V3 常规裁判串口（`0x0003`）仅下发己方血量、控制度与总伤害差，视觉 `VisionTarget` 也不提供敌方血量；仓内既有枚举 `AimPolicy::PreferLowHp`（值 `4`）实际充当的是常规交战兜底项，继续沿用“低血量”命名会向视觉侧提出无法实现的契约语义。

Decision: 将内部枚举 `AimPolicy::PreferLowHp`（数值维持 `4`）更名为 `AimPolicy::PreferNearest`（常规交战默认：优先锁定距离最近/易命中的敌方目标），同步更新 `aim_policy_name()`、`safety_gate.cpp`、`tactical_layer.cpp`、`scripts/analyze_trace.py`、`test/decision_test.cpp` 与 `README.md`，与 `diesel_interfaces#20` `AutonomyIntent.msg` 保持 100% 一致。

Breaking Changes: 内部 C++ 枚举标识符 `AimPolicy::PreferLowHp` 更名为 `AimPolicy::PreferNearest`（底层数值仍为 `4`），黑匣子 JSONL 与原型 `PrototypeDecision.aim_policy` 诊断字符串相应由 `"PreferLowHp"` 变为 `"PreferNearest"`；无外部 ROS 消息字段结构变化。

Validation: 2026-12-20 在 `ubuntu22-vm`（Ubuntu 22.04.5 LTS + ROS 2 Humble + `ros-humble-behaviortree-cpp 4.11.1`）复测通过：`colcon build`（Release + `diesel_navigation`）通过、`ctest` **14/14 PASS**（`6.91 s`）、`python3 -m pytest -v test/test_analyze_trace.py` **3/3 PASS**（`0.16 s`）、`smoke_ros_runtime.py` **OK**（`4.795 s`，残余节点 `0`）；`clang-format 23.1.5` 47/47 零差异、`black 26.10.1` 6/6 零差异、`ruff check --isolated .` PASS、`verify_m1.py` 5/5 PASS、`check_naming.sh` `rc=0`。

## Decision

Date: 2026-12-19

Context: `diesel_interfaces#20`（D01–D22）与 `diesel_interfaces#21`（`VisionTargetArray`）已完成跨仓契约关键语义收敛，但正式接口子包（`diesel_ros_interfaces_onboard` 等）尚未落地至 `diesel_interfaces/dev`。在此空窗期，决策仓有两项纯核心能力存在明确工程缺口且不依赖具体 ROS 消息包生成：
1. 正式部署下导航将作为独立进程通过 `NavigateToGoal.action` 运行，决策节点不再内嵌 `diesel::nav::NavEngine`，但 `DefendPointScorer` 仍须在零导航库耦合前提下实时查询静态膨胀地图与 `localization/dynamic_obstacles`（500 ms TTL、空数组清空、重复时间戳不续期）；
2. 视觉接口已确认下发 `VisionTargetArray`（`frame_id="map"`、`armor_color`、`target_type`、`track_state`、`position(x,y,z)`、`velocity(vx,vy)`、`confidence`，不直接给 `enemy_confirmed`），需要决策核心在本地 fail-closed 推导敌我、统一 42mm 识别、对高台目标实现“禁追击但留守可射击”并在躲弹评分中利用敌方速度提前量。

Decision: 在独立功能分支 `feat/rmul2027-onboard-prep` 实施 M3.5 纯 C++17 核心预置（零外部 ROS/接口新依赖、不破坏现有 `PrototypeWorld.msg` 与全部既有测试）：
1. **新增 `LocalCostmapQuery`（`diesel_decision_core`）**：采用 $O(W \times H)$ 精确二维平方欧氏距离变换预计算静态膨胀代价场，动态障碍按整帧圆形快照实时计算精确连续距离（$O(1+M)$ 查询、零网格复制与零残留）；对未加载地图、越界、`NaN`/`Inf`、未知 `-1` 栅格严格 fail-closed，对动态障碍严格落实 500 ms TTL、空数组即时清空与重复/乱序时间戳不续期，并提供 `dynamic_obstacles_fresh(now_ms)` 诊断；
2. **增量扩展结构化视觉目标语义**：在 `types.hpp` 新增 `0 = Unknown / Lost` 的 fail-closed 枚举与默认关闭的结构化字段（`target_structured_valid = false`）；`StateEstimator` 在启用结构化模式时严格按 `team_side` + `armor_color` + `Tracking` + `confidence` + 新鲜度 + 三维有限性本地推导 `enemy_confirmed`；L5-b（`skill_layer.cpp`）与 L5-c（`safety_gate.cpp`）双层拦截高台目标（`z >= 0.35 m` 或非有限）的 `Skill::Pursue`，同时保留 `AimPolicy` / `FirePolicy` 正常输出；`tactical_layer.cpp` 统一按 `target_robot_id == 1 || target_robot_type == Heavy42mm` 识别重装 42mm；`DefendPointScorer` 在 `map` 坐标系先叠加速度短时提前量（默认 `0.35 s`，速度上限钳位 `6.0 m/s`）再经 `to_canonical_pose` 镜像，天然保证蓝方对称且对非有限速度安全回落。

Breaking Changes: 无破坏性 API 或消息变更；所有新增字段均提供向后兼容默认值（`target_structured_valid=false`、`target_z_m=0.0`、`target_vx/vy=0.0`、`enemy_velocity_lookahead_s=0.35`）。

Validation: 2026-12-19 在 `ubuntu22-vm`（Ubuntu 22.04.5 LTS + ROS 2 Humble + `ros-humble-behaviortree-cpp 4.11.1`）完成全量编译、单测、实图与门禁实测：
- **核心严检（`-Wall -Wextra -Wpedantic`, Release）**：零警告编译通过，核心 `ctest` 7/7 PASS（`0.49 s`）；
- **Suite A（`ci-ros2.yml` Humble `AUTO` `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`）**：`colcon test` **12/12 PASS**（`0.83 s`，含 `diesel_local_costmap_query_test`）、`colcon test-result --all` 0 错误/失败/跳过、`smoke_ros_runtime.py` **OK**（`2.051 s`），残余节点 `0`；
- **Suite B（`M3-A` Release + `-DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation>`）**：`ctest` **14/14 PASS**（`6.74 s`，含 `diesel_real_map_integration_test` `5.94 s`，在官方 512×352 `rmul_2027.pgm` 上通过 `LocalCostmapQuery + DefendPointScorer` 动态避障验证）、`diesel_real_map_demo` 4 场景 0 碰撞、`smoke_ros_runtime.py` **OK**（`4.558 s`）、`smoke_diesel_ros_runtime.py` **PASS**，残余节点 `0`；
- **静态门禁与 Python 单测**：`clang-format 23.1.5` 47/47 文件 0 差异、`black 26.10.1` 6/6 文件 0 差异、`ruff check --isolated .` PASS、`check_naming.sh` `rc=0`、`verify_m1.py` 5/5 PASS、`python3 -m pytest -v test/test_analyze_trace.py` **3/3 PASS**（`0.08 s`）。

## Decision

Date: 2026-12-13

Context: 在 `feat/rmul2027-m3a-realmap`（PR #6）完成 ROS 2 Humble 统一并全绿后，对全仓运行链路进行一次对抗性工程审查，聚焦安全门旁路、非有限（`NaN`/`Inf`）几何绕过、时间倒退/抖动、失败归因串扰与 ROS `0x0101` 坏包透传，定位到 8 项真实隐患并逐一清除：
1. `safety_gate.cpp` L5-c 仅在 `SpinVariable` 时对隧道走廊强行改回 `AlignStraight`（`FastMove` / `EcoSave` 可绕过），且未校验/fail-closed 钳位越界 `ChassisMode` / `AimPolicy` / `FirePolicy` 枚举（弱状态同样存在越界枚举隐患）；
2. `decision_node.cpp` 里程计回调与快照组装未检查位姿分量有限性（`NaN` 位姿会存入 `odom_pose_` / `robot_pose`），`state_estimator.cpp`、`tactical_layer.cpp::near_ally_tunnel()` 与 `skill_executor.cpp` 仅判 `channel_fresh` 而不判有限性，导致 `NaN` 位姿使 `padded.contains(NaN, NaN)` 返回 `false` 并误解锁洞内 `SpinVariable`；
3. `decision_node.cpp` 的 `0x0101` 线缆转换吞掉了非法激活/控制枚举，且仅在 `zone_age ∈ [0, max_event_age_ms]` 时填充 `world.central_zone`，致使未来时间戳或陈旧坏包退回默认值 `CentralZoneUnobserved` 降级防守，而非按 `README.md` fail-closed `Hold`；
4. `SkillExecutor::tick()` 在 `now_ms < p.last_ms` 时仅拦截第一拍便无条件覆写 `p.last_ms = now_ms`，导致时钟连续倒退第二拍即解冻并冻结计时节点；
5. `FailureRecovery::observe()` 在切技能取消旧动作超时（`report.active != report.requested`）时把旧技能的 `cancel_timeout` 误扣到新请求技能（如紧急 `Retreat`）的失败预算；
6. `StateEstimator::update_hurt_pressure()` 对非零 `hit_sequence` 仍并列比较 `hurt.timestamp_ms > last_hurt_stamp_ms_`，使 ROS 时间戳 `±1 ms` 抖动对同一发受击重复计入 DPS；
7. `StateEstimator::update_lifecycle()` 在启用 `0x0201` 硬件流后若遇 `0x0201` 短暂丢包且上游传 `Alive`（未扫己方补给卡）会绕过虚弱锁存，`max_hp == 0 && current_hp > 0` 也不置 `NaN` 报错；`hysteresis.cpp::valid_config()` 缺少 `enemy_supply_forbidden` / `ally_tunnel_corridor`、`field_*`、`high_dps_retreat_threshold`、`high_threat_retreat_hp_ratio` 等关键域校验；
8. `DieselNavigationBackend::set_pose()` 接受倒退时间戳的乱序旧位姿；`decision_node.cpp` 对过期源快照将 `world.valid` 置 `false` 而上报 `InvalidWorld`（掩盖 `StaleWorld`），且 `world.valid` 未复核窗口即可能触发 `notify_reset`。

Decision: 按两单元最小补丁修复上述全部 8 项缺陷并补充对抗回归测试：
1. **核心安全门与态势层**（`include/diesel/decision/types.hpp`、`include/diesel/decision/state_estimator.hpp`、`src/safety_gate.cpp`、`src/tactical_layer.cpp`、`src/state_estimator.cpp`、`src/hysteresis.cpp`）：
   - 新增 `pose_usable()` 统一校验定位新鲜度与 `std::isfinite(x/y/yaw)`；
   - `enforce_safety()` 统一 fail-closed 越界三通道枚举（`Hold` 存活自瞄保留合法值），并在隧道走廊无条件锁定 `AlignStraight`；
   - `StateEstimator` 通过 `has_seen_status_` 区分原生 `0x0201` 丢包（保持 `Weak` 直至补给卡解锁）与原型高层流（保留 `Weak -> Alive` 兼容）；非零 `hit_sequence` 严格按序号去重；`current_hp > 0 && max_hp == 0` 置 `NaN`；
   - 扩展 `valid_config()` 校验场地尺寸、双区域 `RectZone::valid()` 与高威胁/短追阈值，并在 `decision_test.cpp`、`state_estimator_test.cpp`、`hysteresis_test.cpp` 补齐对抗测试。
2. **执行器、自愈、导航后端与 ROS 节点**（`src/skill_executor.cpp`、`src/failure_recovery.cpp`、`src/diesel_navigation_backend.cpp`、`src/ros/decision_node.cpp`）：
   - `SkillExecutor::tick()` 仅在时间单调非减时推进 `p.last_ms`，并用 `pose_usable()` 守卫开局断点续行与离区拉回；
   - `FailureRecovery::observe()` 隔离异技能切换 `cancel_timeout` 对新技能预算的误扣；
   - `DieselNavigationBackend::set_pose()` 忽略 `now_ms < pose_ms_` 乱序旧位姿，`NaN` 位姿立即清 `has_pose_`；
   - `decision_node.cpp` 校验 `odom` 与 `PrototypeWorld` 位姿有限性，保留非法 `0x0101` 枚举与未来/无效时间戳使 `central_zone_corrupted()` fail-closed `Hold`，加固 `to_mono()` 防止下溢并区分过期源快照为 `StaleWorld`（仅新鲜有效帧同步 `notify_reset`）；同步补充 `failure_recovery_test.cpp`、`patrol_test.cpp`、`diesel_backend_test.cpp` 回归测试并收紧 `smoke_ros_runtime.py` `StaleWorld` 断言。

Breaking Changes: 无外部消息字段或接口签名破坏性变更；损坏或越界枚举的 `0x0101` / `Decision` / `DecisionConfig` 改为严格 fail-closed。

Validation: 2026-12-13 修复完成后在 `ubuntu22-vm`（Ubuntu 22.04.5 LTS + ROS 2 Humble + `ros-humble-behaviortree-cpp` `4.11.1`）复测全绿：
- **Suite A（`ci-ros2.yml` Humble 复现）**：`colcon test` **11/11 PASS**（`2.18 s`）、`colcon test-result --all` + awk 断言通过、`smoke_ros_runtime.py` **OK**（`4.562 s`，含 `reason == "StaleWorld"`）；
- **Suite B（`M3-A` Release + `diesel_navigation`）**：`ctest` **13/13 PASS**（`8.54 s`，含 `diesel_nav_backend_test` 与 `diesel_real_map_integration_test`）、`pytest` **3/3 PASS**（`0.11 s`）、`smoke_ros_runtime.py` **OK**（`2.090 s`）、`smoke_diesel_ros_runtime.py` **PASS**，残余节点 `0`；
- **静态门禁**：`clang-format 23.1.5` 全量 0 差异、`black 26.10.1` 6/6 无差异、`ruff check --isolated .` PASS、`verify_m1.py` PASS。

## Decision

Date: 2026-12-13

Context: PR #6（`feat/rmul2027-m3a-realmap` → `dev`）审阅要求全队统一 ROS 2 版本为 **Humble**，同时 `origin/dev` 于 2026-12-11 合入 `03f5bd6` 将 `.github/workflows/ci.yml` 切换为组织仓可复用工作流（`ZQU-Foray/.github/.github/workflows/ci-*.yml@main`，其中 `ci-ros2.yml` 运行于 `ubuntu-22.04` / `container: ros:humble`）。实测确认 ROS 2 Humble 官方 `rosdep` 已将 `behaviortree_cpp` 解析为 `ros-humble-behaviortree-cpp`（`4.11.1`），可直接满足本仓 BT.CPP >= 4 要求。

Decision:
1. 合并最新 `origin/dev`（`03f5bd6`）同步组织可复用 `ci.yml` 入口（保持与 `origin/dev` 零差异）；
2. 将 `.github/workflows/skills.yml` 与 `.github/workflows/ros-runtime.yml` 全部由 `ubuntu-24.04` / `ros:jazzy` 统一切换为 `ubuntu-22.04` / `ros:humble` + `ros-humble-behaviortree-cpp`；
3. 将 `README.md`、`tree.md`、`integration.md`、`plan.md` 中的活跃构建指令、依赖说明与 CI 边界统一更新为 **ROS 2 Humble**（历史日期实测记录如实保留），并同步补充 `tick_period_ms`（默认 50 ms）ROS 参数文档。

Breaking Changes: 无代码或消息接口变更；本地及 CI 默认 ROS 2 发行版统一为 **Humble（Ubuntu 22.04）**。

Validation: 2026-12-13 在全新搭建的 **Ubuntu 22.04.5 LTS + ROS 2 Humble** 开发机（`ubuntu22-vm`，4 vCPU / 7.7 GiB）上同时验证了自定义 BT4 源码前缀（`/opt/btcpp4` `4.6.2`）与官方 `apt` 包（`ros-humble-behaviortree-cpp` `4.11.1`）：
- **完全复现组织 `ci-ros2.yml`**（`~/diesel_build/ci_humble`，`colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`）：`AUTO` 自动启用 `SKILLS=TRUE, ROS=TRUE` 与 `behaviortree_cpp::behaviortree_cpp`；`ros2 pkg prefix` / `executables` 正常（3 个可执行文件）；`colcon test` **11/11 PASS**、`require-tests` awk 断言通过、`smoke_ros_runtime.py` OK，残余节点 `0`；
- **独立 `/opt/btcpp4` 前缀验证**（`~/diesel_build/humble_auto`）：`readelf -d` 确认 `RUNPATH: [$ORIGIN:$ORIGIN/..:/opt/ros/humble/lib:/opt/btcpp4/lib]`，`ctest` **11/11 PASS**（`0.70 s`），`smoke_ros_runtime.py` OK（`1.939 s`）；
- **复现 `skills.yml`**（`/tmp/diesel-skills-build`，`-DDIESEL_BUILD_SKILLS=ON`）：`ctest` **11/11 PASS**（`0.79 s`）；
- **`M3-A` 全链路（官方 Humble BT4 4.11.1 + `diesel_navigation`）**：`ctest` **13/13 PASS**（`7.04 s`）、`diesel_real_map_demo` 4 场景 0 碰撞 + `analyze_trace.py` 正常、`pytest` **3/3 PASS**（`0.21 s`）、`smoke_ros_runtime.py` OK（`1.926 s`）、`smoke_diesel_ros_runtime.py` PASS，残余节点 `0`；
- **全量门禁**：`clang-format 23.1.5` 44/44 PASS、`black 26.10.1` 6/6 PASS、`ruff check --isolated .` PASS、`verify_m1.py` PASS、`check_naming.sh` `rc=0`。

## Decision

Date: 2026-12-08

Context: 结合 ZQU-Foray Discussion #15（`diesel_ws` 集成构建与 Humble 对齐自查），明确两项 `diesel_decision` 合入前置阻断项：
1. `CMakeLists.txt` 原默认将 `DIESEL_BUILD_SKILLS` 与 `DIESEL_BUILD_ROS` 设为 `OFF`，导致 `diesel_ws` 零参数标准 `colcon build` 只编译核心库、不注册 ROS 节点并引发 `ros2 pkg executables diesel_decision` / `LAUNCH_FAIL`；同时自定义 BT4 前缀与多包安装路径缺乏 `$ORIGIN/..` + `CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE` 硬化，且顶部与末尾重复执行 `find_package(ament_cmake)`；
2. 仓库 Markdown 文档保留 72+ 处白名单外 `foray*` 历史命名残留（无法通过 `diesel_ws/scripts/check_naming.sh` 门禁），同时 `README.md` 存在 `~/foray_build`、`/mnt/hgfs`、`FORAY_BUILD_*`、`patrol.xml`、裸写 `diesel_vision` 与 `integration.md` 上游 SHA 过期（仍为 2026-12-02）等漂移，且 `plan.md` Acceptance 勾选未随 M1/M3-A 更新。

Decision:
1. 将 `DIESEL_BUILD_SKILLS` 与 `DIESEL_BUILD_ROS` 升级为三态开关 `AUTO` / `ON` / `OFF`（默认 `AUTO`）：顶部统一只探测一次 `find_package(ament_cmake QUIET)`；`colcon` / ROS 2 + BehaviorTree.CPP >= 4 环境零参数自动启用技能与 ROS 节点，缺少 BT4（如未单独挂载 BT4 的 Humble 环境）时在 `AUTO` 模式下输出 `WARNING` 并干净降级构建核心 + `battle_sim`，显式 `ON` 缺失依赖则 `FATAL_ERROR`；全局启用 `CMAKE_INSTALL_RPATH "$ORIGIN;$ORIGIN/.."` 与 `CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE`；清理 `test/smoke_diesel_ros_runtime.py` 中旧命名目录回退候选为仓库相对路径 `diesel_navigation`；
2. 清零全仓 `check_naming.sh` 白名单外 `foray` 命中（`rc=0`），同步更新 `integration.md` 上游 `dev` SHA 至 2026-12-08（`diesel_interfaces@f9fbc30` v1.0.0 冻结于 `9235f49`、`diesel_navigation@7e03dd4`、`diesel_ws@900c26c` 等），修正 `README.md` 文档漂移并更新 `plan.md` Acceptance 复选框。

Breaking Changes: 无破坏性 API 变更；既有显式传 `-DDIESEL_BUILD_SKILLS=ON/OFF`、`-DDIESEL_BUILD_ROS=ON/OFF` 的流水线完全向后兼容，无参 `colcon build` 由只编译核心升级为自适应启用全链。

Validation: 2026-12-08 通过 SSH 在 Ubuntu 24.04 ROS 2 Jazzy 完成四组构建矩阵与全量门禁实测：
- **零参数 `AUTO` `colcon build`（`~/diesel_build/ws_auto`，`-DCMAKE_BUILD_TYPE=Release`）**：自动识别 `SKILLS=TRUE (mode=AUTO), ROS=TRUE (mode=AUTO)` 与 `behaviortree_cpp::behaviortree_cpp`；`ros2 pkg prefix diesel_decision` 与 `ros2 pkg executables diesel_decision` 正常列出 `diesel_decision_node` / `diesel_mock_world` / `diesel_patrol_demo`；`readelf -d` 确认 `RUNPATH: [$ORIGIN:$ORIGIN/..:/opt/ros/jazzy/lib]`；`ctest` **11/11 PASS**（`0.75 s`）；`smoke_ros_runtime.py` 返回 `OK`（`4.713 s`），残余节点 `0`；
- **纯核心模式（`OFF/OFF`，`/tmp/diesel_core_only`，`Release`）**：`ctest` **6/6 PASS**（`0.47 s`）；
- **无 BT4 的 `AUTO` 降级模拟（`-DCMAKE_DISABLE_FIND_PACKAGE_behaviortree_cpp=TRUE`）**：发出 `Diesel AUTO mode: skipping skill and ROS targets` 告警而不失败，干净编译核心与轻仿真并 `ctest` **6/6 PASS**（`0.47 s`）；
- **`M3-A` 全量适配构建（`~/diesel_build/diesel_m3a`，`-DCMAKE_BUILD_TYPE=Release -DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation>`）**：`ctest` **13/13 PASS**（`5.92 s`）；`pytest -v test/test_analyze_trace.py` **3/3 PASS**（`0.08 s`）；`smoke_ros_runtime.py` 返回 `OK`（`4.730 s`）、`smoke_diesel_ros_runtime.py` 返回 `PASS`，残余节点 `0`；
- **门禁与静态格式**：`check_naming.sh` 通过（`rc=0`，白名单外 0 残留）、`verify_m1.py` 全绿、`clang-format 23.1.5` 44 文件 0 差异、`black 26.12.0` 6 文件 0 差异、`ruff check --isolated` 通过。

## Decision

Date: 2026-12-07

Context: PR #3（M2）与 PR #4（M2.5）已按团队「减少零碎小 PR、阶段性推进后再发 PR」约定撤回，但 `RyanZhangK` 的逐行代码与实测审阅精准暴露了 12 处真实代码/测试/文档缺陷（外加需与 PR #2 同步的 3 项核心修复）；同时核查确认两处事实细节（原 `~2.1 μs / ~35 ms` 源于未传 `-DCMAKE_BUILD_TYPE=Release` 的 VMware 调试构建而非凭空捏造；`MaintainCentralControl` 在 BT.CPP 4 普通 `Sequence` 下正常完成会重置，但显式计时更防边界抖动）。

Decision: 直接在当前整合分支 `feat/rmul2027-m3a-realmap` 上一次性清零全部已核实缺陷，严禁把已知问题带入后续 M3-B（Gazebo）阶段：
1. **同步 PR #2 核心修复并修正战术/滞回缺陷**：
   - `0x0101` 单通道失鲜时由整车 `Hold` 改为降级 `{DefendCentral, CentralZoneUnobserved, SpinVariable}`，保持 `ShortPursue`/`RecaptureCentral` 封锁与坏数据（`progress > 5` / 未来时间戳）fail-closed `Hold`；
   - `FirePolicy` 在 L5-a 与 L5-c 双向 fail-closed：无已确认敌目标或 `Skill::Hold` 一律钳位 `HoldFire`；
   - 撤退效用改为残局剩余时间 × 控度差与连续 DPS/重击调制；
   - `tactical_layer` 删除 `select_fire_policy` 死代码，强制 `ammo <= conserve_ammo_threshold && !endgame` 统一收敛 `Conserve`；`near_ally_tunnel()` 改为**仅沿隧道行进 X 轴外扩 0.35 m**（保持 `y ∈ [7.05, 7.87]`），防止高地南侧误锁 `AlignStraight`；
   - `hysteresis.cpp` 在 `EmergencyStop` / `InvalidWorld` / `StaleWorld` / `LifecycleUnknown` 与 `power_heat` 失鲜时清零短时 `eco_save_active`（保留 `retreat_active` / `weakness_recovery_active`）。
2. **修复 `MapCellCost`、防守换点计时、ROS 参数与 `no_tunnel.yaml`**：
   - `MapCellCost` 默认值由 `valid=true, lethal=false` 改为 **fail-closed `valid=false, normalized_cost=1.0, lethal=true`**；
   - `MaintainCentralControl` 换点间隔改为 `ExecutionContext::last_defend_shift_ms` 独立计时（到达与换点刷新、切技能同步清 `defend_force_shift`）；
   - `config/profiles/no_tunnel.yaml` 补齐 `opening_enabled: true` 与 STEP 校准 `opening_route`，使其真正开箱生效；
   - `decision_node.cpp` 补齐全部新增 ROS 参数中文 Doxygen、全量数值边界校验与 `mock + dynamic_defend_scoring_enabled` 启动告警。
3. **修复 `BattleSim` 证据链与物理建模**：
   - `check_safety_invariants()` 彻底移除对被测 `compute_action_mask()` / `mask.allows()` 的调用，改用独立 `SimGroundTruth` 安全预言机；
   - `TunnelBlocked` 改为真正压入 `ally_tunnel_corridor` 并统计断言 `tunnel_corridor_ticks`；
   - `BattleSim` 注入含敌车占位与边界障碍的 180° 对称真实 `CostQuery`；
   - 删除 `if (chassis_mode == SpinVariable) hit_prob *= 0.50` 与 `0.30 : 0.55` 硬编码，改为独立物理底盘陀螺角速度 `spin_omega_rad_s`（有限加减速惯性）运动学判中；
   - `diesel_battle_sim_cli` 显式输出构建模式（`Release(NDEBUG)` / `Non-Release`）、`n` 与 `seed` 并声明不模拟 `FailureRecovery`/`SkillExecutor`/`NavEngine`。
4. **修复黑匣子重放测试、中文复盘工具与文档口径**：
   - `test/trace_logger_test.cpp` 新增真实磁盘 JSONL 读取、解析还原 `WorldSnapshot` 并逐帧重放 `run_decision()` 比对测试；
   - `scripts/analyze_trace.py` 拆分 `SAFETY_REASONS` 与 `RECOVERY_REASONS`，缺失或负值 `*_age_ms` 不再默认为 `-1 [正常]`，改为 `None` 显式告警 `[缺失/异常]`；
   - 修正 `README.md` 与 `decision.md` 中的历史误差（`40 J → 32 J`、撤除不实「零拷贝复用 `FailureRecovery/SkillExecutor`」与 `n=40` 小样本胜率结论、明确区分 GitHub CI 与本机 `-DDIESEL_NAV_SOURCE_DIR` 覆盖范围）。

Breaking Changes: `MapCellCost{}` 默认构造语义由乐观自由格改为 fail-closed 致死/无效格（仅影响未显式填充 `valid=true` 的旧调用方）；其余改动全部向后兼容。

Validation: 2026-12-08 已通过 SSH 在本机 Ubuntu 24.04 ROS 2 Jazzy（`~/diesel_build/diesel_m3a`，`-DCMAKE_BUILD_TYPE=Release -DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation 路径>`）完成全量实测验收：
- 首轮复测时，新接入的独立安全预言机精准捕获到一处此前被掩盖的真实 fail-open 缺陷：`StateEstimator::update_lifecycle()` 在 `world.robot_life_state == Dead` 时遇下一 50 ms 帧仍携带滞后 10 Hz `0x0201 current_hp > 0` 会覆写成 `Alive`；已在 `d9fd98a` 修复为显式 `Dead` fail-closed 并补充 `test_explicit_dead_stays_fail_closed_against_lagged_hp` 单测；
- 增量 `Release` 编译通过（`9.58 s`），`ctest` **13/13 PASS**（`5.74 s`，含 `#6 diesel_battle_sim_test` `0.38 s`、`#7 diesel_trace_logger_test` `0.04 s`、`#13 diesel_real_map_integration_test` `4.98 s`）；
- `pytest -v test/test_analyze_trace.py` **3/3 PASS**（`0.20 s`）；
- `diesel_battle_sim_cli 20`（`seed=202700, Release(NDEBUG)`）6 场景全部 `独立安全预言机违规=0`、单帧 `0.42–0.51 μs`（`P99=0.82–0.96 μs`）；
- `diesel_battle_sim_cli --compare 4000`（`n=4000, seed=202700, Release(NDEBUG)`）全部 `独立安全预言机违规=0`：完整 M2.5 `27.65% / 控度差 -70.84 / 控区 79.06 s / 阵亡 1.20`，对照 A（无动态躲弹）`26.77% / -74.32 / 77.95 s / 1.20`，对照 B（无节能滞回）`28.68% / -71.54 / 78.71 s / 1.15`；
- `diesel_real_map_demo --dump-trace 3 /tmp/real_bypass.jsonl` + `analyze_trace.py` 4 场景 0 碰撞且场景 3 无敌目标 100% `HoldFire`、`RecoveryCooldown` 与安全门统计清晰分离；`smoke_ros_runtime.py`（OK，`2.761 s`）与 `smoke_diesel_ros_runtime.py`（PASS）通过。

## Decision

Date: 2026-12-06

Context: M2.5 轻仿真基准已完成去偏并 12/12 CTest 与 6/6 CI 全绿，但 2D 区域轻仿真不含真实障碍栅格与 A* 规划，无法验证 820 mm 隧道通过性、真实代价图障碍避让及绕外路闭环；同时本机 Ubuntu 尚待联网与 Docker 才能运行 3D Gazebo Fortress（`diesel_simulation`）。此外，源码审阅 `diesel_navigation` 的 `nav_engine.cpp`、`costmap.cpp`、`regions.cpp` 与实测 `rmul_2027.pgm` 暴露出三项必须修正的真实工程缺陷：
1. 原 `no_tunnel.yaml` / `TunnelBypassed` 仅让行为树跳过隧道入口/出口路点、直发中央区 `(6.0, 4.0)`，但 `DieselNavigationBackend` 未通知 `NavEngine` 关闭 `force_open` 隧道区域，真实地图下 A* 仍会因 `prefer_weight=0.5` 自动穿越被堵或擦顶的隧道；
2. `diesel::nav::Costmap::stamp_obstacles()` 在叠画动态障碍后调用 `save_base()` 且空列表直接返回，若直接在主地图上反复叠画会导致旧动态障碍永久残留；
3. 原 `retreat_point: [0.8, 7.2]` 在真实 `rmul_2027.pgm` 中离墙净空仅 `0.340 m`（紧贴 `robot_radius = 0.32 m`），且 `enemy_supply_forbidden` 旧占位 `y_max=2.50` 比官方 STEP 镜像 `[9.50, 0.00, 12.00, 2.00]` 多出 `0.50 m`。

Decision: 在 `feat/rmul2027-m3a-realmap` 分支先推进 M3-A（真实 STEP 地图全链路闭环），待 Ubuntu 具备 Docker 后再推进 M3-B（Gazebo 3D 联调）：
1. 按官方 `RMUL2027_3V3_V1.0.0.stp`（`diesel_simulation` `parameters.json`）校准 `retreat_point` 为 `(1.25, 6.75)`（实图净空 `0.936 m`）、`enemy_supply_forbidden` 为 `[9.50, 0.00, 12.00, 2.00]`；
2. 扩展 `DieselNavigationBackend`：内部保持不可变静态底图 `static_map_`、动态叠画工作图 `active_map_` 与按 `robot_radius` 膨胀并同步区域表的查询层 `query_map_`；新增 `set_dynamic_obstacles()`、`set_tunnel_enabled(bool)` 与 `current_path()`，并在 `diesel_decision_node` 周期内将 `tunnel_bypass_active` 实时同步至导航后端；
3. 新增加载真实 2.5 cm `rmul_2027.pgm` 与官方参数的 `diesel_real_map_integration_test`（CTest）与中文诊断入口 `diesel_real_map_demo`（兼容 `scripts/analyze_trace.py`），在 20 Hz 闭环中完整串联状态估计、决策、自愈恢复、行为树、动态防守评分与真实 `NavEngine` 运动积分，覆盖红/蓝穿隧道、动态堵洞自动绕外路与中央区动态障碍避障四项硬核场景。

Breaking Changes: 无破坏性 API 变更；`enemy_supply_forbidden` 默认矩形由 `y_max=2.50` 校准为官方 STEP `2.00`，`retreat_point` 默认由 `(0.8, 7.2)` 校准为 `(1.25, 6.75)`，向后兼容既有测试与冒烟脚本。

Validation: 2026-12-07 已在本机 Ubuntu ROS 2 Jazzy `~/diesel_build/diesel_m3a`（显式传入 `-DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation 路径>`）完成全量实测验收（用户截图确认）：`ctest` **13/13 PASS**（22.81 s，含 `#13 diesel_real_map_integration_test`）；`diesel_real_map_demo` 4 场景全程静/动态碰撞=0，红/蓝穿洞均为 `9.15 s` 且精确对称（`7.06 m` vs `7.05 m`，均命中 A3 窗口 2 帧、洞内禁陀螺 0 违规、出洞解锁小陀螺），堵洞场景在 `3.4 s` 触发 `TunnelBypassed` 并关闭后端隧道后沿红方高地南侧（最低 `Y = 2.63 m`）`9.95 m` 抵达并占领中央区，中央区动态避障场景在 8 s 内完成 4 次安全换点（距动态障碍 `0.65–0.93 m`）；`analyze_trace.py` 中文复盘与两项 ROS 冒烟（`smoke_ros_runtime.py` OK、`smoke_diesel_ros_runtime.py` PASS）全部通过；本机 44 个 C++ 文件 `clang-format`、GCC 15 `-Wall -Wextra -Wpedantic` 与 `ruff` 全绿。同时实测暴露出一项真实物理标定提醒：高地拐角处最小实体墙净空为 `0.238–0.259 m`（小于 593 mm 车体半宽 `0.2965 m`，对应 `diesel_navigation` `shared.yaml` 的 `inflation_span=1.2` / `guard_floor_ratio=0.6`），后续进入 Gazebo 3D（M3-B）与实车联调时需协同调整导航膨胀与拐角降速参数。

## Decision

Date: 2026-12-06

Context: M2 PR 6/6 CI 全绿且 120 局轻仿真基准零安全违规，但在「重装 42mm 高压压制」场景中观察到两处可优化短板：(1) 底盘缓冲能量仅设单阈值 `< 25 J` 切节能，容易在临界值附近反复抖动导致小陀螺频繁中断；(2) 当敌方 1 号重装在中央区外持续倾泻 200 伤 42mm 弹丸时，我方因敌未踩圈默认停留在节流点射 `Conserve`，压制效率偏低；同时缺少一键中文复盘工具直观审阅 JSONL 黑匣子日志。

Decision: 在 `feat/rmul2027-m2-tuning` 分支推进 M2.5：
1. 引入缓冲能量双阈值滞回（`< 25 J` 进入 `EcoSave`，首版原型为 `40 J`，M2.5 实测收窄至 `>= 32 J` 释放，代码见 `types.hpp` 与 `config/decision.yaml`，`DecisionState::eco_save_active` 在阵亡、非运行态、急停与异常帧清零），L5-a 与 L5-c 同步消费；
2. 当弹量充裕（`> conserve_ammo_threshold`）且锁定 1 号重装或刚遭 42mm 重击时，火控建议升级为 `BurstFull`（仍严格受 220 热量软红线与虚弱/急停安全门钳位）；
3. 升级 `diesel_battle_sim_cli` 输出中文场景战报、支持同种子对照与 JSONL 黑匣子导出；
4. 新增零外部依赖的 `scripts/analyze_trace.py` 中文复盘脚本，并补充 `test/test_analyze_trace.py` 让 GitHub CI 的 `test-python` 作业执行真实回归验证。

Breaking Changes: 无破坏性变更；`buffer_energy_eco_exit_j` 与 `eco_save_active` 均提供向后兼容默认值。

Validation: 2026-12-06 经两轮 Ubuntu 实跑与黑匣子中文复盘完成闭环验证（注：2026-12-07 PR #4 审阅复核指出该轮 `n=40` 小样本结论在 `n=4000` 大样本下因旧版无惯性 + `SpinVariable *= 0.50` 模型反转且存在弹量节流死代码与隧道 4 边外扩问题，上述缺陷均已于上方 2026-12-07 条目修复并待 Ubuntu Release 大样本重跑）：首轮定位并修复了 `OpeningCapture` 驶出隧道后仍锁死 `AlignStraight` 与 `if (enable_dynamic_defend) hit_prob *= 0.70` 偏置，收窄滞回带至 `25 J → 32 J`；当轮 `ctest` 12/12 PASS（1.96 s）、`analyze_trace.py` 中文复盘正常。

## Decision

Date: 2026-12-06

Context: PR #2（M1 重构与 `diesel_decision` 命名同步）6/6 CI 全绿后，上游依赖仓（`diesel_interfaces`、`diesel_platform`、`diesel_navigation` 等）尚未开始同步变更，本机 Ubuntu 也未运行 `diesel_simulation`。决策仓需要继续推进可独立落地的实战能力与量化验证基线。

Decision: 基于 `feat/rmul2027-m1-core`（`1675504`）切出 `feat/rmul2027-m2` 推进 M2 选项 A：
1. **中央区动态候选点评分器与地图解耦**：在 `diesel_decision_core` 内定义零外部依赖的 `CostQuery` 回调接口，由 `DefendPointScorer` 结合障碍余量、42mm 切向规避、居中余量、交战距离与换点滞回实时选点；`DieselNavigationBackend` 负责将 `diesel::nav::Costmap` 桥接至 `CostQuery`，确保核心库继续零外部依赖且可独立单测；
2. **2027 RMUL 3V3 轻量 2D 对局仿真使用纯 C++17 主引擎**：直接复用本仓真实 `WorldSnapshot`、`StateEstimator`、`run_decision` 与 `DefendPointScorer`（不含 `FailureRecovery` / `SkillExecutor` / `NavEngine`，完整闭环由 M3-A 的 `diesel_real_map_integration_test` 覆盖），保证核心状态机与实车同源、同种子可复现，并纳入 CTest 与 GitHub CI 自动回归；
3. **结构化 JSONL 黑匣子日志**：单线程无锁轻量写入，ROS 节点通过 `trace_log_path` 可选启用（默认关闭），覆盖 `execution_plan.md` 要求的逐周期源/单调时间戳、mask、评分、安全门与执行状态可追溯性；
4. **多套 YAML 战术包**：在 `config/profiles/` 下提供 `balanced` / `aggressive` / `no_tunnel` 三套预设，便于赛场按对手风格与实测隧道净高（243 mm vs 250 mm）一键切换。

Breaking Changes: 无破坏性变更；`SkillExecutorConfig` 与 `DecisionNode` 参数均以带默认值的向后兼容方式扩展，M1 全部 9 组测试与既有配置继续兼容。

Validation: 2026-12-06 经用户 Ubuntu ROS 2 Jazzy `~/diesel_build/diesel_m2` 实跑截图验收：`colcon build`（含 `diesel_navigation` 适配器，未传 `-DCMAKE_BUILD_TYPE=Release` 的调试构建）通过、`ctest` 12/12 通过（1.84 s）、`smoke_ros_runtime.py` 返回 OK、`smoke_diesel_ros_runtime.py` 返回 PASS。注：2026-12-07 PR #3 审阅指出当轮记录的 `~2.1 μs / ~35 ms` 属非 Release VMware 耗时且旧版 `safety_violations=0` 复用了被测 `compute_action_mask()` 构成自证、同时 `TunnelBlocked` 隧道命中为 0；上述问题均已在上方 2026-12-07 条目彻底修复并改为独立安全预言机与 Release 口径复测。

## Decision

Date: 2026-12-06

Context: 组织仓库已统一更名为 `diesel_*`（`ZQU-Foray/diesel_decision` 的 `dev` 分支已合入 PR #1 `490fde0`，将旧层文件迁为 `.diesel-layer`），同时兄弟仓 `diesel_navigation` 采用 `include/diesel/nav/*.hpp`、`namespace diesel::nav`、`Apache-2.0` 许可及 `smoke_*.py` 冒烟脚本命名。原 `test/ros_runtime_test.py` 与 `test/diesel_ros_runtime_test.py` 命名会触发 `.github/workflows/ci.yml` 中无 ROS 环境的 `test-python`（`pytest -v`）作业导入 `rclpy` 失败。

Decision: 用户确认合入 `dev` 前执行全仓 `diesel_decision` 命名同步与 CI 阻碍项修复：
1. 将本地 `origin` 指向 `https://github.com/ZQU-Foray/diesel_decision.git` 并无冲突合并 `origin/dev`（`490fde0`），保留组织名 `ZQU-Foray` 与文档仓名 `foray_docs`；
2. 采用与 `diesel_navigation` 一致的主流命名规范：ROS 包名与 CMake 项目改为 `diesel_decision`，头文件迁至 `include/diesel/decision/*.hpp`，C++ 命名空间改为 `diesel::decision`，CMake 开关与导出目标改为 `DIESEL_BUILD_SKILLS`、`DIESEL_BUILD_ROS`、`diesel_decision_core`、`diesel_decision_skills`、`diesel_decision_nav_core`、`diesel_decision_nav_backend`、`diesel_decision::`、`diesel_decision_node`、`diesel_mock_world`；
3. 更新 `package.xml` 维护者为 `YL808925 <2455356265@qq.com>`、许可证为 `Apache-2.0`；
4. 将两个 ROS 冒烟脚本重命名为 `test/smoke_ros_runtime.py` 与 `test/smoke_diesel_ros_runtime.py`（并将 `os.environ` 移入 `main()` 消除 `ruff` E402），同步更新 `.github/workflows/skills.yml` 与 `.github/workflows/ros-runtime.yml`；
5. 本地执行全部静态校验后，交由用户在 Ubuntu `~/diesel_build/diesel_m1` 完成全量 `colcon build`、`ctest`、两项冒烟及 `clang-format` / `ruff` / `black` 校验后再推送并发起目标为 `dev` 的 PR。

Breaking Changes: ROS 2 包名、头文件路径（迁至 `diesel/decision/*.hpp`）、C++ 命名空间（`diesel::decision`）、CMake 选项/目标/导出命名空间（`DIESEL_BUILD_*`、`diesel_decision::`）、节点与参数 YAML 根键（`diesel_decision_node`、`diesel_mock_world`）以及冒烟脚本路径全部统一至 `diesel_*`；调用方与下游工作空间须全新构建并更新引用。

Validation: 本机已完成全部 22 个 C++ 源文件/示例/测试的 `arm-none-eabi-g++ -std=c++17 -Wall -Wextra -Wpedantic -fsyntax-only` 零警告检查、XML/YAML/ROS 消息/Python/命名卫生交叉校验，以及 `clang-format --dry-run --Werror` / `ruff check .` / `black --check --diff .` 全部通过；2026-12-06 用户已在 Ubuntu ROS 2 Jazzy 全新目录 `~/diesel_build/diesel_m1` 确认 `colcon build`、`ctest`（9/9）及 `smoke_ros_runtime.py` / `smoke_diesel_ros_runtime.py` 全部通过。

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

2026-12-06 Commit 2 落地：`types.hpp` 新增 4 通道正交意图（`ChassisMode / AimPolicy / FirePolicy`）、2027 真实协议分通道观测与分级看门狗参数（1 Hz=2200 ms、3 Hz=1000 ms、10 Hz=400 ms、定位=250 ms）；新增 `state_estimator` 实现红蓝方中心对称镜像、复活虚弱 30 s 无敌推导机、中央区 0–5 进度积分校准与 42mm 受击 DPS 估计，并新增 `diesel_state_estimator_test`（原测名）。全部 21 个 C++ 源文件/测试通过 `arm-none-eabi-g++ -std=c++17 -Wall -Wextra -Wpedantic -fsyntax-only` 零警告检查；运行时 `ctest` 待 Ubuntu 执行。

2026-12-06 Commit 3 落地：统一 L5-b/a/c 链路，彻底消除 `hysteresis.cpp` 绕开 `decide()` 的架构分裂；`Weak` 安全门放行 `RecoverWeakness` 且强制 `AimPolicy::None + FirePolicy::HoldFire`；撤退与解虚弱默认回满血（100%）出山；中央区观测切至 1 Hz `max_event_age_ms=2200 ms`；实现残局最后 15 s 拼控区调制、42mm 高威胁提前撤退、有条件短距前压（2.5 m 半径 + R45 禁区围栏 + 5 s 上限）与 4 通道硬安全钳位（隧道禁陀螺、低缓冲能量切 `EcoSave`、近 260 热限软停火）。全部核心源码与测试通过 ARM GCC C++17 严检。

2026-12-06 Commit 4 落地：重写自愈型 `FailureRecovery v2`——以 20 s 滑动时间窗 + 2s→4s→8s 指数退避替代整局永久耗尽锁死；保留 Hold/Idle 取消确认屏障；任务成功、复活与新局自动清理失败窗口；`OpeningCapture` 连续失败自动输出 `should_bypass_tunnel()` 建议切换绕外路；冷却期间仅停底盘、不切断云台自卫索敌与火控建议。通过 ARM GCC C++17 严检。

2026-12-06 Commit 5 落地：将 7 棵割裂原型 XML 收束为单一 `behavior_trees/sentry_main.xml`（`ReactiveFallback` 主树 + 标量黑板端口 `{requested_skill}/{goal_frame}/{goal_x}/{goal_y}/{goal_yaw}` + 8 个 `_autoremap="true"` 子技能树，支持 Groot2 可视化）；`SkillExecutor` 补齐 `RecoverWeakness` 回满等待、开局按定位断点续行与 `TunnelBypassed` 绕外路、中央区离区自动拉回与多点躲 42mm 轮换、蓝方坐标自动中心对称镜像；修复 `DieselNavigationBackend` 位姿超时硬编码与运行中重发静态图误取消问题；同步升级 `PrototypeWorld/Decision.msg`、`decision_node.cpp`、`decision.yaml`、模拟脚本与全部 C++/Python 测试。全量 C++17 严检、XML 节点交叉校验、YAML 参数核对、ROS 消息字段核对与 Python 编译检查全部通过；待 Ubuntu 虚拟机执行 `colcon build`、`ctest`（预期 9 组）与两项 ROS 冒烟验收。

2026-12-06 Ubuntu M1 首次联测反馈：`colcon build` 一次通过，`ctest` 8/9 通过、`ros_runtime_test.py` 返回 OK；仅 #7 `diesel_all_skills_test`（原测名）在 `full HP after weakness clear must succeed` 失败。根因：无状态 `compute_action_mask` 与 `enforce_safety` 在 `hp_ratio == 1.0` 时提前屏蔽了 `RecoverWeakness`，导致 `SkillExecutor` 在 `WaitForWeaknessCleared` 收到满血帧返回 `SUCCESS` 前就把请求拦成了 `Hold`。修复：无状态前置放行与 `Retreat` 保持一致（`Alive && navigation_available`），继续由有状态 `compute_action_mask(world, state, ...)` 严格门控 `weakness_recovery_active`。

2026-12-06 Ubuntu M1 复测验收（用户确认，基于 `b8aa42f`）：`~/diesel_build/m1` 构建成功，`ctest` 9/9 全部通过，`ros_runtime_test.py` 与 `diesel_ros_runtime_test.py` 两项 ROS 冒烟均通过。验证范围覆盖 M1 离线决策核心、态势估计器、自愈恢复、单主树 `sentry_main.xml` 与模拟 ROS/导航闭环；真实裁判串口、真实电控 RoboLink、定位 TF/动态障碍与场地标定点位仍在后续跨仓联调范围。

## Decision

Date: 2026-12-02

Context: 源码级接口审计发现定位健康契约有明确 pose_valid，但当前导航 ROS adapter 尚未接 localization TF 或任务 action/cancel feedback；视觉 wire schema 的绝对时间与后端单调时间不同，后端快照结构缺 schema 中 track id/target_class，且无 IFF。

Decision: 不直接序列化视觉 backend 内部结构为协议消息，也不把当前 goal_pose/cmd_vel demo 视为可接入决策执行器的完整导航契约。先定义时钟域映射、轨迹 ID/类别来源、敌我身份来源和导航任务终态反馈，再进入 ROS adapter 实现。

Validation: 核对 localization 的 LocalizationState.msg、MapMeta.msg、conversion.cpp 与 localization_node.cpp；navigation 的 README、nav_node.cpp；interfaces 的 vision.yaml/生成消息；vision backend 的 world_snapshot.hpp 和 tracker 接口。当前 Windows 环境未发现 C++ 编译器及 ROS 2，未运行构建或测试。

## Decision

Date: 2026-12-02

Context: 用户确认决策仓需保留，其余旧名依赖 checkout 可删除并按新名重克隆。本机原有定位、导航、视觉、接口和 platform checkout 与正式仓名/当前 dev 存在差异。

Decision: 清理旧名依赖目录并将 `diesel_interfaces`、`diesel_platform`、`diesel_localization`、`diesel_navigation`、`diesel_vision_backend`、`diesel_simulation`、`diesel_ws` 的 dev 分支浅克隆到规范名目录。保留决策仓本地工作区（现已对应 `diesel_decision`）。以新 checkout 为后续审阅基线，并在 integration.md 起草跨仓接口矩阵。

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
自瞄仓尚未克隆；随后已在本地检查 `diesel_vision_backend`（原自瞄仓）的 `dev` 分支。

Decision: 先在 README 和 integration.md 定义留守与输出并行的边界。
决策器只提供高层搜索/跟踪或目标偏好意图；自瞄反馈目标状态与健康度，
发射许可由独立火控安全链判定。现阶段不新增未确认的 ROS 话题、协议字段
或直接开火动作，也不让 `Pursue` 默认抢占中央区控制任务。

Validation: 对照当前 `WorldSnapshot`、`PrototypeDecision` 与对接清单确认
现有接口只有目标导航与诊断输出，没有自瞄/发射契约。自瞄 dev 版提供
`AimPipelineResult.snapshot` 和 `NativeControlFeedback` 的 C++ 接口，但未提供决策器
可直接订阅的 ROS 节点，且控制环仅发送云台有效位，不发送发射命令。
此处曾以旧本地 platform 副本误判包/目标名冲突；上方 2026-11-18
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

2026-11-14 Ubuntu p8 首次构建在链接导航适配共享库时失败：
`diesel_navigation` 静态库中 `nav_engine.cpp.o` 的 `R_X86_64_PC32` 重定位
不能用于共享库。将本仓封装的静态导航目标设为 `POSITION_INDEPENDENT_CODE ON`；
修复后仍需 Ubuntu 重新编译和测试，不能把 CTest 的 `Not Run` 视作逻辑测试失败。
随后用户在同一 p8 目录重新编译成功，CTest 7/7 全通过（2026-11-14 截图）。
这是适配器离线与构建验证，尚不能证明 map/odom/cmd_vel 的 ROS 运行链路。

安装闭环复核发现导航适配目标受 ament 的共享库设置影响，原型只把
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
2026-11-07 用户截图确认全新 `~/diesel_build/p7` 编译成功，CTest 6/6 通过。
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
integration.md 仅为接口讨论稿，正式跨仓定义仍归 diesel_interfaces。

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
使用 ROS 构建开关（现统一为 `DIESEL_BUILD_ROS`）构建本仓局部原型消息和 rclcpp 节点，默认模拟导航。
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

Context: 早期恢复副本无 Git 元数据，需要接回组织仓库历史。

Decision: 重新克隆正式决策仓库（现 `diesel_decision`），从 origin/dev 创建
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
`diesel_interfaces` 的正式 schema 与实车执行接口尚未冻结。

Decision: 先实现无 ROS 运行时依赖的 C++17 离线决策核心，
沿用 `decide(world, mask)` 战术签名。L5-b 计算 mask，L5-a 选意图，
L5-c 对有效性、时间戳、mask 和目标 IFF 做二次复核。
任何火控输出暂不进入 P0。所有跨仓类型在本版中标为内部原型，
未来通过 `diesel_interfaces` 正式类型或适配器替换。

Reason:
- 可先对决策顺序、异常输入和安全降级做离线测试
- 不依赖未冻结的 ROS 2 话题或 Nav2 接口
- 保持决策输出为意图，避免提前耦合硬件命令

Alternatives:
- 直接复制参考战队的行为树与 Nav2/串口装配

Rejected:
- 参考仓的消息、串口和动作节点与本队跨仓契约未对齐
- 参考仓页面未给出可直接采用的本队安全规则和许可依据

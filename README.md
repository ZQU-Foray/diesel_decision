# diesel_decision

> **L5** · owner 角色：决策

L5 三层决策 + L2 横向协同端口 + X5 分布式协同

决定「做什么」，但只输出**意图**——安全包络由技能层与安全门强制。

## M3.6：2027.1.6 完整形态考核包（全自动绕桩、四要素可视化与开源合规，2026-12-26 冻结）

面向 2027.1.6 15:00 完整形态考核（方案 A：由 `diesel_decision_node` 内嵌 `diesel::nav` 核心直接完成多航点全自动导航闭环与 RViz2 四要素可视化，不阻塞等待独立 `NavigateToGoal.action`），在**100% 保持 M1–M3.5 比赛模式与全部既有单测/冒烟向后兼容**的前提下，冻结以下需求：

1. **连续多航点路径拼接与单调滑窗跟踪（支撑必做项 1：6 m × 1 m 全自动全速绕桩与选做项 3：比赛场地自主演示）**：
   - 考核必做项 1 几何口径：共 6 个位置（起始位置 + 4 个转弯标志物 + 终点位置），按**横向 6 m、纵向 1 m**交替排布；机器人全自动、全速（底盘功率不限）沿 S 型轨迹绕过全部 4 个标志物且不碰桩，抵达终点自动停机，以起→终用时计分；
   - `DieselNavigationBackend` 新增连续多航点接口（`start_route` / `poll_route` / `cancel_route` / `route_state` / `active_path` / `invalidate_pose` / 只读 `query_map()` 导出）：
     - 在与 `NavEngine` 同源的车体半径膨胀代价图（含实时动态障碍与隧道开关）上逐段执行 `AstarPlanner` 拼接连续无碰撞全局路径；
     - 采用**前向单调弧长滑窗**（默认 `4.5 m`）驱动 `PursuitController` + `guard_` 碰撞预判：彻底消除逐航点启停掉速与 S 弯/往返路径跨腿跳点，直道全速、弯道自动曲率降速、仅在最终终点平滑停机；
     - 支持单趟到终点自动停机（`loop = false`，必做绕桩）与多圈循环巡航（`loop = true`，选做场地展示）；实时记录起→终计时、行驶里程与重规划次数；
     - 动态障碍落入前方规划走廊时自动触发增量重规划（与停滞失败预算分离，避免连续动态避障误触发预算耗尽）；失定位（`invalidate_pose()` / 超时）、非法地图或取消立即归零速度。
2. **`diesel_decision_node` 免裁判考核模式、定位/动态障碍接入与 `/cmd_vel` 坐标系对齐**：
   - 新增免裁判直启开关 `assessment_mode`（默认 `false`，保持既有比赛状态机与冒烟行为零变化），配套参数 `assessment_waypoints`、`assessment_loop`、`assessment_continuous`、`assessment_waypoint_pass_radius_m`、`assessment_goal_tolerance_m`、`assessment_cone_markers`、`dynamic_obstacle_ttl_ms`（默认 `500 ms`）与 `viz_enabled`（默认 `true`）；
   - **底盘速度坐标系对齐（实车排雷）**：`NavEngine` / `PursuitController` 输出的 `(vx, vy)` 位于 `map` 坐标系；新增参数 `cmd_vel_frame`（默认 `"base_footprint"`，可选 `"map"`），当设为 `"base_footprint"` 时按 `-pose.yaw` 旋转至 REP-103 车体系再发布 `/cmd_vel`，防止车头非零偏航时跑偏撞桩；
   - **可选 `diesel_localization_ros` 强健康接线 + 标准 ROS 回落**：
     - CMake 探测到 `diesel_localization_ros` 时自动启用 `localization/state`（仅在 `pose_valid == true` 且非 `INITIALIZING`/`LOST` 且新鲜有限时放行，失定位立即 `invalidate_pose()` 停机）与 `localization/dynamic_obstacles`（保守外接圆半径 + `500 ms` TTL + 空数组即清）；
     - 新增通用 `/decision/dynamic_obstacles_circles`（`geometry_msgs/PoseArray`，`x/y` 圆心、`z` 半径）与 `/decision/emergency_stop`（`std_msgs/Bool`，`transient_local` 锁存急停，任一模式下置 `true` 立即归零 `/cmd_vel`），确保脱离实车定位包也可在 Ubuntu VM 完整验收避障与急停。
3. **RViz2 导航四要素同步可视化（支撑选做项 3：移动、定位、避障、路径规划）**：
   - `backend:=diesel` 且 `viz_enabled:=true` 时发布全套标准可视化话题，并配齐 `config/rviz/sentry_nav_assessment.rviz`：
     - **定位**：`/decision/viz/robot_trail`（`nav_msgs/Path` 实走轨迹）、`/decision/viz/robot_footprint`（`visualization_msgs/Marker` 593×593×243 mm 实车外框）；
     - **避障**：`/map` 静态图 + `/decision/viz/inflated_costmap`（`nav_msgs/OccupancyGrid` 实时膨胀代价图）+ `/decision/viz/dynamic_obstacles`（`MarkerArray` 实时动态障碍红圈）；
     - **路径规划**：`/decision/viz/planned_path`（`nav_msgs/Path` 实时规划路线）+ `/decision/viz/waypoints`（`MarkerArray` 航点色码标牌：已通过绿 / 当前黄 / 未到灰，及可选考核转弯标志物橙柱）；
     - **自主移动**：`/decision/viz/cmd_vel_arrow`（`Marker` 实时速度矢量箭头）+ `/decision/viz/hud_text`（`Marker` 状态/进度/计时/速度/定位健康看板）。
4. **考核战术包、启动文件与离线仿真录屏演练台**：
   - 新增 `config/profiles/assessment_slalom.yaml`（官方 6 m × 1 m 4 桩 S 型 13 航点单趟全速配置）与 `config/profiles/assessment_field_demo.yaml`（RMUL 2027 比赛场地循环避障展示配置）；
   - 新增 `launch/assessment.launch.py`、纯 ROS 2 离线仿真台 `scripts/assessment_sim_harness.py`（支持 `--scenario slalom|field`、全向运动学积分、TF 广播与动态障碍注入，供 RViz2 无真车直出录屏）及隔离域端到端冒烟 `test/smoke_assessment_ros_runtime.py`。
5. **开源审查合规**：
   - 补齐仓根标准 Apache-2.0 `LICENSE`（与 `package.xml` 一致），并在下文登记第三方开源依赖与许可证边界。

> **M3.6 考核一键启动命令（Ubuntu 22.04 + ROS 2 Humble，离线录屏 / 实车共用）**：
>
> ```bash
> source /opt/ros/humble/setup.bash
> source <colcon 工作空间>/install/setup.bash
> # 必做项 1（6 m × 1 m 全自动全速绕 4 桩 + RViz2，实车联调将 sim:=false 并接入定位/底盘）：
> ros2 launch diesel_decision assessment.launch.py \
>   scenario:=slalom sim:=true inject_dynamic:=true rviz:=true \
>   nav_dir:=<diesel_navigation 路径>
> # 选做项 3（RMUL 2027 真实 2.5 cm 场地循环避障展示 + RViz2 四要素可视化）：
> ros2 launch diesel_decision assessment.launch.py \
>   scenario:=field sim:=true inject_dynamic:=true rviz:=true \
>   nav_dir:=<diesel_navigation 路径>
> # 任一模式软件急停（transient_local 锁存，立即归零 /cmd_vel；置 false 续行）：
> ros2 topic pub --once --qos-durability transient_local \
>   /decision/emergency_stop std_msgs/msg/Bool "{data: true}"
> ```
>
> **M3.6 全量实测基线（2026-12-26，`ubuntu22-vm` Ubuntu 22.04.5 LTS + ROS 2 Humble + `ros-humble-behaviortree-cpp 4.11.1`，分支 `feat/rmul2027-onboard-prep`）**：
> - **Suite A（`ci-ros2.yml` Humble `AUTO --symlink-install -DCMAKE_BUILD_TYPE=Release`）**：
>   `colcon test` **12/12 PASS**（`0.85 s`，`0 errors / 0 failures / 0 skipped`）、`smoke_ros_runtime.py` **OK**（`1.828 s`）；
> - **Suite B（`-DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation>` Release）**：
>   `ctest` **14/14 PASS**（`7.52 s`，含 `#1 diesel_nav_backend_test` `0.39 s` 6 m × 1 m 绕桩/动态避障/失定位闭环与 `#14 diesel_real_map_integration_test` `6.28 s`）、`smoke_ros_runtime.py` **OK**（`1.838 s`）、`smoke_diesel_ros_runtime.py` **PASS**、
>   `smoke_assessment_ros_runtime.py` **PASS**（`0.6 rad` 非零初始偏航全自动绕 4 桩 + 中途急停归零续行 + 动态避障 + 8 路 RViz2 话题验证，`min_cone=0.508 m`、`min_dyn=0.550 m`、`cmds=590`）；
>   `ros2 launch diesel_decision assessment.launch.py` `slalom`（`2.64 s`）与 `field`（实图 512×352 `rmul_2027.pgm`，`9.11 s`）带动态障碍注入联跑均无报错且残余节点 `0`；
> - **Suite C（`diesel_localization_ros` + `diesel_navigation` 联合构建与活体测试）**：
>   CMake 直接链接 `diesel_localization_ros::diesel_localization_ros__rosidl_typesupport_cpp` 并启用 `DIESEL_HAS_LOCALIZATION_MSGS=1`，`ctest` **14/14 PASS**（`7.60 s`）；隔离域活体测试验证 `LocalizationState` `STATE_OK`（`yaw=0.4`、屏蔽冲突 `/odom`、消费 `DynamicObstacleArray` 渲染红圈、`cmd=(0.23, -0.19)`、`LOC_OK | obs=1`）→ `STATE_LOST`（拒回退合法 `/odom`、空数组即清障碍、瞬时归零 `0.00 m/s`、`PoseInvalidOrStale`、`POSE_STALE | obs=0`）→ `STATE_OK` 自动恢复续行全部通过，残余节点 `0`；
> - **Suite D（静态门禁与 Python 单测）**：`clang-format 23.1.5` 47/47 文件 0 差异、`black 26.10.1` 9/9 文件 0 差异、`ruff check --isolated .` PASS、`python3 -m pytest -v test/test_analyze_trace.py` **3/3 PASS**（`0.12 s`）、`verify_m1.py` 5/5 PASS（62 参数 / 17 BT 节点 / 0 非白名单命名残留）、7 份 YAML/RViz 解析通过、私有宿主机路径清零。
> - **真车联调前置提醒**：`diesel_platform/dev` 当前仍缺实车 `/cmd_vel → RoboLink` 串口桥节点（可复用 `diesel_simulation/src/diesel_sim_mcu/src/sim_mcu_bridge.cpp` 的 `UsbCdcPort + RoboLinkHostLink` 模板适配 `/dev/ttyACM*`）；联调前须先核对底盘坐标系与 `cmd_vel_frame`（默认 `base_footprint`）一致并测通物理急停与 `/decision/emergency_stop`。

### M3.6.1 实车调车加固与选做项 5 隧道考核（2026-12-31 冻结）

面向哨兵真车下地调车与 2027.1.6 15:00 完整形态考核现场标定，在保持全部既有默认行为与 CI 矩阵 100% 向后兼容的前提下，增量冻结以下 5 项能力：

1. **实车调车安全开关、限速覆盖与刚体坐标偏移**（全构建无条件声明校验，保障无 `geometry_msgs` 的 `ros-runtime.yml` CI 持续绿灯）：
   - `assessment_start_paused`（`bool`，默认 `false`）：为 `true` 且启用 `assessment_mode` 时，节点启动即锁定 `external_estop_=true` 并输出告警，持续发布零速与完整 RViz2 可视化，待现场核对定位/桩位后发布 `/decision/emergency_stop=false` 放行；
   - `assessment_max_linear_mps`（`double`，默认 `0.0`，合法域 `[0.0, 6.0]`，6.0 m/s 为全向底盘物理安全上限）与 `assessment_max_accel_mps2`（`double`，默认 `0.0`，合法域 `[0.0, 15.0]`）：`0.0` 沿用 `nav_params_file` 默认值；`> 0.0` 在 `assessment_mode` 下覆盖 `PursuitParams::max_linear` / `max_accel`（并同步钳位 `min_approach_speed <= max_linear * 0.5`），支持实车 `0.6 → 1.2 → 2.0 → 全速` 渐进提速；
   - `assessment_frame_offset`（`double[3]`，默认 `[0.0, 0.0, 0.0]`）：刚体二维变换 `[dx_m, dy_m, dyaw_rad]`，启动时对全部 `assessment_waypoints` 与 `assessment_cone_markers` 先绕原点旋转再平移，便于直接对齐现场建图原点。
2. **`/cmd_vel` 非有限值拦截与退出归零**：
   - `publish_cmd_vel()` 发布前强制校验三轴速度均为有限值，遇 `NaN`/`Inf` 立即 fail-closed 归零；
   - 节点注册退出钩子（`SIGINT` / `rclcpp::on_shutdown` 与 `spin` 返回后双保险），停机瞬间主动发布零速 `geometry_msgs/Twist`，防止底盘控制器依赖超时前滑行。
3. **`launch/assessment.launch.py` 参数补全**：
   - 补齐 `nav_dir` 参数（修复文档示例与 launch 声明不一致问题），并透传 `profile_file`、`scenario:=slalom|field|tunnel`、`start_paused`、`max_linear`、`max_accel`、`offset_x`、`offset_y`、`offset_yaw`、`tunnel_bypass`；仿真模式下同步将 `--nav-dir` 传给 `diesel_assessment_sim`。
4. **选做项 5（+5 分）：250 mm 隧道连续往返 3 次考核配置**：
   - 新增 `config/profiles/assessment_tunnel.yaml`，复用 RMUL 2027 官方红方隧道 `(2.40, 7.46) <-> (4.60, 7.46)` 执行 3 趟连续穿越（`[4.60, 7.46, 0.0, 2.40, 7.46, 0.0, 4.60, 7.46, 0.0]`）；采用 **`assessment_continuous: false`** 离散航点模式，避免 180° 往返路径在 4.5 m 单调前向滑窗内自重叠；限速 `1.0 m/s`、`2.5 m/s²` 抑制 243 mm 车高在 250 mm 净高隧道内的俯仰弹跳；
   - `scripts/assessment_sim_harness.py` 新增 `--scenario tunnel`（加载 `rmul_2027.yaml` 并置于西入口 `(2.40, 7.46)`）与 `--nav-dir`。
5. **现场 6 m × 1 m 绕桩标定 YAML 生成器（纯标准库）**：
   - 新增 `scripts/generate_slalom_profile.py`（安装为 `diesel_generate_slalom`）：输入现场实测 `--start X Y` 及 `--heading-deg` 或 `--cone1 X1 Y1`（自动反算旋转角并校验实测桩距与官方 `6.083 m` 偏差），一键生成严格符合 6 m × 1 m 几何布局、默认开启 `assessment_start_paused: true` 的绕桩 YAML；
   - 配套纯 Python 无 `rclpy` 单测 `test/test_generate_slalom_profile.py`（纳入 CI `test-python` `pytest`）。

> **实车 5 步调车与 1.6 考核操作清单**：
>
> ```bash
> # 1) 建图后在 RViz2 拾取起点 (X0,Y0) 与 1 号桩 (X1,Y1)，一键生成现场绕桩配置（默认 start_paused=true）：
> ros2 run diesel_decision diesel_generate_slalom \
>   --start <X0> <Y0> --cone1 <X1> <Y1> --max-linear 0.6 --max-accel 2.0 -o /tmp/field_slalom.yaml
> # 2) 实车先低速暂停启动，核对 RViz2 中地图/桩位橙柱/轨迹与真车位置一致（确保底盘桥已订阅 /cmd_vel）：
> ros2 launch diesel_decision assessment.launch.py \
>   profile_file:=/tmp/field_slalom.yaml sim:=false start_paused:=true max_linear:=0.6 rviz:=true \
>   nav_dir:=<diesel_navigation 路径>
> # 3) 确认无误后发 false 放行起跑（随时发 true 锁存急停；Ctrl-C 退出也会立即刷出两次零速）：
> ros2 topic pub --once --qos-durability transient_local \
>   /decision/emergency_stop std_msgs/msg/Bool "{data: false}"
> # 4) 渐进提速冲刺（0.6 -> 1.2 -> 2.0 -> 3.0+ m/s），正式计时可直接覆盖 max_linear/max_accel：
> ros2 launch diesel_decision assessment.launch.py \
>   profile_file:=/tmp/field_slalom.yaml sim:=false start_paused:=true max_linear:=2.5 max_accel:=6.0 rviz:=true \
>   nav_dir:=<diesel_navigation 路径>
> # 5) 选做项 3（比赛场地展示）与选做项 5（250 mm 隧道往返 3 次，先确认车高含地胶可过）：
> ros2 launch diesel_decision assessment.launch.py \
>   scenario:=field sim:=false start_paused:=true max_linear:=1.2 rviz:=true nav_dir:=<diesel_navigation 路径>
> ros2 launch diesel_decision assessment.launch.py \
>   scenario:=tunnel sim:=false start_paused:=true rviz:=true nav_dir:=<diesel_navigation 路径>
> ```
>
> **M3.6.1 全量实测基线（2026-12-31，`ubuntu22-vm` Ubuntu 22.04.5 LTS + ROS 2 Humble + `ros-humble-behaviortree-cpp 4.11.1`，分支 `feat/rmul2027-onboard-prep`）**：
> - **Suite A（`ci-ros2.yml` Humble `AUTO --symlink-install` Release）**：
>   `colcon test` **12/12 PASS**（`0.93 s`，`0 errors / 0 failures / 0 skipped`）、`smoke_ros_runtime.py` **OK**（`1.965 s`）；
> - **Suite B（干净无定位环境 `m36_full`，`-DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation>` Release）**：
>   `ctest` **14/14 PASS**（`8.33 s`，`#1 diesel_nav_backend_test` `0.44 s`、`#14 diesel_real_map_integration_test` `6.97 s`）、`smoke_ros_runtime.py` **OK**（`1.852 s`）、`smoke_diesel_ros_runtime.py` **PASS**、
>   `smoke_assessment_ros_runtime.py` **PASS**（启动暂停 `start_paused=true` 零速保持 + RViz2 预显 + 放行 + `max_linear=2.2` 限速 + 中途急停 + 动态避障 + 8 路 RViz2 话题，`min_cone=0.487 m`、`min_dyn=0.537 m`、`peak_v=2.20 m/s`、`cmds=837`）；
>   `assessment.launch.py`（未设 `DIESEL_NAV_SOURCE_DIR`，纯传 `nav_dir:=`）：`slalom` 进入 `Running`（`2.97 s`，`max_v=0.60 m/s`）、`field` 实图进入 `Running`（`9.95 s`，`max_v=0.47 m/s`）、`tunnel` 连续往返 3 次实图通关（`21.22 s`，`phase=Succeeded`，`wp=3`，`cmds=252`）、`diesel_generate_slalom` + `profile_file` + `start_paused:=true` 启动锁存 `EmergencyStop` 零速通过；
> - **Suite C（`m36_loc_dec` 链接 `libdiesel_localization_ros__rosidl_typesupport_cpp.so`）**：
>   `ctest` **14/14 PASS**（`8.52 s`）；活体三阶段 + `SIGINT` 刷零验证全过（`SUITE_C2_PASS`：`LOC_OK | obs=1` `cmd=(0.46, -0.38)` → `STATE_LOST` `PoseInvalidOrStale` `0.00 m/s` `obs=0` → `STATE_OK` 恢复 `cmd=(0.29, 0.00)` → **`SIGINT` 瞬时刷出零速 `[C2 SHUTDOWN ZERO OK]`**），残余节点 `0`；
> - **Suite D（静态门禁与 Python 单测）**：`clang-format 23.1.5` 47/47 零差异、`black 26.10.1` 11/11 零差异、`ruff check --isolated .` PASS、`pytest -v test` **7/7 PASS**（`0.28 s`：含 `test_analyze_trace.py` 3/3 与 `test_generate_slalom_profile.py` 4/4）、`verify_m1.py` 5/5 PASS（66 参数 / 17 BT 节点 / 0 非白名单命名残留）。

## M3.5：跨进程局部代价查询与结构化视觉语义预置（2026-12-19 冻结）

在 M3-A（真实 STEP 地图 4 场景全链路与 ROS 2 Humble 统一）基础上，面向 `diesel_interfaces#20`（D01–D22）与
`diesel_interfaces#21`（`VisionTargetArray`）已达成共识的正式跨仓契约语义，在**零外部新接口包依赖**且**保持既有原型
`WorldSnapshot` / `PrototypeWorld.msg` / ROS 冒烟 100% 向后兼容**的前提下，完成两项纯 C++17 核心能力预置：

1. **纯 C++17 轻量 2D 局部代价查询器（`LocalCostmapQuery`）**：
   - 解决后续导航独立进程化（经 `NavigateToGoal.action` 通信、`diesel_decision_node` 不再内嵌 `NavEngine`）后，
     `DefendPointScorer` 仍需基于静态占据图与动态障碍实时避障评分的工程缺口；
   - 接入标准 2D 占据栅格 `OccupancyGrid2D`（兼容 ROS `nav_msgs/OccupancyGrid` 语义：`-1` 未知、`0..100` 占据，
     默认致死阈值 `65`），采用线性时间 $O(W \times H)$ 精确欧氏距离变换预计算静态车体膨胀（默认 `robot_radius_m = 0.32 m`、
     `inflation_radius_m = 0.58 m`、`cost_scaling_factor = 3.0`，与 `diesel_navigation` `shared.yaml` 593 mm 车体标定口径一致）；
   - 接入 `localization/dynamic_obstacles` 同语义动态障碍整帧快照 `DynamicObstacleCircle`（支持 `from_box(cx, cy, sx, sy)` 保守外接半宽）：
     - 每帧完整覆盖，收到空数组立即清空障碍，无历史残留；
     - 严格执行 `500 ms` TTL（对齐 `diesel_interfaces#20` 定位共识）：超时未更新自动清除过期障碍并使 `dynamic_obstacles_fresh(now_ms)` 返回 `false`；
     - 重复时间戳或乱序旧时间戳直接拒绝且**不得延长 TTL**；含 `NaN`/`Inf` 或负半径的损坏快照整帧拒绝；
   - `query(map_x, map_y, now_ms)` 与 `make_cost_query(now_ms)` 直接适配 `DefendPointScorer::CostQuery`，对未加载地图、越界坐标、
     非有限坐标、未知 `-1` 栅格与膨胀致死区严格 **fail-closed** 返回不可通行结果。
2. **结构化视觉目标语义升级（对齐 `diesel_interfaces#21`）**：
   - 新增 fail-closed 枚举（`0 = Unknown / Lost`）：`TargetArmorColor { Unknown=0, Red=1, Blue=2 }`、
     `TargetRobotType { Unknown=0, Sentry=1, Infantry=2, Heavy42mm=3 }`、`TargetTrackState { Lost=0, Detecting=1, Tracking=2, TempLost=3 }`；
   - 在 `WorldSnapshot` 增量扩展结构化字段（`target_structured_valid` 默认 `false`、`target_armor_color`、`target_robot_type`、
     `target_track_state`、`target_z_m`、`target_vx_mps`、`target_vy_mps`、`target_confidence`），旧调用方零改动向后兼容；
   - **`StateEstimator` 本地 IFF 判定 + 42mm 兵种统一 + 高台目标识别**：
     - 当 `target_structured_valid == true` 时，严格由 `target_track_state == Tracking`、目标新鲜度（`<= max_target_age_ms`，默认 `250 ms`）、
       三维坐标有限性、置信度（`>= min_target_confidence`，默认 `0.50` 且 `<= 1.0`）以及敌我阵营相反颜色
       （红 7 看蓝、蓝 107 看红；`Unknown`/己方/`Detecting`/`TempLost`/`Lost` 一律 fail-closed `false`）在本地推导 `enemy_confirmed`；
     - 统一 1 号重装 42mm 识别（`target_robot_id == 1 || target_robot_type == TargetRobotType::Heavy42mm`），驱动 `AimPolicy::PreferHeavy42mm`
       与 `FirePolicy::BurstFull`；
     - 新增高台目标高度阈值 `elevated_target_z_threshold_m`（默认 `0.35 m`，依据 2027 RMUL 哨兵不上台与高地台阶高度约束）：
       当目标高度 `>= 0.35 m` 或非有限时，L5-b 动作屏蔽与 L5-c 安全门双层拦截 `Skill::Pursue`（含防伪造 mask 绕过），
       同时**完整保留云台 `AimPolicy` 与 `FirePolicy` 对高台已确认目标的留守射击输出**；
   - **`DefendPointScorer` 目标速度短时提前量**：
     - 在真实 `map` 坐标系中对有限 `(target_vx_mps, target_vy_mps)` 叠加 `enemy_velocity_lookahead_s`（默认 `0.35 s`，对齐 42mm 典型弹道飞行窗口，
       并对异常超速做 `6.0 m/s` 物理上限钳位），再统一经 `to_canonical_pose` 镜像至红方标准系（天然保持蓝方速度反向对称）；
       非有限速度自动安全回落至当前目标位置。
   - **自瞄枚举去虚对齐**：2027 RMUL 3V3 常规裁判串口（`0x0003`）与视觉 `VisionTarget` 均无法获取敌方实时血量，
     将 `AimPolicy::PreferLowHp`（值 `4`）更名为 `AimPolicy::PreferNearest`（常规交战默认优先近距/易命中目标），
     与 `diesel_interfaces#20` `AutonomyIntent.msg` 提案保持 100% 语义一致。

> **M3.5 全量实测基线（2026-12-19，`ubuntu22-vm` Ubuntu 22.04.5 LTS + ROS 2 Humble + `ros-humble-behaviortree-cpp 4.11.1`，分支 `feat/rmul2027-onboard-prep`）**：
> - **Suite A（`ci-ros2.yml` Humble `AUTO` `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`）**：
>   `colcon test` **12/12 PASS**（`0.83 s`，含 `#5 diesel_local_costmap_query_test` `0.02 s`，`0 errors / 0 failures / 0 skipped`）、
>   `smoke_ros_runtime.py` **OK**（`2.051 s`）、残余节点 `0`；
> - **Suite B（`M3-A` Release + `-DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation>`）**：
>   `ctest` **14/14 PASS**（`6.74 s`，含 `#6 diesel_local_costmap_query_test` 与 `#14 diesel_real_map_integration_test` `5.94 s`，
>   在官方 512×352 @ `0.025 m` `rmul_2027.pgm` 上验证无 `NavEngine` 时的 `LocalCostmapQuery + DefendPointScorer` 动态避障）、
>   `diesel_real_map_demo` 4 场景全程 0 碰撞、`smoke_ros_runtime.py` **OK**（`4.558 s`）、`smoke_diesel_ros_runtime.py` **PASS**、残余节点 `0`；
> - **静态门禁与 Python 单测**：`clang-format 23.1.5` 47/47 文件 0 差异、`black 26.10.1` 6/6 文件 0 差异、
>   `ruff check --isolated .` PASS、`check_naming.sh` `rc=0`、`verify_m1.py` 5/5 PASS、`python3 -m pytest -v test/test_analyze_trace.py` **3/3 PASS**（`0.08 s`）。

## M3-A：真实 RMUL 2027 STEP 地图全链路闭环与动态障碍联调（2026-12-06 冻结）

在 M2.5（`feat/rmul2027-m2-tuning`，12/12 CTest 与 6/6 CI 全绿）基础上，接入兄弟仓 `diesel_navigation`
的官方 2.5 cm `rmul_2027.pgm`（来源 `RMUL2027_3V3_V1.0.0.stp`）与 `NavEngine` A* + 纯追踪控制器，补齐纯 2D
轻量博弈仿真无法验证的真实几何障碍、820 mm 隧道通过性、禁隧道绕外路与真实代价图动态避障闭环：

1. **官方 STEP 场地坐标校准（替换原型占位点）**：
   - 己方补给区撤退/出生点 `retreat_point` 校准为红方官方出生点 `(1.25, 6.75)`（来源 `diesel_simulation`
     `parameters.json`），在真实 `rmul_2027.pgm` 中离墙净空由旧占位 `(0.80, 7.20)` 的 `0.340 m` 提升至 `0.936 m`；
   - 对方补给禁区硬围栏 `enemy_supply_forbidden` 校准为 `[9.50, 0.00, 12.00, 2.00]`（红补给区 `[0.0, 2.5] × [6.0, 8.0]`
     的 180° 中心镜像）；
   - 红方开局隧道参考点位校准为入口 `(2.40, 7.46)`、出口 `(4.60, 7.46)`（实图净空均 `0.459 m` > 车体半径 `0.32 m`）、
     中央区占领点 `(6.00, 4.00)`（`config/decision.yaml` 中 `opening_enabled` 仍默认 `false`，不破坏通用冒烟）。
2. **`DieselNavigationBackend` 动态障碍注入、运行时隧道开关与膨胀代价查询**：
   - 保留静态底图 `static_map_` 与实时工作图 `active_map_` 分离，提供 `set_dynamic_obstacles(...)` 安全叠画/清除动态障碍
     （避免 `diesel::nav::Costmap::stamp_obstacles()` 直接覆盖基准底图导致障碍残留）；
   - 新增运行时隧道开关 `set_tunnel_enabled(bool)` 并在 `diesel_decision_node` 中与 `state_.tunnel_bypass_active`
     同步——修复原 `no_tunnel.yaml` / `TunnelBypassed` 仅跳过中间隧道点、但 `NavEngine` 仍自动走 `force_open`
     隧道的真实缺陷；
   - 维护与 `NavEngine::build_safe_map()` 同源的膨胀查询层 `query_map_`，使 `query_map_cost()`（供 `DefendPointScorer`
     消费）准确反映车体半径膨胀、动态障碍占位与隧道启用状态；同时暴露只读 `current_path()` 供轨迹诊断。
3. **真实 STEP 地图全链路闭环集成测试与中文诊断 CLI**：
   - 当启用技能层（`DIESEL_BUILD_SKILLS` 为 `AUTO` 检测到 BehaviorTree.CPP 4 或显式 `ON`）且传入 `DIESEL_NAV_SOURCE_DIR` 时构建 `diesel_real_map_integration_test`
     （纳入 CTest）与中文演示入口 `diesel_real_map_demo`（支持 `--dump-trace <路径.jsonl>` 对接 `scripts/analyze_trace.py`）；
   - 加载真实 `rmul_2027.pgm` + `shared.yaml` + `rmul_2027.yaml` + `rmul_2027.regions.txt`，20 Hz 闭环串联真实
     `StateEstimator` → `run_decision` → `FailureRecovery` → `SkillExecutor`（`sentry_main.xml`）→ `DefendPointScorer`
     → `DieselNavigationBackend`（真实 A* 与纯追踪速度积分），验证四项真实几何场景且全程零静/动态碰墙：
     1. 红方开局穿 820 mm 上隧道（验证命中官方 A3 窗口 `x∈[3.325,3.675], y∈[7.06,7.86]`、洞内强制 `AlignStraight`、出洞进圈解锁 `SpinVariable`）；
     2. 蓝方 180° 镜像穿下隧道（`robot_id=107`，验证命中蓝方 A3 窗口 `x∈[8.325,8.675], y∈[0.14,0.94]`）；
     3. 动态障碍堵死红方隧道出口 → `FailureRecovery` 触发 `TunnelBypassed` → 后端关闭隧道区域 → 真实 A* 规划绕红方高地南侧外路抵达中央区；
     4. 真实中央区静态防守点被动态障碍占位 → `DefendPointScorer` 查询真实膨胀代价图避开障碍、选出可达安全点并由 `NavEngine` 无碰撞抵达。

> **M3-A 与 PR #3 / #4 审阅修复验证状态（2026-12-07）**：
> - **M3-A 首轮实测基线（`1e274b4` / `3c728e9`）**：已在本机 Ubuntu ROS 2 Jazzy 全新目录 `~/diesel_build/diesel_m3a`
>   （命令传 `-DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation 路径>`）验收：
>   `ctest` **13/13 PASS**（22.81 s，含 `#13 diesel_real_map_integration_test`）；`diesel_real_map_demo` 4 场景全程
>   实体墙碰撞=0、动态障碍碰撞=0（红方穿洞 `9.15 s / 7.06 m` 最小净空 `0.258 m`、蓝方镜像 `9.15 s / 7.05 m` 最小净空
>   `0.259 m`、堵洞绕外路 `16.65 s / 9.95 m` 最低 `Y = 2.63 m` 最小净空 `0.238 m`、中央区动态换点 4 选 4 达且距动态障碍
>   `0.65–0.93 m`）；`smoke_ros_runtime.py`（OK）与 `smoke_diesel_ros_runtime.py`（PASS）通过。
> - **PR #2 / #3 / #4 审阅缺陷清零与 Ubuntu Release 全量复测（2026-12-08，`feat/rmul2027-m3a-realmap` `d9fd98a`）**：
>   - 已同步 PR #2 核心修复并逐项修复 PR #3/#4 暴露的 12 处真实缺陷（`MapCellCost` 默认 fail-closed、`MaintainCentralControl`
>     独立计时防抖、`BattleSim` 独立安全预言机 + 物理底盘陀螺角速度惯性模型 + 真实 `CostQuery` + 隧道堵路走廊命中、
>     `tactical_layer` 弹量节流死代码与隧道仅 X 轴外扩、`hysteresis` 异常帧清 `eco_save_active`、JSONL 真实落盘解析离线重放测试、
>     `analyze_trace.py` 缺失延迟报错与恢复统计分离、`no_tunnel.yaml` 补全开局参数及 ROS 参数全量校验/文档）；
>   - 新接入的独立安全预言机首次在 Ubuntu 复测中真实捕获 `StateEstimator::update_lifecycle()` 缺陷（显式 `Dead` 在下一 50 ms
>     帧遇滞后非零 `0x0201 current_hp` 时被 fail-open 覆写成 `Alive`），已在 `d9fd98a` 修复并补齐回归单测；
>   - **Ubuntu ROS 2 Jazzy `~/diesel_build/diesel_m3a`（`-DCMAKE_BUILD_TYPE=Release -DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation 路径>`）复测通过**：
>     - `ctest`：**13/13 PASS**（`5.74 s`，含 `#6 diesel_battle_sim_test` `0.38 s`、`#7 diesel_trace_logger_test` `0.04 s`、`#13 diesel_real_map_integration_test` `4.98 s`）；
>     - `pytest -v test/test_analyze_trace.py`：**3/3 PASS**（`0.20 s`）；
>     - `diesel_real_map_demo --dump-trace 3 /tmp/real_bypass.jsonl` + `scripts/analyze_trace.py`：4 场景实体墙/动态障碍碰撞均=0，
>       场景 3 无敌目标时火控 100% 保持 `HoldFire`（334 帧）、安全门统计与失败恢复退避（`RecoveryCooldown` 118 帧）分离展示，无缺失/错误延迟字段；
>     - `smoke_ros_runtime.py`（OK，`2.761 s`，含 `mock + dynamic_defend_scoring_enabled` 告警）与 `smoke_diesel_ros_runtime.py`（PASS）通过。
> - **ROS 2 Humble 统一与全量实测基线（2026-12-13，`Ubuntu 22.04.5 LTS` + `ROS 2 Humble` + `ros-humble-behaviortree-cpp 4.11.1`）**：
>   - 合并最新 `origin/dev`（`03f5bd6` 组织可复用 CI），并将 `skills.yml`、`ros-runtime.yml` 与活跃构建命令全部统一至 **ROS 2 Humble**；
>   - 完整复现组织 `ci-ros2.yml`（`colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`、`AUTO` 自动识别 `behaviortree_cpp::behaviortree_cpp`、`colcon test` **11/11 PASS**、`require-tests` 通过、`smoke_ros_runtime.py` OK，残余节点 `0`）；
>   - 同步验证独立自定义 BT4 前缀（`/opt/btcpp4` `4.6.2`，`RUNPATH` 含 `[$ORIGIN:$ORIGIN/..:/opt/ros/humble/lib:/opt/btcpp4/lib]`，`ctest` **11/11 PASS** `0.70 s`）；
>   - `M3-A` 全链路（`-DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation>`）：`ctest` **13/13 PASS**（`7.04 s`）、`diesel_real_map_demo` 4 场景 0 碰撞 + `analyze_trace.py` 正常、`pytest` **3/3 PASS**、`smoke_ros_runtime.py` OK（`1.926 s`）、`smoke_diesel_ros_runtime.py` PASS，残余节点 `0`；
> - **GitHub CI 与本机验证范围边界（已统一 ROS 2 Humble）**：
>   - `ci.yml`（Ubuntu 22.04 + `ros:humble`，复用组织仓 `ZQU-Foray/.github` 工作流）：`rosdep` 自动安装 `ros-humble-behaviortree-cpp`（4.11.1），以零参数 `AUTO` + `-DCMAKE_BUILD_TYPE=Release` 执行 `colcon build --symlink-install` 与 `colcon test`（无 BT4 环境下仍自动告警降级至纯 C++ 核心 + 轻仿真子集）；同步执行 `clang-format 23.1.5`、`ruff`、`black`、`pytest`；
>   - `skills.yml`（Ubuntu 22.04 + `ros:humble`）：显式开启 `-DDIESEL_BUILD_SKILLS=ON`，覆盖核心 + 行为树技能单测（不含外部 `diesel_navigation` 适配器与真实 STEP 地图测试）；
>   - `ros-runtime.yml`（Ubuntu 22.04 + `ros:humble`）：显式开启 `-DDIESEL_BUILD_ROS=ON`，覆盖 ROS 节点编译、单测与 `smoke_ros_runtime.py`；
>   - `diesel_nav_backend_test`、`diesel_real_map_integration_test` 与 `smoke_diesel_ros_runtime.py` 依赖外部 `diesel_navigation` 仓，仅在本机传入 `-DDIESEL_NAV_SOURCE_DIR` 时构建验收。
> - **待实车/Gazebo 关注项**：实测拐角最小实体墙净空 `0.238–0.259 m` 略小于 593 mm 车体半宽 `0.2965 m`（源于 `diesel_navigation` `shared.yaml` 当前 `inflation_span=1.2` 与 `guard_floor_ratio=0.6`），进入 Gazebo / 实车联调时须联动调大膨胀梯度或拐角降速。

## M2.5：策略精调与黑匣子中文复盘工具（2026-12-06 冻结，2026-12-07 审阅修订）

基于 M2 轻仿真基准对「重装 42mm 高压压制」场景的定量诊断，在不破坏 M1/M2 接口的前提下补齐：

1. **底盘缓冲能量滞回防抖（`eco_save_active`）与开局出隧道解锁小陀螺**：
   - `DecisionConfig` 新增 `buffer_energy_eco_exit_j`（默认 `32 J`，进入阈值 `25 J`，上限 `60 J`，赛规 §3.3.1.4）；
   - `DecisionState` 新增 `eco_save_active`，在 `< 25 J` 时锁存节能模式、恢复至 `>= 32 J` 或刚遭 42mm 重击且仍高于硬底线时释放；急停、坏数据、超时或 `power_heat` 通道失鲜时清除该短时锁存（保留 `retreat_active` / `weakness_recovery_active`），避免恢复后残留误降功率；
   - 修复 `OpeningCapture` 驶出隧道后仍锁死 `AlignStraight` 的实战缺陷：仅在隧道走廊内、**沿隧道行进 X 方向前后外扩 0.35 m**（保持 `y ∈ [7.05, 7.87]`，不向高地南侧外扩）或缺少有效定位时禁陀螺，出洞进中央区等待占领时正常启用 `SpinVariable`。
2. **1 号重装 42mm 主动集火压制与弹量硬节流**：
   - 当剩余允许发弹量 `<= conserve_ammo_threshold`（默认 `200` / 750 发）且非终局时，**所有非停火场景统一收敛为 `Conserve`**；
   - 弹量高于 `200` 发且锁定 1 号重装（`target_robot_id == 1`）或刚遭受 42mm 重击（`heavy_hit_recent`）时切为 `BurstFull`（仍严格受无已确认目标 `HoldFire`、220 热量软红线与虚弱/急停安全门 fail-closed 钳位）。
3. **仿真基准定位与去偏物理建模**：
   - `diesel_battle_sim` 严格定位为**状态机排错、协议看门狗与安全门回归测试台**，42mm 命中判定采用「提前瞄准点 + 0.35 s 飞行延迟 + 落地真实位移距离」，小陀螺减伤改为**独立物理底盘角速度 `spin_omega_rad_s`（有限加减速惯性）驱动**，严禁读取决策开关或 `chassis_mode` 枚举硬编码减伤；安全不变量改为独立地面真值预言机校验，不复用被测 `compute_action_mask()`。真实对抗强度与导航通过性以 M3-A 真实 STEP 地图、`diesel_simulation`（Gazebo）与实车场地验收为准。
   - `diesel_battle_sim_cli` 输出中文场景战报（标注构建模式、`n` 与 `seed`），支持 `--compare <n>` 同种子消融对照与 `--dump-trace <场景> <路径.jsonl>` 一键导出黑匣子日志。
4. **轻量 Python 黑匣子中文复盘脚本（`scripts/analyze_trace.py`）**：
   - 仅使用 Python 标准库（零 ROS 与第三方依赖），解析 JSONL 黑匣子文件并输出全中文复盘报告（时长/周期、技能与 4 通道意图分布、关键战术事件时间轴、传感器分通道最大延迟及**缺失/负值字段显式报错**、分离展示「安全门拦截/降级统计」与「失败恢复退避统计」），并附纯 Python `pytest` 单测。

> **M2.5 轻仿真 `Release` 实测数据（2026-12-08 修订）**：早期 `n=40` 小样本及旧版无惯性 + `SpinVariable *= 0.50` 结论已撤除。
> 在引入有限底盘角加速度（`+12 / -16 rad/s^2`、`8.0 rad/s` 上限）、真实敌车占位 `CostQuery` 与独立安全预言机后，
> 于 Ubuntu 24.04（`~/diesel_build/diesel_m3a`，`-DCMAKE_BUILD_TYPE=Release`，`seed=202700`）实测：
> - `diesel_battle_sim_cli 20`（6 场景 × 20 局，全场景**独立安全预言机违规=0**）：
>   `StandardMatch` 胜率 `100.00%` / 控区差 `+483.10` / 控区 `251.45 s` / 单帧 `0.51 μs`（`P99=0.96 μs`）；
>   `Heavy42mmPressure` 胜率 `35.00%` / 控区差 `-71.60` / 控区 `83.45 s` / 单帧 `0.47 μs`；
>   `TunnelBlocked` 胜率 `100.00%` / 控区 `234.60 s`；`EndgameSprint` 胜率 `100.00%` / 控区 `14.80 s`；
>   `FaultInjection` 胜率 `100.00%` / 控区 `237.70 s`；`RespawnWeaknessCycle` 胜率 `100.00%` / 控区 `226.15 s`。
> - `diesel_battle_sim_cli --compare 4000`（`n=4000`，`seed=202700`，`Release(NDEBUG)`，全组**独立安全预言机违规=0**）：
>   - 完整 M2.5（动态躲弹+节能滞回）：胜率 `27.65%` | 控制度差 `-70.84` | 控区 `79.06 s` | 阵亡 `1.20` | 单帧 `0.45 μs`（`P99=3.39 μs`）
>   - 对照 A（关闭动态躲弹，改静态轮换）：胜率 `26.77%` | 控制度差 `-74.32` | 控区 `77.95 s` | 阵亡 `1.20` | 单帧 `0.45 μs`（`P99=3.50 μs`）
>   - 对照 B（关闭缓冲能量滞回）：胜率 `28.68%` | 控制度差 `-71.54` | 控区 `78.71 s` | 阵亡 `1.15` | 单帧 `0.45 μs`（`P99=3.29 μs`）
> - 数据解读：在真实角加速度惯性与物理旋转判中下，动态评分在控制度差与控区时长上小幅优于静态轮换（`-70.84 / 79.06 s` vs `-74.32 / 77.95 s`）；`25 J → 32 J` 滞回与关闭滞回接近（控区略高 `79.06 s` vs `78.71 s`、但退避旋转期拉长使胜率略低 `27.65%` vs `28.68%`）。该轻仿真仅作核心状态机回归参考，真实对抗表现以 M3-A STEP 地图与后续 Gazebo / 实车联调为准。

## M2：中央区动态防守评分、2027 轻量对局仿真、黑匣子与战术包（2026-12-06 冻结，2026-12-07 审阅修订）

在 M1 基线基础上，M2 在本仓内不阻塞上游跨仓进度，聚焦实战策略质量与可复现验证闭环：

1. **中央区动态候选点评分器（`DefendPointScorer`）**：
   - 纯 C++17 核心模块，通过零外部依赖的抽象代价查询接口 `CostQuery` 与地图解耦；`MapCellCost` **默认 fail-closed**
     （`valid=false, normalized_cost=1.0, lethal=true`），当 `diesel` 导航后端未加载地图或 `mock` 后端启用动态评分时
     不会将未知/失效格误当作自由格，启动即告警并自动回落至静态 `central_defend_points`；
   - 启用 `diesel` 导航后端时由 `DieselNavigationBackend` 直接桥接与 `NavEngine` 同源的膨胀代价图 `query_map_`；
   - 在中央控制区可驻守半径内综合静态配置点与极坐标环形采样候选点，按障碍硬过滤、42mm 切向规避、居中余量、交战距离与稳定滞回实时打分；
   - 接入 `SkillExecutor::SelectCentralDefendGoal`（由 `ExecutionContext::last_defend_shift_ms` 独立计时，到达与换点时刷新并在切技能时清零 `defend_force_shift`，防止高频抖动）。
2. **2027 RMUL 3V3 轻量 2D 对局仿真与标准化场景回放（`diesel_battle_sim`）**：
   - 无物理引擎、纯 C++17 区域/2D 运动学随机博弈，固定种子 100% 可复现；
   - 输出与实车/M1 同源的 `WorldSnapshot`，直接驱动真实 **`StateEstimator` → `run_decision` → `DefendPointScorer`**
     （传入含敌车占位与边界障碍的 `CostQuery`），用于核心决策状态机、看门狗与独立安全门不变量回归；**不包含** `FailureRecovery`、
     `SkillExecutor` 行为树与真实 `NavEngine` 栅格路径规划（完整闭环由 M3-A 的 `diesel_real_map_integration_test` 覆盖）。
   - 建模 2027 RMUL 3V3 核心机制（300 s 赛时、600 初始控制度、1 Hz `0x0101`、400 HP、750 发弹、60 J 缓冲、260/360 热量与隧道 1.5× 冷却、复活 80 HP 虚弱 30 s 无敌、1 号重装 42mm、隧道堵路压入 `ally_tunnel_corridor` 验证与故障注入），提供红蓝对称性验证与命令行入口 `diesel_battle_sim_cli`。
3. **结构化决策黑匣子日志与离线回放（`DecisionTraceLogger`）**：
   - 单线程 JSONL 格式记录每周期源/单调时间戳、分通道年龄、候选技能、mask、4 通道正交意图、安全门原因、恢复层计数与执行器阶段；单测真实落盘读取 JSONL 解析还原 `WorldSnapshot` 并重放 `run_decision()` 验证逐帧一致。
4. **多套赛场战术包 YAML（`config/profiles/`）与 ROS 2 新增参数接口**：
   - 提供 `balanced.yaml`（默认稳健控圈）、`aggressive.yaml`（积极短距前压）与 `no_tunnel.yaml`（开启 `opening_enabled: true`、配齐 STEP 校准 `opening_route` 并置 `tunnel_bypass_default: true`，实测隧道擦顶时一键绕外路）；`launch/decision.launch.py` 支持 `profile` 参数。
   - **`diesel_decision_node` 关键 ROS 2 参数（均在节点启动时校验并在 `decision_node.cpp` / `config/decision.yaml` 附中文注释）**：
     - `tick_period_ms`（`int`，默认 `50` ms，即 20 Hz，须 `> 0`）：决策主循环与状态发布周期，按整车需要可调；
     - `buffer_energy_eco_exit_j`（`int`，默认 `32`，须 `>= buffer_energy_eco_j`）：底盘缓冲能量节能滞回退出阈值（单位 J）；
     - `tunnel_bypass_default`（`bool`，默认 `false`）：置 `true` 时开局直接绕外路并同步关闭 `DieselNavigationBackend` 隧道强制通行区；
     - `dynamic_defend_scoring_enabled`（`bool`，默认 `true`）：是否启用中央区动态防守评分器；配 `backend:=mock` 启动时打印告警并安全回落至静态候选点；
     - `trace_log_path`（`string`，默认 `""`）：结构化 JSONL 黑匣子输出路径，留空关闭；非空时启动即校验文件可写性，失败则抛出 `std::invalid_argument`。

> **M2 验证口径说明（2026-12-07 修订）**：此前在 M2 中记录的 `2.01–2.22 μs / ~35 ms` 来自未传 `-DCMAKE_BUILD_TYPE=Release`
> 的 VMware Ubuntu 调试构建（非 Release 构建），且旧版安全不变量复用了被测 `compute_action_mask()`。现已改为独立地面真值预言机
> 并在 `diesel_battle_sim_cli` 输出中显式打印构建模式、`n` 与 `seed`，后续耗时与对抗统计统一以 Ubuntu `-DCMAKE_BUILD_TYPE=Release`
> 实测结果为准。

## M1：2027 RMUL 3V3 哨兵决策重构基线（2026-12-06 冻结）

本节结合《比赛规则手册 V1.0.0（20261015）》与《通信协议 V1.0.0（20261029）》，
冻结 M1 阶段在 `diesel_decision` 内部落地的决策架构、状态契约与安全边界（破坏性演进原型接口，
正式跨仓契约待 `diesel_interfaces` 冻结后适配）：

1. **真实裁判协议口径与分级看门狗**：
   - 对齐 3V3 常规串口实际可用命令码与原生频率：`0x0001`（1 Hz，比赛阶段与 300 s 剩余时间）、
     `0x0003`（3 Hz，己方血量、总伤害差与双方控制度，开局各 600）、`0x0101`（1 Hz，`event_data_2`
     bit 16–27 三控制区 2-bit 激活与 2-bit 控制状态，**不下发 0–5 进度**）、`0x0201`（10 Hz，`robot_id`
     红7/蓝107、血量与三路 24V 供电状态）、`0x0202`（10 Hz，60 J 缓冲能量与 17mm 热量）、
     `0x0204`（3 Hz，增益）、`0x0206`（事件，受击 `armor_id` 与扣血类型）、`0x0208`（10 Hz，750 允许发弹量）、
     `0x0209`（3 Hz，补给区 bit 0、中央区 bit 13、隧道增益卡）。
   - 分级新鲜度超时：1 Hz 通道默认 `2200 ms`，3 Hz 通道默认 `1000 ms`，10 Hz 通道默认 `400 ms`，
     定位与视觉目标通道默认 `250 ms`（禁止把 1 Hz 裁判包绑死在 250 ms 全局看门狗上）；开局完成后若仅 `0x0101`
     1 Hz 中央区观测超时而 10 Hz 主状态正常，按 `{DefendCentral, CentralZoneUnobserved, SpinVariable}` 降级防守
     （封锁 `RecaptureCentral`/`ShortPursue` 而不整车停机，损坏字段如 `progress > 5` 或未来时间戳仍 fail-closed `Hold`）。
2. **红蓝方自动对称镜像**：
   - 依据 `robot_id`（`7`=红方、`107`=蓝方），围绕 2027 3V3 场地（12 m × 8 m）中心 `(6.0, 4.0)` 自动执行
     180° 中心对称坐标变换；配置 YAML 与核心策略统一以红方标准坐标系表达。
3. **三个派生状态估计器**：
   - **复活虚弱推导机（§3.3.2.2）**：`HP == 0` 判 `Dead`；`HP` 由 `0` 跃变至 `> 0` 且发射机构断电
     （`shooter_output == false`）锁存 `Weak` 并开启 30 s 无敌计时；检测到己方补给区 RFID（`0x0209 bit 0`）
     且发射机构恢复解锁（或零弹量时补给卡确认）后解除 `Weak`。
   - **中央区 0–5 进度估计器（§3.3.4.1）**：根据 `0x0101` 激活状态按每秒 ±1 / 同激活暂停 / 均未激活非中立 -1
     积分估计，并以控制状态硬校准（己控=5、敌控=5、中立≤4）。
   - **受击压力与高威胁检测（`0x0206`）**：计算近 2 s 掉血速率（DPS）、识别单次 ≥150 血的 42mm 重装命中、
     记录最近受击装甲板方向。
4. **统一 L5-a/b/c 与 6 态技能闭环（消除 `hysteresis.cpp` 分裂）**：
   - 保留 `decide(world, mask)` 统一签名，新增统一有状态入口 `decide(world, state, mask, config)`；
     所有技能统一经 `compute_action_mask` → `decide` → `enforce_safety`，不再在滞回层绕开策略层。
   - 6 态核心技能（外加 `Hold` 与兼容原型 `Patrol`）：
     - `RecoverWeakness`：`Weak` 时安全门唯一放行，顶 30 s 无敌全速回己方补给区刷卡解虚弱，并**回满血（100%）再出山**；
     - `OpeningCapture`：开局经隧道占领中央区，**支持按自身位姿断点续行**，隧道连续受阻自动降级绕外路；
     - `RetreatAndHeal`：默认 `≤30%` 进入撤退、**回满（`100%`）出山**（防范 42mm 200 伤单发秒杀）；
       由剩余时间（30 s 连续残局窗口 × 控度差 `0..120` 连续调制）与连续受击威胁（`dps_norm` + 重击权重）平滑调制效用，避免阶跃震荡；
     - `DefendCentral`：己方控区期间驻守，偏离中央区半径自动拉回，并按 YAML 候选点周期轮换（受击立即换点）躲避 42mm；
     - `RecaptureCentral`：中央区失控直扑抢点，由 `0x0209 bit 13` 与 `0x0101` 联合确认控区；
     - `ShortPursue`：有条件短距前压（默认离中央区中心 ≤ `2.5 m`、硬围栏禁入对方补给禁区、己方控区安全、
       `hp_ratio > 0.50`、`ammo > 50`、单次前压 ≤ `5000 ms`）。
5. **4 通道正交意图 `Decision`**：
   - `skill` + `reason`（导航/任务意图）
   - `chassis_mode`：`Stop / AlignStraight（穿 820 mm 窄隧道强制禁陀螺） / FastMove / SpinVariable / EcoSave（缓冲能量 < 25 J 防断电 5 s）`，
     向电控/RoboLink 提出在 `CONTROL_SNAPSHOT` 保留位原地扩展底盘模式字段，由 MCU 闭环生成随机变速陀螺
   - `aim_policy`：`Scan360 / PreferZoneIntruder / PreferHeavy42mm / PreferNearest / TurnToHurtArmor`
   - `fire_policy`：`HoldFire（停机/虚弱/无已确认敌目标/热量 > 220 软红线 fail-closed 停火） / Conserve（弹量 ≤ 200 严格节流点射） / BurstFull（1.5× 冷却增益、抢点或弹量充裕压制 1 号重装）`，
     仅作为火控节流建议，不单独构成发射授权
6. **自愈恢复（`FailureRecovery v2`）与单一 `ReactiveFallback` 主行为树**：
   - 失败恢复改为**滑动时间窗计数 + 指数退避冷却 + 穿洞受阻切绕外路 + 成功/复活/新局重置**，杜绝整局永久 `Hold` 变砖。
   - 行为树收束为单一 `behavior_trees/sentry_main.xml`（`ReactiveFallback` 主树 + Blackboard 端口 + 子技能树），支持 Groot2 调试，保留异步取消屏障。
7. **模型演进边界**：
   - 不采用 421M 文本决策模型（`Jev / Laya`）；M1–M2 以动态效用规则 + 区域候选点评分为主力，
     M3 在离线轻量 2D 仿真压测后再评估是否以同源 `ActionMask` 接入轻量 Masked PPO/MLP（Ryzen 7840HS < 0.1 ms）。

> **M1 当前构建与验证命令（`diesel_decision` 命名迁移后）**：
> - 包名：`diesel_decision` · 头文件：`include/diesel/decision/*.hpp` · 命名空间：`diesel::decision`
> - 节点：`diesel_decision_node` · 模拟发布器：`diesel_mock_world`
> - CMake 开关：`DIESEL_BUILD_SKILLS`（`AUTO`/`ON`/`OFF`，默认 `AUTO`） · `DIESEL_BUILD_ROS`（`AUTO`/`ON`/`OFF`，默认 `AUTO`；`colcon` / ROS 2 + BT4 环境零参数自动启用，缺 BT4 时显式告警降级核心 + 轻仿真） · `-DDIESEL_NAV_SOURCE_DIR=<diesel_navigation 路径>`
> - 冒烟脚本：`test/smoke_ros_runtime.py`、`test/smoke_diesel_ros_runtime.py`
>
> ```bash
> source /opt/ros/humble/setup.bash
> # 零参数 AUTO（适用 diesel_ws / colcon 标准构建）：
> colcon --log-base ~/diesel_build/ws_auto/log build \
>   --base-paths <diesel_decision 路径> \
>   --build-base ~/diesel_build/ws_auto/build \
>   --install-base ~/diesel_build/ws_auto/install \
>   --cmake-args -DCMAKE_BUILD_TYPE=Release
> # 显式接入 diesel_navigation 实图与适配闭环：
> colcon --log-base ~/diesel_build/diesel_m1/log build \
>   --base-paths <diesel_decision 路径> \
>   --build-base ~/diesel_build/diesel_m1/build \
>   --install-base ~/diesel_build/diesel_m1/install \
>   --cmake-args -DCMAKE_BUILD_TYPE=Release -DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation 路径>
> ctest --test-dir ~/diesel_build/diesel_m1/build/diesel_decision --output-on-failure
> source ~/diesel_build/diesel_m1/install/setup.bash
> python3 <diesel_decision 路径>/test/smoke_ros_runtime.py
> python3 <diesel_decision 路径>/test/smoke_diesel_ros_runtime.py
> ```
>
> **M1 验证状态（2026-12-06）**：完成 `diesel_decision` 仓内重命名与 CI 对齐后，已在 Ubuntu ROS 2 Jazzy
> 全新目录 `~/diesel_build/diesel_m1` 通过 `colcon build`、`ctest` 9/9 及 `smoke_ros_runtime.py` /
> `smoke_diesel_ros_runtime.py` 两项隔离域冒烟（用户确认），并在本机通过 `clang-format` / `ruff` / `black` 格式检查。
> 真实裁判串口、电控 RoboLink、定位 TF 与实车标定点位仍待跨仓联调验收。

## 当前参赛范围与规则基线（2026-11-01）

用户确认本项目面向 RMUL 2027 **3V3 对抗赛哨兵**。本轮核对用户提供的
《比赛规则手册 V1.0.0（20261015）》与同版《机器人制作规范手册》，
以下页码均为手册印刷页码，不宣称为后续最新版本。

- 比赛规则 §3.1.3、表 3-5（20–21 页）：哨兵全自动运行，不允许多机通信；
  初始允许发弹量 750，局内不可增加。因此删除原型“低弹药回去补弹”的
  Resupply 意图、行为树和完成条件；低弹量不能触发补弹导航。
  允许发弹量与物理存弹量不能长期混用同一个 ammo 字段。
- §3.3.2（34–35 页）：死亡、复活、虚弱应分别建模；复活后虚弱期间发射机构
  锁定、无法激活控制区，检测己方补给区交互卡后解除虚弱。不能只凭血量判断。
- §3.3.4、§3.3.7（36–38 页）：三个控制区、双方各区占领进度与控制度是
  任务目标；比赛胜负优先按控制度判定，不能沿用 2026 单中心点假设。
- §3.3.1、§6.2.2（29–34、58–59 页）：还需落实发射锁定与热量状态、禁区
  和非冲撞追击约束；仅有目标地图坐标不能直接认为该位置可安全导航。
- 本仓后文 X5 机间协同属于通用规划，在本赛制不得启用；同一机器人内部
  视觉、导航、决策和 MCU 的有线模块通信不应与机器人之间的多机通信混淆。
- 制作规范表 2-8（30–31 页）说明裁判系统定位模块 RMUL 不适用；地图定位
  来源仍需本队定位/导航模块提供，不能假设有官方定位数据可直接使用。

当前已移除补弹原型，其他赛季适配仍未完成；通过测试不代表赛规适配完成。
下一阶段先补比赛/存活/虚弱状态、赛季权限与任务区域，再接真实上下游。
上述业务字段在官方通信协议中的可获取性、频率和时间戳仍须另行逐项核对。

### 已确认的开局任务

2026-11-01 用户明确：哨兵比赛开局经过隧道，前往主控制区占领。
“洞”指场地隧道；用户于 2026-11-16 确认“主控制区”就是中央控制区，
占领后优先留守防守。具体地图点位与停靠姿态待实测。
该路线是本队策略要求，不是赛规要求所有机器人必须执行的固定路线。
任务可分为等待比赛开始、前往隧道入口、穿越隧道、前往占领点、等待占领确认。
路线需要表达入口/出口与通行走廊约束，只发最终占领点不能保证规划器经过隧道。
导航到达不能代替交互卡激活及占领反馈；定位/导航异常、急停、死亡或虚弱需优先处理。
穿越过程是否允许普通目标触发追击、受阻时等候还是改道，尚未确定；
占领后优先留守防守已由用户确认。
P6 已实现可选的开局任务原型；下文说明其开关、边界和验证范围。

2026-11-16 用户补充本队哨兵的实际任务与通行能力：哨兵不上台；除中央控制区外，
另外两个控制区有台阶，因此哨兵不承担前往那两个控制区占领的任务。
本队哨兵的主要目标是占领并维持中央控制区控制，同时对敌方输出伤害。
中央区防守与对敌输出可以并行设计，不能把输出伤害自动理解为离区追击；
具体何时允许离区、哪些射击状态可用，需结合自瞄、裁判状态和安全约束确定。
当前决策器只输出导航与战术意图，不直接授权发射。

### 2027 哨兵任务边界（2026-11-16）

本节为后续技能实现的需求基线；现有 XML 仍是原型，不能把建议任务当作已实现。
依据比赛规则 V1.0.0 §3.3.2（35 页）、§3.3.4（36–37 页）与 §3.3.5.2
（37 页），中央控制区存在占领进度和对抗激活，复活虚弱期间不能激活控制区，
检测己方补给区交互卡后解除虚弱。隧道两处增益点的卡检测还涉及 3 秒窗口，
现有入口/出口/占领点三段导航不能证明经过卡位或拿到增益。

确定的任务顺序：比赛未开始或急停时保持；正常开局经己方隧道前往中央控制区；
收到己方中央控制区占领反馈后留守防守；低血量撤退可中断普通任务；阵亡停止，
复活虚弱时需前往己方补给区解除虚弱，确认解除后再参与控制区任务。
`Pursue` 只能在不破坏中央控制区任务的条件下成为短时机动，不直接授权开火；
对敌输出应优先考虑留守中央区时与自瞄/火控链路协作。

### 留守时的对敌输出接口边界（待跨仓确认）

中央区任务负责底盘位置与区域控制；对敌输出应与它并行，不能要求哨兵为了
每次发现目标都离开控制区。决策器可向自瞄提出“启用目标搜索/跟踪”和目标偏好
等高层意图，并接收带源时间戳的目标身份、敌我确认、锁定/丢失与模块健康状态。
这些输入需分别做有效性和时效检查，不能因世界快照持续更新而刷新旧目标。

是否允许实际发射由火控安全链综合裁判发射许可、热量/冷却、弹量、虚弱/阵亡、
急停、敌我确认和硬件状态决定。决策意图、导航 `Pursue` 和自瞄锁定均不能单独
视为发射授权。具体消息字段、目标 ID、频率、QoS、超时和接口 owner 需与
`diesel_vision_backend`、`diesel_platform` 和接口仓负责人确定后再实现 ROS 适配。
本节目前只是需求与接口边界，P10 代码尚未实现自瞄控制或发射链路。
2026-11-18 用户 Ubuntu 截图确认自瞄后端 CTest 13/13 通过；截图未显示平台核心
CTest 的结果。当前 `WorldSnapshotData` 仅提供单目标世界系位置/速度、装甲板号、
跟踪状态、置信度和单调时间戳，没有明确的敌我确认，也没有可直接用于本仓
`map` 导航目标的坐标变换契约。因此不能直接把它映射为 `enemy_confirmed=true`
或 `target_goal`。联合构建测试通过不代表 ROS 数据链路、自瞄发射或实车联调完成。

P10 原型已增加独立的中央区观测：己方/对方占领进度、己方控制状态、
双方激活状态、整体有效性和独立时间戳。中央区防守技能的完成条件
不是“导航到达”，而是持续控制或策略性退出；失去控制后直接回中央区重新占领，
不复用只执行一次的开局穿隧道流程。虚弱解除任务需要己方补给区卡检测
与状态解除反馈，不能用血量上升推断完成。若上述反馈缺失或过期，按安全门
保持或降级，不推断“已占领”或“已解除虚弱”。

待团队确认的策略参数包括：防守停靠点、允许短时追击的条件与最大离区距离、
中央区失控后的回占路线、低血量撤退点及重新入场路线。这些参数不得直接用
当前演示坐标或分数上车。

### P10：中央区留守与失控回占原型

启用 `opening_enabled` 并确认本局开局占领后，有状态策略只在中央区观测
`central_zone_valid` 且独立时间戳新鲜、双方进度在 0～5 内时行动：
己方控制中央区则选择 `DefendCentral`，失控则选择 `RecaptureCentral`。
防守与回占均以 `opening_route` 的第三个位姿为目标；前者到达后持续运行，
后者到达后仍等待己方控制反馈，超时交由有限失败恢复处理。
占领反馈缺失、时间戳过期或进度非法时输出 Hold，低血量撤退、急停、
阵亡和虚弱仍优先。通用追击不会抢占中央区任务。

`main_zone_captured` 是开局占领确认输入；只有它与新鲜的己方中央区控制反馈
同时成立，才锁存“本局曾完成开局占领”。中央区观测随后负责
“现在是否仍受己方控制”，两者不能互相代替。ROS 原型消息增加中央区字段，
观测源时间由节点换算到内部单调时钟；消息使用者需要重新编译。
该原型尚未连接真实裁判数据，控制区进度与控制状态的正式映射仍待核对。
回占目标点目前沿用开局占领点，真实回占路线和防守停靠姿态仍需地图验证。
2026-11-16 用户 Ubuntu 截图显示 p10 的 CTest 8/8 通过，原型 ROS 运行测试
返回 OK，导航适配器隔离域冒烟测试返回速度输出与急停归零 PASS。
截图没有覆盖完整 `colcon build` 日志；这些结果仍不包含真实裁判反馈、
自瞄输出、场地路径或底盘联调。

### 当前补弹逻辑清理（2026-11-14）

哨兵弹丸在准备阶段预装，比赛阶段的允许发弹量不能增加。当前技能集合为
`Hold / Patrol / Pursue / Retreat / OpeningCapture`。低弹量或零弹量不会产生
补弹意图；零弹量仍禁止追击，普通导航任务可继续执行。回血和复活虚弱解除
仍是有效的补给区用途，但需要另外定义任务和反馈，本次不将其等同补弹。
`PrototypeWorld` 与内部类型已移除补弹可用/完成字段，接口消费者须同步重编译。
以下 P0–P6 小节是各版本的历史设计记录，其中 Resupply 描述不代表当前行为。

## P0 离线演示版（2026-10-28）

本目录是在可写工作区制作的第一版草稿。它有一个不依赖 ROS 运行时的 C++17
决策核心，包含 L5-b 动作屏蔽、L5-a 规则效用打分、L5-c 基础安全复核和独立测试。
当前只输出 `Hold / Patrol / Pursue / Resupply / Retreat` 这些**意图**，不发导航、
云台、底盘或开火命令。赛季规则参数、ROS 2 消息、裁判系统和下位机接口尚未接入。

代码入口是 `run_decision(world, now_ms, config)`；其中 `now_ms` 与
`world.timestamp_ms` 必须来自同一个单调时钟，单位毫秒。
`decide(world, mask)` 保留 README 指定的战术层统一签名。
这一版的 `WorldSnapshot` 等类型只是本仓内部原型；跨仓类型确定后，应由
`diesel_interfaces` 的正式类型或边界适配器接入，不能让两份结构长期并存。

离线构建和测试（需安装 C++17 编译器、CMake）：

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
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
新增独立连续场景测试（`diesel_hysteresis_test`，原滞回演示已合并入测试与对局基准），验证边界、断流、急停、导航故障
及多机器人状态隔离。代码注释使用中文。

有状态调用示例（状态在循环外创建）：

```cpp
DecisionState state;
// 每次收到新状态时复用 state；重建它会丢失撤退历史。
Decision result = run_decision(world, now_ms, state);
```

决策原因版本已在用户 Ubuntu 上通过 CTest 1/1 和九场景演示。
滞回版本先通过 ARM GCC 的 C++17 语法检查；2026-10-31 又在 Windows 原生
完成构建与运行验证，核心和滞回测试 2/2 通过，连续血量演示符合预期。
Ubuntu 的滞回运行验证仍待用户确认。
重新构建后 CTest 应包含对应测试程序；历史 P1 滞回演示入口已统一收敛至 `diesel_hysteresis_test`。

已验证的 P0 基线：用户在 Ubuntu 上完成编译，CTest 1/1 通过，五个 demo 场景正常。
历史源码与早期构建目录已统一迁入 `diesel_decision` 仓库与 `~/diesel_build/` 隔离目录体系；
首次迁入新路径需执行 `cmake --fresh` 重新配置，避免复用绑定旧源码路径的缓存。
版本通过 Git 分支和提交管理，构建目录不保存源码历史。

## 快速开始

### P7：导航 dev 核心适配器（模拟 ROS 闭环已验证）

`DieselNavigationBackend` 将 `diesel_navigation` 的 `NavEngine` 映射到本仓
`NavigationBackend`：接收地图与 `map` 坐标位姿、启动目标、逐周期读取到达或失败、
取消时立即清零速度。ROS 运行层可选 `backend:=diesel`，订阅 `map` 与 `odom`，
并发布 `cmd_vel`。默认仍为 `mock`，不会自行启用真实底盘输出。
启用前须提供导航库的 `shared.yaml`、车种 YAML、隧道区域表；缺任一文件即拒绝启动。
位姿须在 `map` 坐标系，超过 250 ms 未更新即停止并上报导航失败。
目前只消费静态占据图，不接动态障碍；裁判数据仍走 `PrototypeWorld`。
`cmd_vel` 的实际坐标系、速度限幅与底盘接线必须在实车联调前核对。

Ubuntu 使用独立目录编译，并把本地导航 `dev` 源码路径传入：

```bash
source /opt/ros/humble/setup.bash
colcon --log-base ~/diesel_build/p8/log build --base-paths <diesel_decision 路径> --build-base ~/diesel_build/p8/build --install-base ~/diesel_build/p8/install --cmake-args -DDIESEL_BUILD_ROS=ON -DDIESEL_NAV_SOURCE_DIR=<diesel_navigation 路径>
ctest --test-dir ~/diesel_build/p8/build/diesel_decision --output-on-failure
```

预期包含 `diesel_nav_backend_test`（原命名已统一）。启用 ROS 后端需另行将
`nav_params_file`、`nav_robot_file`、`nav_regions_file` 设为导航库对应文件的绝对路径。
2026-11-14 用户截图确认 Ubuntu Jazzy p8 构建成功、CTest 7/7 通过，包含
`diesel_nav_backend_test`。ROS 话题端到端与真实底盘仍未验证。

下一步先在 Ubuntu 重新执行上面的 p8 `colcon build`（适配器现静态链接进安装节点），
再在新终端运行隔离域冒烟测试：

```bash
source /opt/ros/humble/setup.bash
source ~/diesel_build/p8/install/setup.bash
python3 <diesel_decision 路径>/test/smoke_diesel_ros_runtime.py
```

脚本在本机独立 ROS 域发布自由地图、位姿与原型比赛状态，验证有速度输出且急停后
速度归零；不会接入真实机器人。2026-11-14 用户 Ubuntu 截图确认输出 PASS。
这证明决策原型经导航适配器产生速度并响应急停；尚未验证到达反馈、目标切换、
真实地图隧道轨迹、定位坐标与底盘执行。

### P6：隧道开局与主控制区占领原型

启用 `opening_enabled` 后，`Running + Alive` 的有效快照优先选择
`OpeningCapture`。低血量撤退、安全急停、导航不可用、阵亡与虚弱仍可中断它；
普通追击和补给不能抢占开局任务。导航依次前往 `opening_route` 的三个地图位姿：
隧道入口、隧道出口、主控制区占领点。到达占领点后持续等待独立的
`main_zone_captured` 己方占领反馈及新鲜的中央区己方控制反馈；仅到达不能判定占领成功。两项反馈成立后，本局开局任务
置为完成；P10 会根据当前中央区观测转入防守或回占。新一局进入非 Running 阶段时清除此标志。
被中断后重新从入口开始。导航失败或占领反馈超时交由现有 FailureRecovery
按冷却与预算重试，耗尽则 Hold。未配置真实点位前 `opening_enabled` 默认关闭。

`config/decision.yaml` 中需将 `opening_route` 填为
`[入口x, 入口y, 入口yaw, 出口x, 出口y, 出口yaw, 占领x, 占领y, 占领yaw]`，
坐标为 `goal_frame` 坐标系下的米和弧度；三个位姿必须由地图标定确认。
仅依次经过入口和出口**不能保证规划路径始终位于隧道走廊内**，还需要导航库提供
走廊约束或验证实际路径。`main_zone_captured` 当前来自本仓原型 ROS 消息；正式
裁判系统字段映射、时效校验和真实导航后端仍待联调。该原型不会向实车发送命令。

Ubuntu 已用全新 `~/diesel_build/p7` 目录验证 P6 源码；与旧安装环境混用时，
先只 source ROS 基础环境，再使用全新构建目录：

```bash
source /opt/ros/humble/setup.bash
colcon --log-base ~/diesel_build/p7/log build --base-paths <diesel_decision 路径> --build-base ~/diesel_build/p7/build --install-base ~/diesel_build/p7/install --cmake-args -DDIESEL_BUILD_ROS=ON
ctest --test-dir ~/diesel_build/p7/build/diesel_decision --output-on-failure
source ~/diesel_build/p7/install/setup.bash
python3 <diesel_decision 路径>/test/smoke_ros_runtime.py
```

2026-11-07 用户截图确认 CTest 六组全部通过；P7 安装环境的 ROS 冒烟测试尚未执行。
离线开局测试覆盖路点顺序、
占领反馈等待、超时和低血量中断；真实隧道轨迹与占领反馈需接入上下游后验证。

### P5：比赛与机器人生命周期安全门

`WorldSnapshot` 新增内部原型 `MatchPhase` 与 `RobotLifeState`。两者默认 Unknown；
只有明确收到 `Running + Alive` 的新鲜有效状态，Patrol/Pursue/Resupply/Retreat
才可能进入 mask。准备阶段、比赛结束、阵亡、复活虚弱以及未知枚举值统一输出 Hold，
并给出 `MatchNotRunning / RobotDead / RobotWeak / LifecycleUnknown` 诊断原因。
L5-c 会独立复核这些状态，因此伪造允许某技能的 mask 也不能绕过生命周期约束。

阵亡、虚弱或离开 Running 阶段会清除上一生命阶段的撤退与补给锁定；无效、过期、
急停和未知生命周期不会用不可信数据更新连续决策状态。当前虚弱状态只安全保持，
尚未实现“前往己方补给区交互卡解除虚弱”的独立技能；在点位、区域反馈与正式字段
未确认前，不把通用 Retreat 或 Resupply 冒充为该任务。

ROS `PrototypeWorld` 同步加入数值常量和两个字段；未知数值按 Unknown 处理。
当前约定的正式数据路径是“裁判系统模块直接接入上位机 → 上位机解析/校验 → ROS
业务消息或边界适配器 → 决策快照”，不是由决策器解析裁判底层帧。原型消息仍不是
`diesel_interfaces` 的正式契约，更新后必须重新构建并 source 安装环境。

本机 ARM GCC 已对核心、生命周期测试与 demo 完成 C++17 严格语法检查；
2026-11-07 用户截图确认 Ubuntu p5 五组 CTest 全通过，ROS 冒烟测试返回 OK。

### P4：有限失败恢复与对接准备

运行层按“战术选择 → FailureRecovery 过滤 → 技能执行 → 执行反馈”闭环运行。
单台机器人持有独立恢复对象，整棵技能树失败才消耗一轮预算；重复 Failed 不重复计数。
默认首次失败后最多额外执行两轮，每轮冷却 2000 ms，均为演示配置。
每轮导航节点内部仍最多尝试三次，不能把两层重试误认为总共两次导航请求。
恢复层先派发 Hold，必须收到执行器的 Hold/Idle，再经过冷却才允许重试；
取消超时不视为旧任务已经停止，不得重发新目标或持续扣减预算。
预算按技能在本会话累计，成功、急停或切换意图不清零；耗尽后该技能持续 Hold，
新会话重建恢复对象才重置，当前 ROS 原型通过重启节点开始新会话，无在线清除服务。
撤退/补给锁定不被清除，因此失败不会使低血量机器人自动转去追击。
其他技能仍可由战术层正常选择；本轮不实现自动跳点、换路线或备用补给点。

参数为 failure_max_retries（非负）与 failure_cooldown_ms（正毫秒）。
状态消息保留 skill/reason 原始战术选择；effective_skill 是执行器复核后的实际请求，
新增 dispatch_reason 表示恢复层结果，skill_failures 表示当前战术技能的会话失败次数。
RecoveryCooldown 表示等待停止确认或冷却，RecoveryExhausted 表示预算耗尽。
安全检查仍在执行器每周期运行，恢复层不放宽急停、数据新鲜度与目标条件。
ROS 原型消息有追加字段，更新后须重建并 source 新安装环境，所有使用者同步更新。
对接讨论清单见 [integration.md](integration.md)，其中待确认项不是正式跨仓契约。

Windows 原生五组 CTest 已全部通过，含实际技能树拒绝后的恢复和取消确认延迟场景。
2026-11-01 用户在 Ubuntu 的 p4 构建目录执行 CTest 五组全部通过（0.11 s），
ROS 冒烟测试返回 OK（1.400 s，对话截图确认）。冒烟测试验证原型通信与正常/异常
状态切换，故障重试与取消延迟由离线测试覆盖；尚未验证真实导航或电控。
建议使用 ~/diesel_build/p4 的独立 build/install/log，构建参数沿用下面 P3 命令，
将路径中的 p3 改为 p4；CTest 预期五组，重新 source p4/install/setup.bash 后运行冒烟测试。

### P3 五技能与 ROS 运行层（原型）

本轮扩展现有五种技能，不新增开火能力。Hold 等待旧导航终止后保持；Patrol 循环巡逻；
Retreat 前往配置撤退点并等待血量恢复；Resupply 前往补给点并等待明确补给完成信号
及弹药恢复；Pursue 导航到已确认敌人的新鲜地图位置，不等于自动瞄准或开火。
追击目标移动超过配置距离时取消旧目标，确认后再规划；目标失效或过期立即停止追击。
除巡逻外，技能成功后保持完成态，不对同一意图重复发目标；失败仍需切换意图后重试。
补给与恢复等待均有超时。进入/退出血量阈值及所有点位均为演示配置。

ROS 开关（现已更名为 `DIESEL_BUILD_ROS=ON`）自动启用技能层。ROS 节点使用 MockNavigation，
仅验证 ROS 数据闭环，不连接电控、Nav2 或真实机器人。正式 `diesel_interfaces` 契约未齐备，
本仓局部定义 `PrototypeWorld` 和 `PrototypeDecision` 消息，只用于原型，不宣称正式跨仓 API。
状态输入 `/decision/prototype_world`，输出 `/decision/prototype_status`；输入带源时间戳，
节点同时检查 ROS 源时间年龄与本机单调时钟接收年龄，陈旧/未来/非法消息不能刷新有效状态。
追击位置有独立时间戳；急停消息即使过期也会使节点保持，后续须收到有效解除消息。
使用单线程 executor 与单调壁钟定时器，不混用 ROS 时间与核心毫秒时间。
参数在启动时加载，变更后重启；不承诺运行时热更新。

新增参数 YAML、launch、模拟状态发布器、ROS 冒烟测试和五技能离线测试。
2026-11-01 用户在 Ubuntu ROS Jazzy 完成 ROS 版构建安装，四组离线 CTest
全部通过，ros_runtime_test.py 返回 OK（对话截图验证）。这验证了原型话题链路，
不代表真实导航、电控或完整比赛策略已经验收。

有状态入口还会保持补给意图，直到收到补给完成且弹药充足的有效状态；
急停/断流保留该记忆，低血量撤退优先，补给不可用时解除补给保持。
P3 相比原型新增了追击位置与独立时间戳、补给完成反馈；它们仍是内部类型。

Ubuntu 首次构建运行（构建、安装、日志均放本地 p3 目录，不使用 symlink-install）：

```bash
source /opt/ros/humble/setup.bash
colcon --log-base ~/diesel_build/p3/log build --base-paths <diesel_decision 路径> --build-base ~/diesel_build/p3/build --install-base ~/diesel_build/p3/install --cmake-args -DDIESEL_BUILD_ROS=ON
source ~/diesel_build/p3/install/setup.bash
ctest --test-dir ~/diesel_build/p3/build/diesel_decision --output-on-failure
ros2 launch diesel_decision decision.launch.py mock_inputs:=true
```

另一个终端 source 相同 ROS 与 install 环境，再运行：

```bash
ros2 topic echo /decision/prototype_status
```

单独验证真实 ROS 通信（不要同时运行上述 demo 节点；测试会自启节点）：

```bash
python3 <diesel_decision 路径>/test/smoke_ros_runtime.py
```

预期离线 CTest 有四个测试程序；ROS 冒烟测试独立运行，检查启动缺数据、五种意图、
急停、源数据过期和发布断流，不把它算作已通过的离线测试。
参数位于 config/decision.yaml；话题可通过 ROS remap 修改。后端只接受 mock 参数值，
真实 Nav2、MCU/RoboLink 以及正式消息接入仍未实现，不应把本原型用于驱动实车。

### P2 离线技能执行原型（历史里程碑，当前功能以 P3 为准）

本轮增加可选的 BehaviorTree.CPP 4 技能层（现为 `DIESEL_BUILD_SKILLS`；当前仓默认 `AUTO`，显式 `OFF` 保留纯 C++17 决策核心独立构建）。依赖由环境安装，不自动下载。
实现 `Patrol`：检查导航、选择配置巡逻点、导航、到达后推进下一点。
XML 使用有限次数重试；导航超时必须先取消并等待终态，才允许重试。
巡逻命令持续存在时不会重复发送运行中的目标；一轮成功后再前往下一点。
失败会锁存，必须切换到 Hold 或其他意图后再请求 Patrol 才重新启动。

技能调度器每周期复用基础安全门检查输入意图；急停、断流和导航失效触发停止。
切换意图时先 halt 行为树并请求异步取消，确认旧目标结束前禁止新目标。
取消等待超时后报告失败，仍不允许启动新目标；后端最终确认停止后才能释放占用。
本轮只实现 Patrol，Retreat/Pursue/Resupply 在旧目标停止后报告 Unsupported。
因此它仍不具备完整比赛执行能力；Hold 表示不启动新目标，取消未确认时不能声称已停止。
`NavigationBackend` 是单机器人独占的非阻塞接口，适配器须只返回当前目标的状态，
未来 Nav2 适配时须使用 goal handle/UUID 隔离迟到反馈。所有调用由同一线程执行。
本轮使用 `MockNavigation` 注入成功、失败、拒绝、永不完成和取消延迟，不连接硬件。
导航点显式包含 frame_id、米制 x/y 和弧度 yaw；演示点不代表赛场坐标。
巡逻点、导航超时和取消超时由构造参数配置；使用传入单调时钟，不在 tick 内休眠。
XML 文件路径由命令行或调用者传入；部署时安装在 `share/diesel_decision/behavior_trees`（现主行为树收敛为 `sentry_main.xml`）。

在已安装 BehaviorTree.CPP 4 的 Ubuntu ROS 环境中：

```bash
source /opt/ros/humble/setup.bash
cmake -S <diesel_decision 路径> -B ~/diesel_build/p2 -DDIESEL_BUILD_SKILLS=ON
cmake --build ~/diesel_build/p2 -j2
ctest --test-dir ~/diesel_build/p2 --output-on-failure
~/diesel_build/p2/diesel_patrol_demo <diesel_decision 路径>/behavior_trees/sentry_main.xml
```

若配置报告找不到 behaviortree_cpp，可安装 `sudo apt install ros-humble-behaviortree-cpp`
后重新 source ROS 环境。启用技能层时预期注册三个 CTest 测试程序。
已知安装差异：ROS/ament 通常导出 `behaviortree_cpp::behaviortree_cpp`，
独立安装导出 `BT::behaviortree_cpp`；构建配置自动探测实际存在的目标并打印选择结果。
若包已找到但目标缺失，不应通过反复安装依赖处理，应核对包的导出目标。
新增 skills.yml 在 PR 或手动触发时验证完整技能构建，尚未在远端执行。

2026-10-31 本机验证：Windows 便携 Zig 0.13.0（Clang 18）配合
BehaviorTree.CPP 4.6.2 完成技能版本构建，CTest 三个程序全部通过。
临时第三方依赖的静态安装导出包含 minitrace 修正，仅用于 Windows 本机验证，
没有纳入本仓或修改行为树运行代码；Ubuntu 使用 ROS 已发布的依赖包。
巡逻 demo 可编译，但 Windows 应用控制策略阻止其启动；未绕过该限制。
技能执行已由测试运行覆盖，Ubuntu demo 及 ROS Jazzy 构建仍待实际确认。

RL 后续只替换战术意图选择器；执行器继续消费相同 Decision，不引入训练依赖。
撤退滞回当前由有状态决策入口管理；RL 接入前还需把锁定状态纳入观测与同源 mask，
本轮没有宣称完成训练与部署一致性。执行器与战术入口应使用同一套 DecisionConfig。

> 下列运行方式属于未来的完整装配；P0 可先按上面的离线测试流程验证。

```bash
# 1. 拉取（仓齐备后改为从元仓 diesel_ws 一键拉取）
git clone git@github.com:ZQU-Foray/diesel_decision.git
cd diesel_decision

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
| **第三方** | BehaviorTree.CPP · ROS 2 Humble（`rclcpp`、`std_msgs`、`geometry_msgs`、`nav_msgs`、`visualization_msgs`） · （红队 RL，仿真侧）PyTorch / Gymnasium |

## 开源许可证与第三方依赖说明

本仓全部自研源码、行为树、配置、脚本与文档采用 **Apache-2.0** 许可证发布，完整正文见根目录 [LICENSE](LICENSE)。本仓不包含未声明来源的第三方闭源或复制代码，外部直接依赖如下：

| 依赖组件 | 许可协议 | 用途 |
|---|---|---|
| BehaviorTree.CPP 4（`ros-humble-behaviortree-cpp`） | MIT | L5-b 单主树 `sentry_main.xml` 技能调度与 Groot2 调试 |
| ROS 2 Humble 核心及标准消息包（`rclcpp`、`ament_cmake`、`rosidl`、`std_msgs`、`geometry_msgs`、`nav_msgs`、`visualization_msgs`） | Apache-2.0 | 节点运行层、消息生成与 RViz2 四要素可视化 |
| ZQU-Foray 组织自研依赖（`diesel_navigation`、`diesel_localization`、`diesel_interfaces` 等） | Apache-2.0 | 可选进程内导航核心与 L3 定位健康/动态障碍接口 |
| Python 标准库（`scripts/analyze_trace.py`） | PSF License | 离线黑匣子 JSONL 中文复盘（零外部 PyPI 依赖） |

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



轻量对局仿真（**无物理引擎**的区域级随机博弈）起步期放本仓，成熟后拆出 `diesel_battle_sim`。

硬性要求：输出的 `WorldSnapshot` schema 与实车**完全一致**；单局耗时 << 1 s；同种子可复现。

## 上下游

| 方向 | 对象 |
|---|---|
| **上游**（本仓依赖谁） | `diesel_interfaces` · `diesel_platform` · `diesel_localization` · `diesel_navigation` · `diesel_vision_frontend` · `diesel_vision_backend` |
| **下游**（谁依赖本仓） | `diesel_robots` · `diesel_ws` |

## 参考

- [算法结构](https://github.com/ZQU-Foray/foray_docs/blob/main/algorithm_structure.md)
- [仓库结构](https://github.com/ZQU-Foray/foray_docs/blob/main/repository_structure.md)
- [组织贡献指南](https://github.com/ZQU-Foray/.github/blob/main/CONTRIBUTING.md)

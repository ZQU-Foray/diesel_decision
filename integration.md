# 决策对接清单（讨论稿）

当前外部导航、自瞄尚未完成。本清单用于和模块负责人确认需求，不冻结话题、消息
或平台协议，不表示对应仓已承诺实现。正式定义应收敛到 `diesel_interfaces`，以该仓已生成消息及规范文件为准。

## 当前 dev 基线核实（2026-12-02）

本机已按 `dev` 重新克隆当前依赖仓。接口 `752f8a4`、platform `467e9d1`、定位 `7f4d81a`、导航 `66c2e5a`、视觉后端 `b97bed6`、仿真 `33f692b`、workspace `71042b6`。旧名定位/导航/视觉/platform/接口 checkout 已移除，决策仓保留。该基线是源码审阅与接口评审基线；`diesel_ws/.repos` 当前 platform pin 仍是 `58e617f`，在维护者评审更新前，不能视为已锁定整机版本。

## 跨仓接口矩阵（工作稿，未冻结）

| 数据流 | 当前源码事实 | 决策器需要的契约 | 验收/未决项 |
|---|---|---|---|
| 比赛与裁判状态 → 决策 | `diesel_interfaces` 决策字段待冻结，裁判消息待迁入；`diesel_platform` 通信仍有候选稿 | 比赛阶段、存活/虚弱、HP、允许发弹量、急停、热量/发射许可及字段级有效性/时间戳 | 逐字段核对官方协议可用性与来源；未知/过期值需明确表示 |
| 定位 → 决策/导航 | `diesel_localization` Humble colcon；消费 PointCloud2 与地图 manifest，发布定位健康/状态及 TF | 定位有效性、健康等级、map→odom/base TF、时间戳和地图身份 | bag 重放先验证状态机与 TF；仿真按 A2 验收精度，定义 LOST/DEGRADED 时行为 |
| 决策 → 导航 | `diesel_navigation` 核心可独立 CMake；ROS adapter 可选，当前列 map+odom+goal_pose→cmd_vel | 有句柄的目标接受/拒绝、运行、到达、失败原因、取消终态和速度归零反馈 | 新旧目标隔离、取消确认、断连恢复；ROS 上游定位 TF 尚未接好 |
| 视觉前端 → 后端 → 决策 | `diesel_vision_backend` 消费 Observation，产出跟踪/融合 WorldSnapshot；不做检测/PnP/IFF，也无决策 ROS 节点 | 带源时间戳、目标ID、敌我确认来源、可见/丢失、置信度、坐标系和目标健康 | 敌我识别及坐标变换由上游补；目标过期不能被接收时间刷新 |
| 仿真 → 全链 | `diesel_simulation` 配套 Humble/Gazebo Fortress，独立工作区；A2 定位、A3 导航穿隧道、A6 启动闭环 | 可重放 /clock、真值、传感器与节点健康，测试端到端导航/定位 | `diesel_ws` README 给独立 launch 与 accept.py ready；当前 `.repos` 未 pin 仿真和定位/导航仓 |
| 本地模型 → 决策 | `diesel_decision/dev` 当前初始化、暂无源码 | 有限枚举高层意图、截止时间、模型版本、输出校验和规则回退 | 先完成规则回放基线及目标硬件资源测试，模型仅影子运行起步 |

跨仓统一约定沿用 `diesel_interfaces` 规范：单位和坐标遵循 REP-103/105；消息有 stamp/frame_id；估计值含置信度；字段记录语义、单位、坐标系、范围和缺省表示。接口仓当前仍在初始化，矩阵是讨论稿，须由各 owner 评审冻结。

## 源码级差异与适配验收

- 定位的 `LocalizationState.msg` 已提供 `pose_valid`、`confidence`、`age_sec`、`state`、`source` 和 `reason`。只有 `pose_valid=true` 才能消费 pose；INITIALIZING/LOST 的 pose 仅用于诊断。`header.stamp` 是发布时刻，数据新鲜度还需结合 `age_sec`。定位还发布 `map→odom` TF 与 `localization/map_meta`，地图元信息含版本、原点、分辨率、尺寸及 PCD/grid 哈希。
- 导航 ROS adapter 当前只订阅 `map`、`odom`、`goal_pose` 并发布 `cmd_vel`，没有任务 UUID、到达/失败 action 结果、取消终态或导航健康话题，且明确暂不接 TF。决策器现有 `NavigationBackend` 的异步目标反馈契约不能直接接这个 adapter。需要在 adapter 增加 action/状态契约或由装配桥接层提供等价反馈，且消费 `pose_valid` 与定位 TF。
- `diesel_interfaces/protocol/vision.yaml` 的 `WorldSnapshot.stamp` 是协议 `time`，规范为绝对时间；视觉后端内部 `WorldSnapshotData.stamp_s` 明确是单调秒。边界转换必须知道两者时钟域并保留采样源时间，不能直接把 double 当 ROS 时间。
- 视觉协议 `TrackedTarget` 有 `id`、`target_class`、位置/速度、置信度、丢帧数和状态；当前后端内部 `SnapshotTrack` 仅含 armor_id、位置/速度、置信度、state，缺 `id` 和 `target_class`。目前 `build_world_snapshot` 注释描述单目标且至多一条轨迹。因此在声称可直接序列化为正式 `WorldSnapshot` 前，需明确 ID/类别生成和多目标扩展方案。
- 当前 vision 协议与 backend 均不提供明确敌我识别。`armor_id` 仅表示装甲板编号，不能映射为敌我。相机检测输入也可能是未解算占位值，需用有效标志/规范值避免把 xyz=0、yaw=0 解释为真实观测。
- 可运行验证方面，导航核心仓提供无 ROS CMake/CTest；定位仓和仿真仓要求 ROS 2 Humble/Gazebo Fortress；视觉 backend 依赖 ament、Eigen 和 platform core。当前 Windows 环境未发现 C++ 编译器或 ROS，因此本轮完成源码审计，尚不能声称这些构建/测试通过。

接口适配验收按数据流逐项执行：发布端 rosbag 录制与回放、接收端字段/时钟/TF 断言、失效与过期故障注入、导航取消与旧目标迟到反馈测试、视觉敌我未知及目标失效测试。每项通过后再纳入 workspace 集成测试。

## 导航：需要目标执行和反馈

- 决策发送地图目标：frame_id、x/y（米）、yaw（弧度）。当前只支持配置地图坐标系。
- 导航返回目标接受/拒绝、执行中、到达、失败，以及可辨识的失败原因。
- 取消必须有终态反馈；“已发取消请求”不能视为“已停止”。
- 真实适配器必须用目标句柄/UUID 隔离旧目标的迟到反馈，并处理服务不可用和重连。
- 定位无效、地图不可用、导航未就绪时必须提供不可用状态，不能一直填 true。
- 待确认：Nav2 action 名称、定位有效性来源、取消失败处置、重连与点位可达性策略。
- 接入位置：实现 NavigationBackend，替换运行层 MockNavigation，保留非阻塞单线程契约。

## 视觉/态势：需要可解释的新鲜目标

- 提供目标可见性、明确的敌我确认结果、目标位置、位置坐标系和源时间戳。
- 目标位置必须经定位/坐标变换得到地图位置；不能把相机坐标直接填进 map。
- 丢失目标需明确失效，不能只重复旧坐标并刷新时间戳。
- 待确认：目标 ID、目标切换策略、置信度阈值、有效期，以及由谁生成统一世界状态。
- 当前 PrototypeWorld 是本仓测试输入，不要求视觉直接依赖这个临时消息。

## platform/裁判系统：需要状态来源与 ROS 桥接

- 已确认目标链路：裁判系统模块直接接入上位机，由上位机解析、校验并发布 ROS 业务状态；
  决策器不解析裁判系统底层帧，也不要求先经 MCU 转发。
- 明确实际来源：当前/最大血量、允许发弹量、比赛阶段、存活/阵亡/虚弱、急停、
  连接健康和故障状态；允许发弹量与物理存弹量不得继续共用一个 ammo 语义。
- hp_ratio 由有效最大血量归一化为 [0,1]；弹药为非负整数，未知值不能伪装为有效零。
- 补给区回血与虚弱解除若后续接入，必须有独立反馈；到达补给位置不等于恢复完成。
- 底层协议有实现，不等于上述业务数据或 ROS 发布器都已实现；逐字段核对。
- 待确认：官方协议支持哪些字段、缺失字段由谁补充、上位机解析与 ROS 桥接由哪个仓负责。
- 决策不直接拼接底盘/云台底层帧，由对应执行模块处理硬件命令。

## 自瞄：后续任务协调，不等同于追击导航

- 当前 Pursue 只执行移动，不控制瞄准或开火。
- 已检查 `foray_auto_aim` dev（提交 `b97bed6`，包名 `diesel_vision_backend`）：
  `AimPipelineResult.snapshot` 可提供单目标世界系轨迹、置信度与单调时间戳；
  `NativeControlFeedback` 提供链路/控制健康状态，但不代表电机已执行。
- 当前自瞄仓只有 C++ 后端库，没有决策器可直接订阅的 ROS 状态节点或发射接口。
- 2026-11-18 用户 Ubuntu 截图显示自瞄后端 CTest 13/13 通过；平台核心测试
  不在截图范围内。`WorldSnapshotData` 的 `armor_id` 是装甲板号，不是敌我身份；
  `xyz_world` 也不能在没有坐标系映射约定时直接作为本仓 `map` 导航目标。
- 对接前须由态势/视觉装配层补敌我确认、目标失效和 world→map 的变换定义；
  独立源时间戳必须保留，不能仅用 ROS 接收时刻覆盖。
- 已按 GitHub 当前 `diesel_platform` dev（`58e617f`）复核：其
  `src/diesel_platform_core` 提供 `diesel_platform_core` CMake 包和
  `diesel_platform::link` 导出目标，与自瞄 dev 的依赖名一致。
  先前拿旧本地 `foray_platform` 副本比较得出的名称冲突结论已撤回。
  这仅确认源码契约一致，Ubuntu 联合构建与运行仍待验证。
- 留守中央区与输出伤害可同时发生；导航技能切换不应直接切断或授权自瞄发射。
- 决策拟输出的仅是目标搜索/跟踪使能、目标偏好等高层意图；不输出扳机命令。
- 自瞄拟反馈目标 ID、敌我确认、目标锁定/丢失、模块健康和各自源时间戳。
- 火控侧需独立汇总裁判发射许可、热量/冷却、弹量、虚弱/阵亡、急停、敌我确认和硬件状态。
- 待确认：上述字段的 owner、有效值、单位、频率、QoS、超时与发射权限最终归属。
- 源状态失效或过期时停止依赖该状态的输出意图；不因接入自瞄自动允许开火。

## 共同约定与验证

- ROS 源时间戳和本机 steady 接收时间分别维护，不能跨时钟直接相减。
- 多源状态分别检查新鲜度；整体快照的新时间戳不能掩盖其中某字段已过期。
- 统一坐标系、单位、无效表示、发布频率、QoS、超时和恢复条件。
- 消息确定后在边界适配，替换本仓 Prototype 消息，避免长期维护两套事实来源。
- 集成依次验证：模拟反馈 → 导航可取消闭环 → 真实状态输入 → 故障注入 → 整车场景。
- 本轮恢复仅覆盖有限重试与预算耗尽；绕障恢复、换点、任务阶段与区域策略仍待实现。

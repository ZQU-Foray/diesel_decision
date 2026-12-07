# 哨兵决策系统集成、验收与优化计划

## 目的与范围

本计划把哨兵决策器从现有原型推进到可验证的系统闭环。工作以 ZQU-Foray 算法组各仓库 `dev` 分支为开发基线，具体依赖版本由 workspace 元仓清单锁定。用户确认仓库近期统一改名，后续正式仓名使用 `diesel_*`；历史文档和本机目录可能仍保留 `foray_*` 名称。用户确认的依赖映射为：[`diesel_platform`](https://github.com/ZQU-Foray/diesel_platform/tree/dev) 提供 platform 与通信协议，[`diesel_localization`](https://github.com/ZQU-Foray/diesel_localization/tree/dev) 提供定位，[`diesel_navigation`](https://github.com/ZQU-Foray/diesel_navigation/tree/dev) 提供导航，[`diesel_vision_backend`](https://github.com/ZQU-Foray/diesel_vision_backend/tree/dev) 提供视觉后端，[`diesel_simulation`](https://github.com/ZQU-Foray/diesel_simulation/tree/dev) 提供仿真。接口契约仓、决策仓、装配仓和 workspace 元仓也按当前 `diesel_*` 命名核实，旧 checkout 名不作为仓库身份依据。具体包名、构建入口和接口仍需从对应 `dev` 源码核对。

上述是计划编排依据。进入接口联调前，逐仓从 `dev` 分支核实 README、构建入口、ROS 接口、上游依赖和当前可运行测试，并记录分支提交 SHA；未从源码核实的细节保持待确认。

## 执行规则

每个阶段都维护需求、实现、验证和证据四项记录。阶段验收需包含复现命令、环境/依赖版本、测试结果、日志或 rosbag、已知缺口和负责人。阶段未通过时，缺陷转为可复现用例并回到本阶段，不把后续阶段的成功当作本阶段验收。所有跨仓功能通过 `foray_ws` 的固定版本组合做集成验证。

每次决策至少记录输入快照及各字段源时间、模型/规则版本、候选意图、mask、安全门结果、最终意图、执行器状态与原因。时间戳按源时钟和本机接收单调时钟分别记录。

## 依赖顺序与阶段验收

### 阶段 0：仓库和系统基线

盘点定位、导航、视觉后端、platform、仿真、接口契约、决策、装配和 workspace 元仓的当前 `diesel_*` 仓名及 `dev` 分支。本机发现的旧名 checkout 通过 Git remote URL 和提交关系映射到正式仓。通过 workspace 元仓固定一组可构建提交，建立 Ubuntu/ROS 发行版、编译器、依赖和启动命令记录。

验收：干净工作区可按文档构建；记录每个仓 SHA、构建命令、测试命令和失败项；能启动最小仿真或明确记录仿真未就绪原因。

2026-12-02 本机盘点：`diesel_platform` dev `58e617f`，旧名 `foray_interfaces` dev `5973436`，旧名 `foray_localization` dev `614f655`，旧名 `foray_navigation_dev` dev `66c2e5a`，旧名 `foray_auto_aim` dev `b97bed6` 均在本机且工作区干净。已核实 remote：导航 checkout 指向 `https://github.com/ZQU-Foray/foray_navigation.git`，定位仍指向 `foray_localization.git`，视觉仍指向 `foray_auto_aim.git`，接口仍指向 `foray_interfaces.git`。platform remote 已是 `diesel_platform.git`。用户指出后续仓名统一为 diesel，因此旧名仓的迁移/重命名尚未反映到这些 remote；不要将旧仓快照当作指定 diesel 仓的当前源码。未发现 `diesel_simulation` 或 workspace 元仓本机 checkout。

源码核对摘要：`diesel_platform/README.md` 表明核心库无 ROS 依赖，USB CDC/RoboLink 链路未与 MCU 实机联调，README 中接口契约依赖写为 `diesel_interfaces`。本机旧名 `foray_interfaces/README.md` 则称仓库初始化，决策层接口待冻结、裁判消息待迁入，链路协议存在 lower_link 与 RoboLink 两份候选稿。`foray_localization/README.md` 给出 Humble colcon 构建与 localization.launch.py 入口，定位精度验收计划指向仿真及实车录制包。旧导航仓 README 显示核心可独立 CMake 构建，ROS 接线、定位 TF、视觉动态障碍和装配根尚待完成。旧视觉仓 README 显示它是后端库，尚不负责敌我识别，消费坐标需上游转换到统一坐标系。仿真源码尚未本机核验。

### 阶段 1：需求与接口契约

依据当前 RMUL 2027 哨兵任务基线，冻结任务状态机、优先级、中断和恢复规则。按字段建立接口矩阵，覆盖裁判/平台状态、定位、导航动作及反馈、视觉目标与健康、中央区观测、决策意图和诊断。逐项标注 owner、消息类型、单位、坐标系、时间来源、频率/QoS、无效表示、超时和恢复语义。

验收：跨仓负责人评审接口矩阵；坐标和时钟转换有测试；未知字段保持显式未知；能以接口契约生成输入校验和测试夹具。

### 阶段 2：离线规则基线和回放

整理现有单元测试与场景测试，建立标准化事件序列格式。覆盖开赛/结束、开局穿隧道、占领确认、持续防守、失控回占、血量撤退、阵亡/复活虚弱、急停、导航失败/迟到反馈、视觉丢失/过期、裁判断流和时钟异常。每个场景写出预期意图、原因、执行状态及安全不变量。

验收：干净构建和 CTest/CI 通过；场景回放可重复；输入、输出和测试版本可追溯；建立当前规则策略的基线指标，至少包含中央区控制时长、任务完成率、无效/冲突意图数、恢复成功率和决策耗时。

### 阶段 3：platform 与裁判状态接入

从 platform 的协议实现和上位机发布路径逐字段核对赛制状态。构造正式业务状态适配，区分允许发弹量和物理弹量，保留比赛阶段、存活/虚弱、血量、热量、急停和链路健康的来源及独立新鲜度。决策仓不直接解析底层协议帧。

验收：录制真实或协议回放输入可重放；缺字段、非法值、断流、重连、乱序和过期均触发定义好的降级；PrototypeWorld 与正式接口间有明确迁移结果。

### 阶段 4：定位与导航闭环

先验证地图、定位状态、frame 和 map/odom 变换，再集成 NavigationBackend。逐项验证目标接受/拒绝、执行中、到达、失败原因、取消请求与取消终态、目标句柄隔离、断连和恢复。随后测量隧道路线、中央区防守位、回占路线及撤退点。

验收：仿真中完整开局、占领点导航、防守、失控回占、撤退和恢复可运行；急停及取消确认可观测；旧目标迟到反馈不会改变当前任务；路线满足地图和场地约束。通过后才进入限速实车测试。

### 阶段 5：视觉与态势接入

核实 `foray_vision` 输出和 platform/自瞄依赖，形成目标身份、敌我确认、跟踪/丢失、置信度、健康度及源时间戳契约。验证相机/世界/map 坐标变换和不确定度。先接观察与目标偏好，再评估短时机动是否有必要。

验收：视频或 rosbag 可重放；敌我未知、目标丢失、过期、跳变、坐标不可变换和视觉节点故障都有预期行为；留守中央区时感知/自瞄链路可独立运行，导航追击不隐式授权发射。

### 阶段 6：仿真闭环与规则策略优化

把仿真仓接入固定 workspace，建立对手行为、视野遮挡、定位误差、导航受阻、控制区争夺和裁判/视觉延迟等场景。先比较确定性规则策略和调参方案，再决定是否需要学习或本地推理模型。

验收：固定随机种子可重复；与基线比较上述指标并保存结果；关键故障注入场景不破坏安全不变量；仿真结论由至少一次受控场地测试校验。

### 阶段 7：本地部署决策模型评估

前置条件为阶段 1 的输入/输出契约稳定、阶段 2 有规则基线及回放集、阶段 3/4/5 的输入已能提供有效性和新鲜度，且阶段 6 仿真可重复。先选模型运行方案并在目标工控机实测推理时延、峰值内存、CPU/GPU占用、温升、掉帧和并发影响。模型只输出有限枚举的高层候选意图及结构化诊断，规则 mask 和安全门仍逐次校验，模型无响应时按规则策略运行。

依次进行离线回放对比、影子模式、仿真策略对照、限速受控场地测试。影子模式不改变实际执行意图。记录模型文件哈希、运行时/量化配置、输入摘要、输出、耗时和回退原因。

验收：在目标硬件上满足项目定义的截止时间和资源预算；相对规则基线在预先确定的指标上有可重复收益；超时、崩溃、非法输出、输入过期、资源过载时安全回退；影子期未发现安全门绕过；模型版本可一键禁用并可复现实验。未达到收益门槛则保留规则策略，不进入执行路径。

### 阶段 8：整车验收与比赛闭环

经仿真、架空/限速、空场路线、受控对抗逐级验证，最后进行完整比赛流程演练。每轮结束复盘日志与视频，提取失败片段加入回放集，修复后执行相关测试和全量回归。

验收：场地任务清单逐项通过；控制区任务、安全降级、通信中断、定位/导航/视觉故障、模型关闭和人工急停均有证据；比赛构建固定仓库 SHA、参数和模型哈希；未关闭问题有风险等级及明确回退策略。

## 当前状态和近期执行项

### 阶段 1 字段核验补充（2026-12-02）

从消息与适配器源码确认的接口差异已录入 `integration.md`：定位有 `pose_valid`/confidence/age/state/source，但 nav ROS adapter 仍直吃 odom、未接 TF，也无 action goal lifecycle/cancel terminal feedback；所以现有决策执行器不能直连当前 ROS adapter。视觉协议 WorldSnapshot 用绝对 `time`，后端内部快照时间是 monotonic seconds；视觉结构体缺协议要求的 track id 与 target_class，且没有敌我身份。需要先设计时钟和字段映射，再接 ROS 发布节点。当前环境无 C++ 编译器/ROS2，源码契约评审可以继续，构建验证需在 Humble 环境做。

2026-12-02 按用户指示清理了旧名依赖 checkout（保留决策仓），并将 interfaces、platform、localization、navigation、vision backend、simulation、workspace 的 `dev` 重新克隆到 `D:\ZQU-Foray\diesel_*` 规范目录。七仓 HEAD 与远端 refs 的核对短 SHA 分别为 `752f8a4`、`467e9d1`、`7f4d81a`、`66c2e5a`、`b97bed6`、`33f692b`、`71042b6`，工作区均干净。`integration.md` 已加入跨仓接口矩阵工作稿，待 owner 评审。

### 集成版本提案与接口现状（2026-12-02）

当前可用于提案的 `dev` pins：`diesel_interfaces` `752f8a4`、`diesel_platform` `467e9d1`、`diesel_localization` `7f4d81a`、`diesel_navigation` `66c2e5a`、`diesel_vision_backend` `b97bed6`、`diesel_simulation` `33f692b`、`diesel_decision` `490fde0`。其中 workspace `.repos` 已 pin 的 `diesel_platform` `58e617f` 与远端 dev 不同；应在 workspace PR 中同步 `.repos` 与 `VERSIONS.md`，经维护者评审后采用。`diesel_ws` README 明确仿真是独立工作区，且自研 `.repos` 当前只收入 interfaces/platform/vision frontend/backend。它还没有 localization/navigation/simulation/decision/robots 的锁定项，所以此刻不能宣称已有整机可复现 workspace。

接口/运行入口现状：`diesel_interfaces` README/plan 仍把 `WorldSnapshot`、`ActionMask`、`Decision` 标为待冻结，裁判消息待迁入；视觉 v0.1 草案已有生成消息。`diesel_platform` 是可独立 CMake 构建的 C++ 核心库，候选 USB CDC/RoboLink 链路虽离线测试通过但未与 MCU 实机联调。`diesel_localization` 是 Humble colcon 工作区，入口 `diesel_localization_bringup localization.launch.py`，地图 manifest 必填；定位以 PointCloud2 输入并输出 LocalizationState/TF，精度要在 bag 与仿真验收。`diesel_navigation` 核心是 ROS 无关 CMake 库，ROS adapter 可选且 README 明确尚未接 diesel_localization TF、diesel_vision 动态障碍和 diesel_robots 装配；ROS 层当前列出 map+odom+goal_pose→cmd_vel。`diesel_vision_backend` 是后端库，输入前端 Observation，自己做跟踪/融合/瞄准；不含检测/PnP，不负责敌我识别，不提供视觉 ROS 节点，敌我身份和稳定坐标须由装配/态势层补齐。`diesel_decision` dev 目前 README 标初始化状态、尚无代码。

顺序调整：先完成 workspace owner 可评审的 dev pin 提案和接口 owner 对齐，再做接口矩阵；在 `diesel_interfaces` 冻结决策/裁判字段前，不新增会固化内部原型字段的跨仓 ROS 适配。

### 阶段 0 源码入口复核（2026-12-02）

已 shallow-clone 并审阅 `diesel_interfaces/dev`、`diesel_ws/dev`、`diesel_simulation/dev`。接口仓 README 明确仍处初始化，决策层 `WorldSnapshot / ActionMask / Decision` 待冻结，裁判系统消息待迁入；视觉前后端契约 `protocol/vision.yaml` 有 v0.1.0 草案并由生成器生成消息。platform 协议仍在 lower_link 与 RoboLink 两份候选稿间待收敛，协议周期、超时阈值、frame_id 和 MCU 授时等也未定。

`diesel_ws/.repos` 当前 pin interfaces `752f8a4`、platform `58e617f`、vision_frontend `ac11181`、vision_backend `b97bed6`，以及第三方/上游仿真链依赖；它尚未纳入 localization、navigation、simulation、decision、robots。注意 platform pin `58e617f` 与远端 dev `467e9d1` 不一致，虽然 VERSIONS.md 标注已过 CI，当前 manifest 需按变更纪律经评审更新后才能称为最新 dev 集成基线。workspace README 指明 simulation 是独立工作区，启动 `diesel_simulation_bringup navigation_sim.launch.py headless:=true`，并以 `accept.py ready` 验证整链。

`diesel_simulation` 定义了 Gazebo Fortress + ROS 2 Humble 的场地仿真，目标链含点云、定位与寻路；A2 验收定位 10 秒内 OK、位置误差 <0.30 m、朝向误差 <5°，A3 验收导航穿越隧道并检查轨迹落入隧道区域，A6 要求 300 秒内整链 active。仓内有 `navigation_sim.launch.py`、`accept.py` 和定位/导航零噪声等测试。该仿真明确作为 localization 和 navigation 的整链验收环境，但此 workspace 版本的 `.repos` 尚未将三个 diesel 算法仓锁入。

### 阶段 0 远端基线核验（2026-12-02）

只读查询确认各仓默认分支为 `main`，集成按用户要求固定 `dev`。远端提交如下：`diesel_navigation` dev `66c2e5a25b8998a2f961fa9389a8605ee6a146fa`；`diesel_vision_backend` dev `b97bed6c90e830ed6f4f988389621de976476255`；`diesel_simulation` dev `33f692bcaec74770b67d7b09fb5e13de73a3b67b`；`diesel_localization` dev `7f4d81ac268ef4f6a11e1681a426fe09b32f8a9d`；`diesel_platform` dev `467e9d10b049cc506ade0f146c572fb35c3fb13e`；`diesel_interfaces` dev `752f8a4d420477504ffcdcece9a67d706ebde1ab`；`diesel_ws` dev `71042b6653bb8fa6f18bfc8e290eae26ad9b149a`。历史 `foray_ws` 与 `diesel_ws` 当前 dev/main refs 相同。导航、视觉旧名 checkout 的 HEAD 与新仓 dev 完全一致；定位、platform 旧名 checkout 落后于新仓 dev。`diesel_simulation`、`diesel_interfaces`、`diesel_ws` 尚无本机 checkout，后续按这些 SHA 读取源码与构建。

- 阶段 0：已核对可用本机旧名快照的 README、分支、SHA 和 remote；多个 remote 仍指向 foray 旧仓，未能证明对应当前 diesel 仓。待取得/核对正式 diesel remotes、simulation 与 workspace 清单。
- 阶段 1：本机旧名 `foray_interfaces` 初始化中且 platform 协议有并行候选稿；需先核对当前 `diesel_interfaces` 与 `diesel_platform` 的契约状态，再升级 `integration.md` 为逐字段契约表并评审。
- 阶段 2：本仓已有 C++/ROS 原型测试，需统一场景回放格式与基线指标。
- 阶段 3–5：存在部分原型和独立模块，真实裁判、导航、视觉消息链路仍须联合构建和运行验收。
- 阶段 6：仿真入口与当前集成状态待核对 [`diesel_simulation`](https://github.com/ZQU-Foray/diesel_simulation/tree/dev)，本机未找到 checkout。
- 阶段 7：列为策略优化后选项，不阻塞导航/视觉基础联调；达到前置条件后先影子运行。
- 阶段 8：尚未完成整车场地验收。

第一轮执行顺序：完成阶段 0 源码盘点与 workspace 基线，然后召开/完成阶段 1 接口矩阵确认；并行准备阶段 2 回放场景。每个阶段通过后，在 `plan.md` 更新状态，并在 `decision.md` 记录会影响后续实现的取舍。

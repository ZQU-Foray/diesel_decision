# 目录结构说明

## 目录结构

```
.
├── README.md                本仓定位、接口、上下游
├── AGENTS.md                AI 协作规范
├── plan.md                  开发计划与进度
├── decision.md              关键工程决策日志
├── tree.md                  本文件
├── CODEOWNERS               Review 自动分派
├── .foray-layer             所属层与依赖边界（CI 校验）
├── .gitignore
├── .clang-format           C++ 格式约定（4 空格）
├── CMakeLists.txt          离线 C++ 构建、测试与可选 ament 包导出
├── package.xml             ROS 2/colcon 包元数据（维护者与许可待确认）
├── include/foray_decision/
│   ├── types.hpp           内部原型状态、mask、意图、原因文本与参数
│   └── decision.hpp        三层函数与组合入口声明
├── src/
│   ├── skill_layer.cpp     L5-b：动作前置条件与 mask
│   ├── tactical_layer.cpp  L5-a：规则效用打分与获胜原因
│   ├── safety_gate.cpp     L5-c：基础安全复核
│   ├── decision_engine.cpp 无状态三层调用顺序
│   └── hysteresis.cpp      有状态撤退滞回与异常保护
├── examples/
│   ├── decision_demo.cpp   九个输入场景的意图与原因输出示例
│   └── hysteresis_demo.cpp 连续血量变化的撤退锁定演示
├── test/
│   ├── decision_test.cpp   独立场景测试，含原因一致性与安全门覆盖
│   └── hysteresis_test.cpp 滞回边界、异常中断、配置与状态隔离测试
└── .github/
    └── workflows/
        └── ci.yml           复制自组织 CI 模板
```

> P0 为离线原型，尚无 ROS 2 节点、话题和实车执行适配器。

## 记录约束

MUST NOT 记录以下内容：

- `build/`、`install/`、`log/`、`.git/` 等依赖与产物目录
- 临时文件、缓存文件、日志文件

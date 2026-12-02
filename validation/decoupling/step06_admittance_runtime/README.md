# 第 6 步：提取完整导纳运行模块

- 状态：**完成（纯运行模块 + 两侧适配）**。
- 起始提交：`00cb9b7`（第 5 步提交）。
- 目标：把导纳参数、滤波、运动学变换检查、候选状态、限值解析、命令叠加和
  提交/丢弃集中到宿主无关的 `AdmittanceRuntime`；ROS 侧只保留参数、消息、
  节点、插件和 TF 适配。

## 新增/修改

### 纯 `AdmittanceRuntime`

- `admittance_controller/admittance_runtime.hpp/.cpp`：
  - `AdmittanceRuntimeParameters` 持有核心数值参数、力处理参数、原始限值输入、
    控制周期上下界。
  - `AdmittanceRuntime` 持有 `WrenchProcessor`、正式/候选积分记忆、候选输出、
    工作区、候选命令、候选有效标记、候选周期/参数版本、滤波/积分成功周期和
    最近故障细节。
  - `prepare()` 接收 `AdmittanceRuntimeInput`（当前 q、参考 q/v/a、原始六维力、
    外部世界变换快照）、dt 和注入的 `KinematicsModel`；在同一输入上计算
    当前/参考 FT 及 control/CoG/tip/world 变换。
  - `commit_candidate()` 只接受“有效 + 当前周期 + 当前参数版本”的候选；
    `discard_candidate()` 只清除候选标记。
  - `reset_for_hold()` 清零积分/输出/候选/滤波并保存保持参考，不清参数版本和
    周期编号；`reset()` 负责配置期重新分配。
  - `resolve_admittance_limits()` 在纯层实现数组优先、标量回退、启用开关和
    长度/有限正数校验。
- 阶段顺序与原规则一致：
  周期/参数检查 → 输入尺寸/有限性 → 变换 → 力处理并提交有效滤波 →
  导纳核心 → 修正限值 → 命令叠加 → 命令有限性检查。
  任一阶段失败不推进后续状态。

### ROS facade 与旧插件

- `AdmittanceRule` 只保留：
  - ROS 参数读取与 `AdmittanceRuntimeParameters` 映射；
  - `RosKdlKinematicsModel` 配置期加载；
  - ROS `JointTrajectoryPoint`/`Wrench`/`Duration` 到纯输入、纯候选到消息的转换；
  - 状态消息组装。
- 旧串联导纳插件的调用形状保持不变；`parameters_` 改为私有，旧插件和测试
  统一通过 `parameters()` 快照读取。
- facade 不再持有积分、滤波、候选或限值检查状态；这些只在 `AdmittanceRuntime`
  中保存一份。

### JTAC 纯接口与 ROS 工厂

- `moon_jtac_controller/admittance_input.hpp` 改为纯接口：
  - 删除 `LifecycleNode`、`rclcpp::Duration`、`geometry_msgs::Wrench` 和
    `trajectory_msgs::JointTrajectoryPoint`。
  - 输入改为 `AdmittanceCycleInput`（Eigen q/q_ref/v_ref/a_ref + 原始力），
    输出改为 `AdmittanceCandidateCommand`。
- 新增 `moon_jtac_controller/admittance_input_ros.hpp`：
  - `make_admittance_rule_input()` 的节点、参数声明、插件创建和外部变换订阅
    均在 ROS 工厂/实现中完成。
  - 外部变换仍由 `RealtimeBuffer` 和单调接收时间判定；纯运行层只接收有效快照。

## 必须保持的语义

- `AdmittanceCore` 与 `WrenchProcessor` 源文件未修改；数学公式、积分顺序、
  滤波独立提交和故障分类不变。
- 滤波成功与积分提交独立：力处理成功后核心失败，滤波记忆推进、正式积分不推进。
- 变换失败不处理力、不推进滤波、不调用核心。
- 候选超限整周期拒绝，不裁剪、不做抗积分饱和。
- 最终命令拒绝只丢弃候选；正式积分/输出保持上一次提交值。
- 参数变化只替换数值参数并使旧候选失效，不清正式积分或已提交滤波。
- 旧参数名、YAML 键、状态消息字段和 frame 语义不变。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 8 个程序、133 个用例全部通过 |
| ROS gtest | 451（admittance 257 + moon 194），0 失败 |
| colcon 汇总 | 471 tests，0 errors/failures/skipped |
| `test_admittance_runtime` | 9/9 通过（纯，无 ROS） |
| `test_admittance_runtime_ros` | 1/1 通过（真实 KDL 6 轴） |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步保存基线比较 | 19 类场景、310 条确定性记录逐条一致 |

### `test_admittance_runtime` 覆盖

- 6/7 轴 800 周期对照：独立 `AdmittanceCore`/`WrenchProcessor` 管线、显式变换、
  力输出、候选积分/输出、候选命令和提交状态逐周期一致。
- 变换失败：滤波/积分成功周期与正式状态均不推进。
- 核心失败：滤波成功周期推进，但正式积分和候选不提交。
- 最终命令限值拒绝：候选丢弃，滤波推进，正式积分不变。
- 候选重复提交、丢弃后提交、跨参数版本提交、跨周期提交、reset 后提交均拒绝。
- 限值数组优先、标量回退、启用开关、长度/数值错误整份拒绝。
- `reset_for_hold` 只清运行状态并保存保持参考；实例间状态隔离。

### `test_admittance_runtime_ros` 覆盖

- 使用真实 URDF + KDL 插件，6 轴 200 周期；同一模型、参数和输入下，
  纯运行模块与独立组件管线的变换、力、积分、候选命令和提交结果一致。

### 对照基线说明

- 旧 rule 已是 facade，本身不再是一份独立实现；冻结公式基线仍由
  `test_admittance_equivalence.cpp`（基线 `2a4a5d9`）对照 `AdmittanceCore` /
  `WrenchProcessor`。
- `test_admittance_runtime` 在上述组件之上验证完整运行顺序和状态机；
  `test_admittance_runtime_ros` 验证真实 KDL 模型上的接线。
- 生产库中不存在第二套积分/滤波实现。

## 验收对照

- [x] `AdmittanceCore` / `WrenchProcessor` 源码未改，差分记录见
  `deps/pure_runtime_dependencies.txt`。
- [x] 纯 `AdmittanceRuntime` 持有参数、滤波、正式/候选积分、工作区、候选标记、
  周期/版本和诊断数值。
- [x] 输入/尺寸/有限性、变换结构、`evaluate_candidate`、限值解析、候选提交/
  丢弃均在纯层；`AdmittanceRule` 只做适配。
- [x] `prepare()` 接收纯输入、dt 和外部变换快照，通过注入运动学计算变换。
- [x] 提交只接受当前周期/当前版本有效候选；丢弃不清正式状态。
- [x] `reset_for_hold()` 清理原状态并建立保持参考；配置期重分配与运行期
  零分配重置分离。
- [x] `AdmittanceInput` 为纯接口，不再包含 Node、ROS Duration、Wrench 或轨迹点。
- [x] ROS 参数/插件/外部变换订阅在 `admittance_input_ros.hpp/.cpp` 工厂中。
- [x] 旧插件保留调用形状；直接读取 `parameters_` 改为 `parameters()` getter。
- [x] 原 core/equivalence 测试通过，6/7 轴、重置和实例隔离覆盖保留。
- [x] 真实模型/参数/输入逐周期一致；冻结基线在测试侧，生产无第二套实现。
- [x] 变换失败、核心失败、最终命令拒绝三种状态推进分别验证。
- [x] 限值数组优先级、启用开关、标量回退和原规则层保护验证。
- [x] 候选过期、重复提交、跨版本、reset 后提交均拒绝且不改正式状态。
- [x] 现有导纳/KDL/FT/外部变换集成测试通过。
- [x] 纯 runtime 编译/链接无 ROS/生成参数/pluginlib；facade 无第二份积分/滤波状态。

## 说明

- 外部变换的订阅、超时和 `RealtimeBuffer` 仍属于 ROS 实现；纯运行层只接收
  显式快照，并用 `KinematicsFailure` 拒绝缺失快照。
- `get_all_transforms()` 作为旧公共形状保留为只读兼容入口；生产路径不再通过它
  维护状态。
- 依赖证据见 `deps/pure_runtime_dependencies.txt`：纯 runtime 编译命令只包含
  Eigen 与本仓库 include，测试链接只含纯静态库和 gtest。
- 最终验收在删除 build/install 后重新构建。此前一次增量构建在头文件编辑期间
  复用了旧对象，出现 release 析构崩溃；干净构建未复现，作为构建环境问题记录，
  未修改测试或降低覆盖。

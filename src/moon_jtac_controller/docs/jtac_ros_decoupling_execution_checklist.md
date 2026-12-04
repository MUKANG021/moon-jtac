> 独立仓库适用说明：本仓库只包含两个控制器包，不包含 `moon_moveit_config` 或整机驱动。本文涉及 MoveIt/整机配置包的项目属于外部系统兼容验收，不是本仓库构建前置。日常命令以根目录 README 和 `tools/verify_ros.sh` 为准；下文 D1～D3 保留为原整机验收方案，不能直接当作本仓库命令。

# JTAC 与 ROS 解耦、双包整合分步执行清单

编制日期：2026-12-02。

核对代码：`/home/swh/lanyue/jtac/src`，提交 `910ffb700679a416fccb9a02562ee66f06ca6199`。原编制前工作树干净。本文从原工程迁入独立仓库，并调整源码/验收路径。当前新仓库 Git 根为 `/home/swh/lanyue/jtac`，`src/` 只是包目录；原提交号只用于来源追溯。重构步骤尚未执行。

目标：在尽量保留现有项目结构、控制行为和 ROS 部署接口的前提下，将 `moon_jtac_controller` 与 `admittance_controller` 整合为一个可独立构建的 JTAC 包。无 ROS 程序可使用完整 JTAC 核心，ROS 程序通过封装层使用同一实现。

## 一、确定的实施路线

1. 保留最终包名 `moon_jtac_controller`，保留现有 JTAC 插件类名和部署接口。
2. 先在原目录中拆清数据、控制逻辑与 ROS 依赖，再合并包，最后整理路径。一个提交尽量只做一种变化。
3. 最终保留三个纯库：`jtac_admittance`、`jtac_execution`、`jtac_core`；另建 ROS 目标 `moon_jtac_controller`。
4. 旧串联导纳插件默认迁入统一包作为可选兼容目标 `jtac_legacy_admittance_ros`，ROS 兼容构建默认开启。这样能移除旧包目录，又保留当前串联模式。以后停用旧模式属于单独的功能退役工作。
5. 导纳、停止、命令约束只保留一份实现。兼容插件通过转换层调用它，不保留第二套算法。
6. 第一轮维持固定配置策略、算法公式、判断优先级、停止过程和当前命令接口能力。扩展硬件模式、修正既有缺陷、优化数值算法分别提交。
7. 每步满足验收条件才进入下一步。发现既有缺陷时保存复现及状态，不把“重构前也如此”写成产品正确性证明。

### 最终目录建议

根目录：`/home/swh/lanyue/jtac/src/moon_jtac_controller`。

```text
moon_jtac_controller/
├── CMakeLists.txt
├── package.xml
├── moon_jtac_controller.xml
├── cmake/
│   ├── CoreTargets.cmake
│   ├── RosTargets.cmake
│   ├── TestTargets.cmake
│   └── MoonJtacConfig.cmake.in
├── include/moon_jtac_controller/
│   ├── types/                  # 命令、轨迹请求、时钟、配置、事件
│   ├── core/                   # JtacCore、目标账本、控制快照
│   ├── trajectory/             # 校验、插补、采样、容差
│   ├── admittance/             # 数值核心、力处理、导纳运行封装
│   ├── execution/              # 状态机、停止、制动、命令历史
│   └── ros/                    # 消息转换、参数、运动学与硬件适配
├── src/
│   ├── core/
│   ├── trajectory/
│   ├── admittance/
│   ├── execution/
│   └── ros/
│       └── legacy/             # 可选串联导纳插件
├── test/
│   ├── core/
│   ├── admittance/
│   ├── execution/
│   ├── ros/
│   └── fixtures/
├── examples/
│   ├── standalone_jtac.cpp
│   └── installed_consumer/
├── tools/                      # 依赖检查、回放比较
└── docs/
```

目录整理放到第 13 步。此前尽量保留现有头文件位置；保留纯 C++ 转发头可降低调用方迁移成本。是否改 C++ 命名空间独立决定，不能把全局替换命名空间与控制流程迁移混在一起。

### 目标依赖关系

```text
ROS 插件 ───────────┐
非 ROS 宿主 ────────┼──> jtac_core ──> jtac_admittance
                   │             └─> jtac_execution
旧串联 ROS 插件 ────┴──> 所需的纯导纳/执行模块
```

实际底层依赖：纯数据定义 → 执行基础；导纳运行层可依赖执行层提供的故障类型/限值类型；执行层不得反向依赖导纳运行层。所有箭头保持无环。ROS、pluginlib、TF、生成参数库不得出现在纯库的公共或私有依赖中。

## 二、全程保持的基线

| 编号 | 必须保持的行为 | 对照或证据 |
|---|---|---|
| B01 | 轨迹字段校验、关节重排、首点补段、末速度约束、三次/五次插补和段内极值检查一致 | `test_trajectory_layers.cpp`，验证错误分类及系数/采样值 |
| B02 | 首次采样 tau=0；tau 不超过终点；只有对应轨迹命令写入成功才提交进度 | `trajectory_time_starts_at_zero_and_commits_after_write` 等用例 |
| B03 | 导纳公式、矩阵方向、积分顺序和候选接受规则一致 | 原核心、等价性、真实导纳集成测试 |
| B04 | 力滤波成功可独立提交；后续命令拒绝不回滚本周期有效滤波；积分候选不提交 | 力处理状态与导纳状态逐周期比较 |
| B05 | 命令差分基于最后成功写入的历史，连续关节展开及约束优先级一致 | `test_execution_common.cpp` |
| B06 | 正常写入失败可在同周期尝试停止；停止写入失败按既有故障路径处理 | `write_failure_falls_back_to_stop_in_same_cycle`、`stop_write_failure_reports_unconfirmed_fault` |
| B07 | 取消、保护退出、正常完成经过现有多周期停止与反馈确认；首个任务原因和停止失败原因分开保留 | 停止、取消、末端等待相关用例 |
| B08 | 实际周期 dt、预约启动时间、单调新鲜度时钟用途独立 | 未来启动、过期目标、ROS 时间回退、异常 dt 用例 |
| B09 | 目标 ID/代次/槽位绑定稳定；延迟取消不影响新目标；终态只决定一次；回收不早于 RT 退出 | `GoalLedgerTest`、并发集成用例 |
| B10 | 运动、导纳、停止三个配置版本一致；固定配置模式的拒绝行为保持 | 参数策略、接管复核测试 |
| B11 | RT 路径不新增分配、字符串格式化、ROS 发布、阻塞等待或文件 I/O | 分配与时序测试，源码检查 |
| B12 | 双臂及多实例状态隔离；无共享可变全局状态 | 多实例测试 |
| B13 | 现有 JTAC 插件名、Action、服务、话题、参数名及诊断字段兼容 | 配置包、Action、日志解析测试 |
| B14 | 源码可用、传递依赖可用、独立构建可用三个层面都无 ROS 依赖 | 无 ROS 环境构建、安装消费者、编译/链接依赖检查 |

这里“保持”指有证据的现有行为。README 已记载过硬件 read 失败后旧反馈可能被当作有效反馈的缺陷；第 0 步需重新登记复现是否可用、当前是否仍存在。重构不能把该问题静默消失在测试清单里，也不能因此扩大本次修复范围。新接口必须表达有效性、新鲜度和来源，ROS 适配器不能凭有限值伪造硬件新鲜度。

### 数值与行为比较规则

- 状态枚举、原因、目标身份、事件次序、命令接受/拒绝、周期索引、是否提交：精确一致。
- 同工具链下纯复制模块先按位比较；涉及表示转换的数值按明确的绝对/相对容差逐字段比较。可从 `1e-12 + 1e-10 * abs(reference)` 作为候选起点，须用基线数据确认，不能遇到差异后随意放宽。
- 靠近限值的边界用例必须比较分支判定，不以数值接近掩盖接受/拒绝变化。
- 性能记录 mean、p99、max、超周期数；不因平均值通过而宣称没有超时。分配检查注明覆盖范围。
- 配置会话 ID、构建版本和时间戳等预期变化字段单独列出，不要求字节一致；有效控制参数和关键诊断含义必须一致。
- 历史“151 个 JTAC gtest、239 个 Python 测试”是 README 的既有记录，不是本次重跑结果。第 0 步重新建立数量与状态基线。

## 三、步骤总览

| 步骤 | 主要交付 | 完成门槛 |
|---|---|---|
| 0 | 版本、依赖、行为与测试基线 | 基线可复现，缺陷/缺依赖有清单 |
| 1 | 核心边界、数据所有权与调用契约 | 无循环依赖，写入/提交/回收规则明确 |
| 2 | 纯类型与 ROS 转换层 | 原行为不变，转换语义完整 |
| 3 | 无 ROS 的公共执行库 | 原停止/命令检查测试通过 |
| 4 | 无 ROS 的轨迹层 | 校验、采样、容差回归通过 |
| 5 | 纯配置和运动学接口 | 配置及坐标映射对照通过 |
| 6 | 完整导纳运行模块 | 候选/提交/拒绝和真实运动学对照通过 |
| 7 | 纯目标账本与线程边界 | 身份、送达、槽位回收并发验证通过 |
| 8 | JtacCore 配置、激活与输入管理 | 生命周期、保持基准与实例隔离通过 |
| 9 | 完整控制周期及命令出口 | 逐周期差分和故障注入通过 |
| 10 | ROS 封装收敛 | 现有 ROS 外部协议与集成测试通过 |
| 11 | 独立构建、导出和非 ROS 示例 | 完整核心脱离 ROS 构建运行 |
| 12 | 原子合并两个包并处理兼容插件 | 删除旧包后干净构建及旧模式验证通过 |
| 13 | 整理路径与文档 | 路径改动无行为差异，安装布局正确 |
| 14 | 最终验收、交付与回退资料 | 无 ROS 与 ROS 两条交付链均有证据 |

## 第 0 步：冻结可复现基线

### 修改和执行清单

- [ ] 在 `/home/swh/lanyue/jtac` 仓库创建实施分支，例如 `codex/jtac-core-decoupling`；记录提交、分支、工作树差异及依赖版本。先确认真实 Git 根，不在上层仅含未跟踪目录的仓库误建基线。
- [ ] 给本次基线设置唯一目录，例如 `/home/swh/lanyue/jtac/validation/decoupling/baseline_<实际时间>/`；保存构建命令、日志、测试 XML、配置快照和源代码差异。
- [ ] 列出所有依赖旧包的源码、CMake、package.xml、插件 XML、YAML、launch、脚本、测试和外部消费者。区分“包依赖”“插件字符串”“参数前缀”“历史说明”，不要统一文本替换。
- [ ] 在独立构建/安装/日志目录重跑旧导纳包、JTAC、配置包现有测试；不要复用历史测试结果当本次结果。
- [ ] 在假硬件、独立 ROS 域运行模式启停 E2E 和左右臂 MoveIt E2E。保留对应域和日志位置。
- [ ] 把 README 的已知反馈失效问题、SDK 缺失项和不能执行的测试列入 `known_issues.md`，记录状态，不伪造通过。
- [ ] 增加或整理测试专用录制入口，保存一次周期的输入、返回、输出写入尝试序列和状态快照。该入口不进入生产 RT 日志路径。

### 回放样本至少包含

正常轨迹；位置/速度/加速度字段组合；延迟首点；未来启动；过期启动；非零速度取消；末端等待取消；候选越限；制动不可行；正常写失败→同周期停止成功；停止写失败；反馈不可用；FT 冻结；变换断流；停止确认超时；参数版本失配；延迟取消；结果消费者滞后；双实例交错执行。

每周期记录 `dt`、预约时钟、单调时钟、q/v 与可用性、FT 与序列/新鲜度、外部变换、请求序列、配置版本、轨迹 tau、源选择、每次写入的内容与结果、正式命令历史、导纳提交状态、停止阶段、任务/停止原因。

### 基线与验收

- [ ] 基线测试用例名称、数量、通过/失败/跳过原因可追溯到当前源码。
- [ ] 同一回放重复运行，确定性状态和命令一致；运行时长、会话 ID 等非确定字段独立处理。
- [ ] 每个既有失败都可定位，不通过删除测试或扩大容差将其抹平。
- [ ] 没有生产源码功能修改；测试记录工具如需接入已有私有字段，使用测试 seam，不扩大生产 API 只为测试方便。

**完成产物：** 基线 manifest、测试索引、配置样本、回放输入/输出、已知问题表。基线无法复现时先补依赖或记录阻塞，不能推进到主流程搬迁。

## 第 1 步：冻结核心接口和数据所有权

### 代码如何修改

- [ ] 新增设计文档 `docs/core_contract.md`，先列出下述类型及所有权；接口名称可微调，语义先固定。
- [ ] 设计 `JtacConfiguration`、`TrajectoryRequest`、`PreparedGoal`、`CycleInput`、`CycleClock`、`JointCommandView`、`GoalToken`、`GoalResult`、`ControllerEvent`。
- [ ] `GoalToken` 至少包括目标 ID 和执行代次；槽位可作为实现字段，不能仅用可复用槽位判定身份。
- [ ] `CycleClock` 分开表示 `dt_seconds`、预约启动的时钟域及时间、单调接收时间。所有预约值与当前预约时钟必须属于同一时钟域。
- [ ] 设计 `CommandSink`，由核心在原写入位置调用；返回至少能区分本地接受和失败。定义部分写入/状态未知的失败语义，不自动视为完整接受。
- [ ] 设计运动学纯接口，提供当前/参考 FK、控制/质心 frame 变换和雅可比双向映射；初始化模型在非实时侧。
- [ ] 写明配置/激活/清理、目标预处理/投递、RT update、结果领取/确认四类调用的线程边界。

### 数据所有权约定

| 数据 | 持有方 | 写入时机 |
|---|---|---|
| 有效配置与三类版本 | 核心 | 非实时整份配置；按当前策略切换 |
| 不可变轨迹与目标容差 | 核心/核心目标管理器 | 非实时准备，发布后 RT 只读 |
| 执行、积分、停止和命令历史 | 核心，每实例独立 | 单个 RT 写者 |
| Action GoalHandle | ROS 封装 | 非实时回调与发送线程 |
| 硬件接口句柄、订阅、参数监听器 | ROS 封装 | 配置期绑定、周期适配 |
| 目标终态内容 | 核心 | 决定后只读，等待送达确认 |
| 诊断数值快照 | 核心发布，封装消费 | 既有快照机制交接 |

### 必须保证与验收

- [ ] 核心公共接口不出现 ROS 类型、ROS 生成头、Node、GoalHandle 或 ros2_control 句柄。
- [ ] 所有输入视图都说明有效期；仅在 `update()` 内借用，不保存指向封装临时容器的指针。
- [ ] 核心需要的所有执行决策均归核心：取消、拒绝、容差、停止、故障、恢复。封装不得另建一套状态机。
- [ ] `CommandSink` 明确“接受的是本地命令出口，不代表真实硬件已经运动完成”。同周期可先失败再调用停止/保持出口，不能限定为每周期总共一次调用。
- [ ] 内存上限、队列容量、满时行为、结果确认和销毁条件都有定义。

**完成产物：** 接口契约和依赖图。此步只定义接口，不将 6100 行主实现一次性移入新类。

## 第 2 步：建立纯类型和 ROS 转换层

### 涉及文件

现有 `trajectory_validator.hpp`、`trajectory_tolerances.hpp`、`goal_context.hpp`、`admittance_input.hpp` 以及旧包 `command_history.hpp`。新增纯类型头、`ros_conversions.hpp/.cpp`；暂保留原路径。

### 代码如何修改与整合

- [ ] 定义普通 `JointSample/JointCommand`，包含 q/v/a 及字段可用性。C++17 使用受控的指针+长度视图或已有容器引用，不直接引入 C++20 `std::span`。
- [ ] 将共享关节命令类型放到依赖最底层。双包过渡期可先归旧包的纯执行模块，最终统一迁入新包 `types/`；不能让旧包反向依赖 JTAC 包。
- [ ] 原始轨迹请求保存关节名、字段缺省信息、effort 是否提供、点时间和预约时间。收到不支持字段时保留其存在性以供拒绝，不能转换时悄悄丢弃。
- [ ] ROS duration/stamp 转换先校验 sec/nanosec 合法性和溢出，再转换为整数纳秒；解析前不使用 double 舍入“修正”非法消息。
- [ ] 容差请求保留“缺省、0、-1、正数、非法负数”的区别，由纯容差解析处理既有规则。
- [ ] 在 ROS 回调里转换一次，再调用纯逻辑。周期内转换到预分配缓冲，避免复制字符串和扩容。
- [ ] 数值结果和领域错误码留在纯层；FollowJointTrajectory 错误码映射、ROS 字符串拼装留在 ROS 层。

### 必须保证与验收

- [ ] 转换前后关节顺序、字段长度、缺省标记、纳秒值及未知字段拒绝行为一致。
- [ ] 对边界输入做表驱动转换测试：空数组、非有限值、非法纳秒、负 duration、极大时间、未知/重复关节、容差 0/-1。
- [ ] 对有效请求比较“旧 ROS 直接调用结果”与“转换后纯接口结果”。验证错误字段、点号和关节定位一致，或明确列出仅文案变化。
- [ ] 新类型头可在只有标准库/Eigen 的小程序中直接编译。
- [ ] 暂未迁移的调用点用边界转换兼容，不在纯类型中加 ROS 构造函数或条件编译 ROS 成员。

**回退条件：** 任何转换让原来拒绝的目标变为接受，立即修正转换，不继续迁移轨迹算法。

## 第 3 步：使公共执行模块完全无 ROS

### 代码如何修改

- [ ] 保留 `execution_state_machine.*`、`stop_generator.*`、`brake_feasibility.*` 和 `fault_types.hpp` 的行为，先不改枚举取值和数学实现。
- [ ] 修改 `command_history.hpp/.cpp`，将 `JointTrajectoryPoint` 改为第 2 步纯命令类型/视图；同步修改 `FinalCommandCheckContext::last_commanded`。
- [ ] 保留连续关节原地展开需求：用于计算候选历史的 positions 必须有可写视图；只读最终检查使用只读视图。
- [ ] 保留 `compute_candidate_command_history`、`establish_command_history_baseline`、`invalidate_command_history`、`copy_command_history` 和 `check_final_command` 的计算/优先级。
- [ ] 旧导纳插件和 JTAC 调用点同时接入纯接口；旧 ROS 兼容函数放 ROS 专属头/源中，不能让纯执行头重新包含消息头。
- [ ] 从纯执行 target 移除 `trajectory_msgs`；可单独用普通 CMake 编译该 target。旧包外层 ROS CMake 暂时保留，独立配置入口只进入纯目标定义。

### 整合约束

双包仍存在时保持单向依赖：JTAC → 旧包纯执行库。只编译一份实现，不用在两个包各加同一批 `.cpp` 的方式绕过导出问题。第 12 步统一迁移所有权。

### 基线与验收

- [ ] `test_execution_common.cpp` 改用纯输入，测试行为断言原样保留。
- [ ] `test_execution_state_machine.cpp`、`test_stop_generator.cpp` 和制动可行性用例通过。
- [ ] 相同位置历史、dt、限值，计算出的速度/加速度历史及首个故障细节一致。
- [ ] 增加空/长度不匹配视图及候选拒绝不更新正式历史的测试。
- [ ] 旧导纳和 JTAC 都能构建，现有命令检查、取消停止测试通过。
- [ ] 实际编译依赖不含 ROS；不能仅凭源文件没有 `rclcpp` 字样判定完成。

**完成产物：** 可独立测试的纯执行库；B05、B06、B07 不变。

## 第 4 步：使轨迹校验、采样和容差层无 ROS

### 代码如何修改与整合

- [ ] `TrajectoryValidator::Goal` 改用 `TrajectoryRequest`，修改两个 `validate()` 入口及 `validate_tolerances()`。
- [ ] ROS 时间字段格式校验留转换层；轨迹点非负、严格递增、时长上限、起点/终点及插值极值检查保留在纯轨迹层。
- [ ] `build_tolerance_snapshot()` 接收纯请求，移除 `rclcpp::Duration`；保留四类容差、默认值优先级和来源标记。
- [ ] `PreparedTrajectory`、`trajectory_polynomial.hpp`、`TrajectorySampler` 尽量不动算法，只调整 include/类型传播。
- [ ] `GoalContext` 的原始容差改为纯类型，或者转由 ROS 诊断上下文保存；有效快照保持在核心。
- [ ] 拆开 `test_trajectory_layers.cpp`：纯轨迹/容差/账本测试独立；JTC 插值对照、ROS 结果映射及 ROS 变换缓冲测试继续放 ROS 测试 target。

### 基线与验收

- [ ] 校验通过/失败结果、错误定位、关节重排和段系数与基线一致。
- [ ] 单点保持、首点延迟补段、非零末速度拒绝、段内位置/速度极值、连续关节展开逐项通过。
- [ ] `sample_into` 使用预分配数组，首点、段边界、终点加速度来源保持不变。
- [ ] 0/-1 容差、逐关节/全局默认值、正加速度容差拒绝规则及误差比较对象一致。
- [ ] 纯测试不链接 `joint_trajectory_controller`；ROS 测试中保留现有 JTC 对照，避免失去参考实现。
- [ ] 时间边界测试覆盖转换层到校验层的完整调用路径。

**完成产物：** 无 ROS 的轨迹子模块；B01、B02、B08 保持。

## 第 5 步：拆分配置解析、时钟和运动学适配

### 代码如何修改

- [ ] 将 `Params` 中实际影响控制的值整理为 `JtacConfiguration`，分组包含轨迹限值、容差、周期范围、导纳、停止、FT、新鲜度策略和三类版本。
- [ ] 生成参数库、ROS 参数回调、URDF/YAML 输入解析归封装；解析后的数值/模型信息交核心。核心配置校验独立执行，非 ROS 宿主不得绕过。
- [ ] 保留原参数前缀 `admittance_controller.*` 作为 ROS 外部配置名称，不能因删除同名包就改掉现有 YAML 键。
- [ ] 建立配置字段映射表：原名称、纯字段、默认值、单位、数组长度、启用条件、覆盖优先级、影响版本。
- [ ] 将 `resolve_stop_parameters`、`update_command_limits`、`update_tolerance_defaults` 等拆成“环境读取”和“纯解析/校验”；纯校验只保留一份。
- [ ] 运动学初始化通过宿主适配器完成；纯接口提供固定标识的 FT/control/CoG 等变换及雅可比映射。配置期解析 frame 名称，周期内避免字符串查找。
- [ ] ROS KDL 适配器包住现有插件；非 ROS 宿主另行提供同契约实现。模型和求逆策略记录进配置身份。
- [ ] 外部变换订阅及 `RealtimeBuffer` 暂留 ROS 层，输出纯快照与接收单调时间；核心执行统一的新鲜度判定。

### 必须保持的参数和坐标语义

- `mass_inv[i]=1/mass[i]`；阻尼系数仍由 `2*zeta[i]*sqrt(mass[i]*stiffness[i])` 得到。
- 保留当前质量逐元素作用方式、控制系刚度/阻尼旋转和轴选择只筛外力的语义。
- 工具重量使用原映射 `[0,0,-CoG.force]`；力滤波在 world 系保存记忆；不擅自增加 TCP 力矩平移。
- 相同 FT frame 用于 FK 与雅可比作用点；base/world/control/CoG 的旋转方向一致。
- 预约时钟回退不造成负 dt；输入新鲜度不使用可跳变的 ROS 时间替代单调时间。

### 验收

- [ ] 对现有左右臂配置，输出旧解析值与新纯配置的逐字段差分，所有控制字段一致。
- [ ] 固定配置模式下普通/原子参数请求的拒绝行为一致；诊断设置按原规则处理。
- [ ] 每个配置错误的失败阶段和原因可追溯；配置失败不残留“已配置”的半成品核心。
- [ ] 用相同模型和 q 比较 FK、两个雅可比映射；覆盖 6/7 轴、非单位旋转、近奇异姿态。
- [ ] 时钟回退、重复时间、新鲜度边界、超时后恢复按既有用例验证。

**完成产物：** 参数映射表、纯配置、ROS 配置适配器和纯运动学契约。此阶段维持原代码路径可用，避免一边配置字段重命名一边修改公式。

## 第 6 步：提取完整导纳运行模块

### 涉及文件

旧包 `admittance_core.*`、`wrench_processor.*`、`admittance_rule.hpp`、`admittance_rule_impl.hpp`、`kinematics_adapter.hpp`；JTAC 的 `admittance_input.hpp/.cpp`。

### 代码如何修改与整合

- [ ] 保持 `AdmittanceCore` 和 `WrenchProcessor` 数学实现不变；记录源码校验或逐行算法差分。
- [ ] 新增纯 `AdmittanceRuntime`，持有数值参数、滤波器、previous/next/output/workspace、候选有效标记、候选周期/参数版本及诊断数值。
- [ ] 从 `AdmittanceRule` 提取输入尺寸与有限性校验、变换结构校验、`evaluate_candidate`、修正限值解析及候选提交/丢弃到纯运行层。
- [ ] `prepare()` 接收纯当前状态、原始力、名义参考、dt、外部变换快照；通过注入运动学计算当前/参考 FT 及相关变换。
- [ ] `commit_candidate()` 只接受当前周期、当前版本的有效候选；`discard_candidate()` 清候选标记，不清正式积分或已提交滤波。
- [ ] `reset_for_hold()` 清理与原实现相同的状态并建立参考基准；配置期重分配和运行期零分配重置分别保留。
- [ ] `AdmittanceInput` 改为纯接口或简化成纯运行层适配接口，删除 Node、ROS Duration、Wrench 和轨迹点。
- [ ] `make_admittance_rule_input()` 的 ROS 参数读取、插件创建和变换订阅职责移入 ROS 工厂；核心仅持有纯接口或纯运行对象。
- [ ] 旧串联导纳插件暂用 ROS facade 保留旧调用形状，内部委托纯运行层；将对旧 rule 公共成员的直接读取改为快照/getter，逐项迁移，不重新实现公式。

### 基线

输入检查→变换检查→力处理并提交有效滤波→导纳候选计算→修正限值检查→命令叠加→外层最终命令检查→写入→积分提交，阶段顺序保持。某阶段失败不得推进后续状态。

### 验收

- [ ] 原 `test_admittance_core.cpp` 与 `test_admittance_equivalence.cpp` 通过；保留 6/7 轴多周期对照、重置和实例隔离覆盖。
- [ ] 同一真实模型、参数和输入，旧 rule 与纯 runtime 的力、修正、故障细节、提交结果逐周期一致。对照程序在 ROS 测试侧使用冻结旧实现或独立基线进程，生产库中不并存两套实现。
- [ ] 对每个失败点验证状态：变换失败不推进滤波；有效力后核心失败保留滤波但不提交积分；最终命令拒绝丢弃积分候选。
- [ ] 验证修正限值数组优先级、启用开关和标量回退；不能只保留纯公式却丢失原规则层保护。
- [ ] 候选过期、重复提交、跨版本提交、reset 后提交被明确拒绝且不改写正式状态。
- [ ] 现有真实导纳/KDL/FT/外部变换集成测试保持通过。
- [ ] 纯 runtime 不包含 Node、TF 订阅、pluginlib 或生成参数类型；ROS facade 不拥有第二份积分/滤波状态。

**完成产物：** 完整纯导纳运行模块和两侧适配，B03/B04 可独立验证。之前交付的导纳独立包可作为数值参考，不作为此项目的第二份源码依赖。

## 第 7 步：拆开目标管理、线程交接与结果发送

### 代码如何修改

- [ ] `GoalContext`、`GoalLedger` 使用纯类型，保留 8 槽位容量、目标 ID/代次、轨迹标识、RT 访问登记和送达状态。
- [ ] 将目标准备、占槽、提交待执行、取消匹配、结束、领取结果和确认送达设计成明确入口。保留“准备成功不等于已经开始执行”。
- [ ] ROS `handle_goal/handle_accepted/handle_cancel` 只转换请求、调用核心目标接口并管理 GoalHandle；原来的业务拒绝条件迁入核心，非 ROS 调用不能跳过。
- [ ] 接收阶段使用稳定的接管快照，不直接读取 RT 正在修改的 vectors；保留启动周期的二次复核。
- [ ] 发布待执行目标前先填完不可变轨迹、起点和版本；发布后非实时侧不修改 RT 读取的上下文。
- [ ] 将 `goal_handles_` 保留在 ROS 层，使用 token/槽位绑定；在终态发送完成前持有强引用。
- [ ] 结果领取/确认通过核心接口完成；发送失败保留结果，不提前释放目标或用新目标覆盖。
- [ ] RT/非 RT 请求交接可先沿用 ROS 层既有 `RealtimeBuffer`；纯核心接受已发布的请求快照，并保留序列号去重。若核心需要自有交接设施，单独提交实现并验证覆盖/满载语义。
- [ ] 最终结果的持久保存使用账本，不仅依靠可丢的诊断事件队列；队列溢出策略区分普通采样和必须送达结果。

### 基线与验收

- [ ] 旧目标延迟取消不影响新目标；pending 目标接管前取消不产生轨迹运动。
- [ ] 同时接收目标仍按现有占槽与活动目标规则接受/拒绝，不顺便引入排队或抢占功能。
- [ ] 结果已决定但未发送时不错误占有运动输出权；槽位仍不可覆写。
- [ ] 发送线程与 RT 并发时不会提前释放上下文；等待 RT 访问结束仅发生在允许阻塞的非实时侧。
- [ ] `exactly_one_consumer_can_take_ready_result`、`release_waits_for_realtime_access_to_finish` 等现有用例迁移并通过。
- [ ] 覆盖 RT 接管同时取消、结果发送时开始下一个目标、deactivate 与结果发送交错、队列/槽位满载、重复确认。
- [ ] 如使用 ThreadSanitizer，单独配置并注明工具/ROS 运行时噪声；不把其慢速构建用于 RT 耗时验收。

**完成产物：** 纯目标管理接口及 ROS Action 适配。此处保证进程内终态只决定一次、正确绑定目标；不把 Action 发送调用成功等同于网络端业务恰好处理一次。

## 第 8 步：提取 JtacCore 的配置、激活与输入管理

### 代码如何修改

- [ ] 新增 `jtac_core.hpp/.cpp`；将纯配置、轨迹组件、状态机、目标管理器、导纳运行对象、停止上下文和数值缓冲归核心所有。
- [ ] 从 `MoonJtacController::on_configure/on_activate/on_deactivate/on_cleanup/on_error` 提取核心操作。ROS 生命周期负责调度，核心自己检查当前是否允许该操作。
- [ ] 配置/激活时分配 q/v/a、参考、候选、停止、容差误差、命令历史和反馈快照缓冲；周期内不 resize。
- [ ] `read_joint_positions/read_joint_velocities/read_ft_freshness` 分成封装读取与核心校验。封装返回纯输入及来源标记，核心决定能否执行。
- [ ] 将速度估计、实际速度来源选择、保持基准、接管快照复核迁入核心，保持硬件速度优先/差分回退等当前规则。
- [ ] 输入结构保留 position/velocity 可用性、数值有效性、序列/接收时间与新鲜度是否有证据。无硬件新鲜度证据时标记未知，不能构造虚假序列。
- [ ] 封装只保留接口认领、句柄绑定、ROS 对象、参数监听器和消息缓冲。

### 基线与验收

- [ ] 无 ROS 单元测试可 configure→activate→Hold→deactivate→cleanup。
- [ ] 配置或激活失败不留下半有效实例；重复激活/停用按既有契约处理。
- [ ] 保持命令、首次命令基准、速度不可用时的接管判断与原实现一致。
- [ ] 两个核心实例交错运行，历史、积分、停止、目标和诊断相互隔离。
- [ ] ROS 插件生命周期测试通过；保留接口认领数量与类型检查。
- [ ] 旧缺陷登记与新输入契约分开：本步不能把“接口能表达 stale”写成“ROS 驱动已经提供可靠 stale 信号”。

**完成产物：** 有完整生命周期和输入管理的核心壳；主执行路径尚未切换的部分明确列为待迁移。

## 第 9 步：迁移完整控制周期和命令出口

### 第 9 步基线约束（实施前冻结）

“保持原代码块顺序”按以下约束核对，任何拆分、接口草案和调度改动都不得违反。
带代码锚点的基线记录见
[`validation/decoupling/step09_control_cycle/README.md`](../../../validation/decoupling/step09_control_cycle/README.md)。

| 约束 | 必须保持的行为 |
|---|---|
| 输入顺序 | 周期检查、关节输入、目标交接，以及按需 FT/变换检查的先后关系 |
| 原因优先级 | 取消、参数变化、路径超限、跟随超限等同时出现时，仍选择原来的首要原因 |
| 候选与正式状态 | 生成候选不等于提交；拒绝候选不能推进对应正式状态 |
| 滤波提交 | 滤波成功可以独立保留，后续候选失败不撤销它 |
| 写入与历史 | 只有实际被接受的命令才更新对应历史 |
| 同周期回退 | 正常命令失败后，仍在同周期尝试停止，必要时继续故障保持 |
| 目标终态 | 到达末点、停止曲线结束、反馈确认停止是不同事件 |
| 线程交接 | 请求身份、序号去重、实时访问登记和结果领取凭据保持有效 |

- 一个周期可能依次尝试“正常命令 → 停止命令 → 故障保持命令”三次写入；
  新接口不能简化为“一周期返回一个命令”，也不能预设最多只有两次写入。
- 迁移期间保留 `MoonJtacController::update()` 作为调度入口，逐组委托给核心；
  各组验收通过后，再把剩余调度搬入 `JtacCore::update()`。
- 每迁移一组，生产代码只保留一份实现；旧行为通过冻结提交和回放记录对照。

### 拆分原主文件的方法

每个小提交只迁移一组方法，保持原代码块顺序；先用冻结回放对照，再切换 ROS 插件调用：

| 原方法/逻辑 | 新归属 |
|---|---|
| `sample_reference`、正常/终点候选准备 | 核心轨迹与导纳执行 |
| `check_path_tolerance`、`check_following_protection`、完成条件 | 核心保护与完成判断 |
| `start_controlled_stop`、`prepare_stop_candidate`、`commit_stop_candidate`、`confirm_stop_feedback` | 核心停止执行 |
| `write_checked_command` 的命令历史、制动检查和最终检查 | 核心命令执行 |
| `write_joint_positions` 的接口写入 | ROS `CommandSink` 实现 |
| `finish_goal`、停止失败结果、Hold/Fault 转换 | 核心目标与执行状态 |
| `capture_feedback_snapshot` 的数值采集 | 核心快照 |
| ROS 日志、消息组装及发布 | ROS 非实时侧 |

### 代码如何修改

- [ ] 核心 `update()` 接收 `CycleClock`、`CycleInput` 和纯命令出口；输出为返回状态和已预分配的快照/事件渠道，不按值构造大型动态容器。
- [ ] 保留原周期入口检查、待执行目标处理、取消优先级、参数版本检查、输出来源选择、候选准备、最终检查、写入与提交的相对顺序。
- [ ] `write_checked_command()` 在通过纯检查后调用 `CommandSink::write()`；只有对应写入被接受才更新该次正式命令历史。
- [ ] 保留正常写入失败后的同周期停止尝试，以及停止失败后原有故障处理；测试记录完整尝试序列，不能把 API 简化成“一周期只能返回一个不可反馈的命令”。
- [ ] 保持轨迹、停止和保持来源的不同提交规则。轨迹 tau、导纳候选、停止候选和命令历史按原时点推进，不提前提交后再尝试回滚。
- [ ] 命令已经接受后若提交阶段发现内部错误，按实际输出记录故障，不能宣称命令未发出或只回滚软件历史来伪装成功。
- [ ] 核心决定最终结果与停止确认；ROS update 将纯返回值映射为 controller_interface 的 OK/ERROR。
- [ ] 周期耗时测量和诊断保持可区分：核心耗时、整个 ROS update 耗时不混为同一口径。

### 接口示意

```cpp
// 接口草案，不是已经实现的 API。
class CommandSink {
public:
  virtual ~CommandSink() = default;
  virtual WriteResult write(const JointCommandView&) noexcept = 0;
};

CycleStatus JtacCore::update(
    const CycleClock& clock,
    const CycleInput& input,
    CommandSink& output);
```

命令出口须在调用时同步报告本地接收状态、满足周期预算、不抛异常、不私自修改输入。非 ROS 宿主若实际驱动异步发送，需区分“本地队列接受”和“驱动/设备确认”，并把后者通过独立反馈报告。部分写入或结果未知进入明确失败语义，不能默认为全部写成功。

### 验收

- [ ] 全部基线回放逐周期对比命令尝试、接受结果、tau、正式历史、导纳记忆、停止阶段及终态事件。
- [ ] 命令拒绝不会推进该轨迹候选；同周期停止若成功，其命令历史和停止状态按原流程提交。
- [ ] 检查首次采样为零、终点固定名义参考、到达末点不立即宣布成功、取消等待停止确认。
- [ ] 覆盖正常/停止/故障保持写失败、停止生成失败、提交失败、周期异常和反馈异常。按当前行为对照，不在此步统一重写异常策略。
- [ ] 多周期失败后重新恢复、重新接收目标时，没有残留候选、旧停止原因或旧积分基准。
- [ ] RT 分配计数和运行时间分布对照通过；预热、编译模式、硬件和测试数据与基线一致。
- [ ] ROS 插件仍能驱动既有假硬件，现有取消/停止集成测试通过。

**完成产物：** 无 ROS 的完整 JTAC 控制循环。这是重构风险最高的一步；不同时变更队列算法、停止曲线或错误优先级。

## 第 10 步：收敛 ROS 封装层

### 代码如何修改

- [ ] `MoonJtacController` 主要持有核心、ROS 句柄及适配器，删除已经迁入核心的第二份控制状态。
- [ ] 生命周期回调执行参数读取、模型/接口准备，再调用核心；停用前处理 RT 与非 RT 生命周期顺序，避免 callback 访问已销毁核心。
- [ ] Action 回调只做消息转换、请求分发和 handle 管理；结果错误码由 `result_mapping` 在 ROS 侧映射。
- [ ] `external_transform_buffer` 保留订阅交接职责，输出纯快照；业务超时决定在核心，避免两处使用不同阈值。
- [ ] 参数名分类/ROS 内部参数处理留封装；配置是否可应用、版本是否匹配的领域规则在核心或共享纯策略中。
- [ ] JSON 格式化、配置记录落盘、RCLCPP 日志和 topic 发布放非实时侧。纯数值反馈结构继续由核心提供。
- [ ] 显式保留标准反馈中的名义参考、实际反馈与导纳后命令的区分，缺失字段继续用原协议表达，不把未知速度写成有效零值。
- [ ] 保留 `~/stop_and_exit` 与 `exit_status` 的既有顺序：请求、停止确认、目标结果处理、退出状态发布。

### 外部兼容清单

- [ ] 包名与插件 ID `moon_jtac_controller/MoonJtacController`。
- [ ] 插件 C++ 类型 `moon_jtac_controller::MoonJtacController` 和原动态库路径；能保留则保留，变更须同步 XML 并做加载测试。
- [ ] `FollowJointTrajectory` Action 名称、字段和错误码。
- [ ] FT 接口命名、position 命令认领、外部变换话题及坐标约定。
- [ ] 固定配置参数、嵌套导纳参数前缀和三类版本。
- [ ] `jtac_status`、`parameter_update_status`、`configuration_status`、`exit_status` 的字段/QoS/晚订阅行为。
- [ ] `start_jtac_mode.py`、`stop_jtac_mode.py`、`jtac_client.py`、`joint_run_logger.py` 解析结果不变。

### 验收

- [ ] 运行 JTAC 四个现有测试目标；测试拆分后保留旧用例到新用例的映射。
- [ ] 运行配置包按 CMake 注册的独立 Python 测试进程，不将所有文件合并为一个 pytest 进程。
- [ ] 假硬件模式启停、重复启动拒绝、左右 MoveIt 规划执行、取消后新目标通过。
- [ ] 检查无第二个 controller_manager、JSB 或基座变换发布者；无关控制器和另一臂资源不受影响。
- [ ] 生产 RT 核心中搜索不到 ROS 对象；ROS 封装中不存在另一套轨迹推进、导纳积分或停止状态机。

**完成产物：** 实际委托纯核心的 ROS 插件，B13 回归证据齐全。

## 第 11 步：完成独立构建、安装导出和宿主示例

### 代码如何修改

- [ ] 建立可独立配置的纯 CMake 入口。第 12 步合并前可从各自纯目标脚本装配；源码及目标定义只维护一份。
- [ ] 最终根 CMake 先定义纯库，再在 `JTAC_BUILD_ROS` 条件内查找 ament/ROS、生成参数、导出插件及调用 ament_package。
- [ ] 定义选项：`JTAC_BUILD_ROS`、`JTAC_BUILD_TESTS`、`JTAC_BUILD_EXAMPLES`、`JTAC_BUILD_LEGACY_PLUGIN`。ROS 工作区默认保持原可用构建行为；文档中的独立模式显式关闭 ROS。
- [ ] 明确无效选项组合：ROS 关闭时 legacy 插件也必须关闭或清楚地被禁用，不能悄悄拉入 ROS。
- [ ] 导出 `MoonJtac::admittance`、`MoonJtac::execution`、`MoonJtac::core`，设置 C++17、正确的 build/install include 和静态库 PIC。
- [ ] 普通 `MoonJtacConfig.cmake` 只导出纯库及 Eigen/确实使用的标准线程依赖。ament 的 ROS 导出单独处理，不能让安装消费者为了链接核心先找到全部 ROS 包。
- [ ] 生产库依赖与 GoogleTest、benchmark、测试辅助库分离；默认不在线下载依赖。
- [ ] 新增非 ROS 完整 JTAC 示例：配置、假运动学、目标提交、周期输入、命令出口、取消/停止、结果轮询；不是仅调用一次导纳公式。
- [ ] 新增安装消费者工程，通过 `find_package(MoonJtac CONFIG REQUIRED)` 链接运行，完全不引用源码树路径。

### 验收

- [ ] 清空 ROS 环境路径后能构建、测试；随后在真正没有 ROS 的干净环境/镜像重复，前者不能代替后者。
- [ ] 编译依赖、链接依赖和导出 target 中无 ROS/ament/生成消息路径；检查 `.d`、compile_commands、动态依赖和安装 CMake 文件。
- [ ] `include` 的公共纯头可以独立编译，不借助碰巧先包含 ROS 头而成功。
- [ ] 移动安装目录后消费者仍能配置、构建、运行；安装头/配置不引用 `/home/swh/...` 源码绝对路径。
- [ ] 无 ROS 示例能够完成正常目标、非零速度取消、故障停止，并保留多周期停止与结果确认行为。
- [ ] 仅链接 `MoonJtac::admittance` 的小消费者可继续复用导纳模块。

**完成产物：** 独立构建与导出证据。此时若还依赖旧包的纯源码目录，需明确标注“模块已独立，单包交付待第 12 步完成”。

## 第 12 步：原子合并两个包，迁移兼容插件并删除旧包

### 合并前检查

- [ ] 第 3～11 步通过，纯库不再依赖旧 ROS 控制器库。
- [ ] 枚举旧包中所有头、源、参数定义、插件、测试、测试硬件、资源、版权与说明文件，逐项标注迁入/废弃/历史保留。
- [ ] 默认保留旧串联模式：仅迁移包归属，旧插件改成统一包中的可选目标。不把“合并包”解释为“删除旧模式”。
- [ ] 确认部署 underlay 是否还提供另一个 `admittance_controller/AdmittanceController`。相同插件 ID 的来源冲突须在测试环境中排除或显式迁移 ID，不能依靠扫描顺序碰运气。

### 代码如何修改与整合

- [ ] 将纯导纳、纯执行模块和相应测试迁入 `moon_jtac_controller`，使用版本控制移动保留历史，保留版权头。该提交不修改数学行为。
- [ ] 将旧串联控制器 ROS 实现、ROS rule facade、生成参数定义及所需资源迁到统一包的 ROS 兼容部分。
- [ ] legacy target 使用独立库名 `jtac_legacy_admittance_ros`，XML 的 library path 指向该库；兼容模式保留原 plugin class name `admittance_controller/AdmittanceController` 和 C++ 类型，验证实际可被 controller_manager 加载。
- [ ] 两份参数生成库使用不同 CMake target 名和明确 include 布局，保留既有参数前缀；防止头文件名称/安装路径冲突。
- [ ] 统一包同时导出 JTAC 和 legacy 两类 pluginlib 资源；旧测试硬件插件及共享测试状态库按需要迁移且只在测试构建启用。
- [ ] `moon_jtac_controller/package.xml` 删除对旧 `admittance_controller` 包的依赖，添加 ROS 兼容目标实际需要的依赖。
- [ ] `moon_moveit_config/package.xml` 的旧包依赖改为统一包提供；`rokae_ros2/rokae_dual_arm_moveit_config/package.xml` 等消费者同样处理。
- [ ] `find_package(admittance_controller)`、`admittance_controller::...` CMake target 引用替换为统一包导出。注意 C++ namespace 同名引用不必同时替换。
- [ ] 原旧包头路径如需兼容，可由统一包安装纯转发头；不保留相互反向依赖的两包结构。兼容旧包名的过渡 shim 若外部消费者需要，应明确为临时、不得算最终单包完成。
- [ ] 在同一个可构建提交中完成所有调用方变更和旧包删除，避免“旧包依赖新包、新包又依赖旧包”的环。

### 下游迁移关注点

`moon_moveit_config/config/ros2_controllers.yaml`、旧链模式配置及 `rokae_dual_arm_moveit_config/config/ros2_controllers.yaml` 使用插件 ID；若兼容 ID 保留，这些值可以不变。`jtac_left_controllers.yaml` 等中的 `admittance_controller` 可能是参数前缀，不能删除。`joint_run_logger.py` 中旧模式类型识别也应继续适配兼容 ID。

对于 `get_package_share_directory("admittance_controller")` 或按旧包路径读取文件的调用，必须改读统一包中的迁移资源；插件名保持并不能兼容包资源路径。

### 基线与验收

- [ ] 在新的 build/install/log 目录完成 ROS 构建，确保不存在旧安装残留提供库/头/资源。
- [ ] 从交付树移除旧包后，独立 CMake 构建及安装消费者仍通过；消费者不访问源工作区的 sibling 路径。
- [ ] 核心和两个 ROS 插件链接同一套预期纯实现，无重定义、重复注册或意外解析到旧 underlay 插件。
- [ ] JTAC 插件、legacy 插件均可加载、配置、激活、停用；旧链参考接口及模式脚本通过回归。
- [ ] 旧导纳插件允许的在线参数行为按其原基线验证，不把 JTAC 的固定配置策略强加给旧模式。
- [ ] legacy 关闭时 JTAC 的 ROS 构建/运行仍通过；ROS 关闭时完全没有插件/参数生成动作。
- [ ] 全仓库剩余旧包引用逐项分类：保留的插件 ID、参数前缀、兼容 C++ namespace、历史文档可存在；有效构建依赖和运行资源查找不能依赖被删除的包。

**完成产物：** 一个自包含 JTAC 包，可选保留旧串联插件。旧包删除前后的完整测试结果是本步合并依据。

## 第 13 步：整理目录、安装布局和文档

完成记录见 [第十三步验收](../../../validation/decoupling/step13_layout/README.md)。公共 include 与 namespace 保持稳定，测试/夹具目录沿用；最终源码路径见 [迁移表](../../../docs/source_layout.tsv)。

### 代码如何修改

- [x] 按开头目标树整理纯类型、轨迹、导纳、执行、核心和 ROS 文件。优先保持公共 API 路径，必要时提供转发头。
- [x] namespace 重命名若确有必要，单列提交；旧 plugin C++ 类型若需要保留，使用真实兼容类/注册并做 pluginlib 测试，不只在文档声明兼容。
- [x] 更新所有 include、CMake 源码列表、测试文件路径、参数生成头路径和安装规则。
- [x] 整理核心配置文档、字段映射、时钟/命令出口/线程契约、非 ROS 接入步骤和 legacy 构建说明。
- [x] 更新 README 的结构图、依赖和测试数量；每项数量来自当前真实执行结果。
- [x] 更新之前导纳独立包的后续来源说明：新的单模块分发从统一源导出，已交付版本继续保持版本可追溯。

### 基线与验收

- [x] 目录整理提交与前一步的二进制行为回放一致；若仅文件路径变化导致构建版本变化，单独解释配置记录差异。
- [x] 新安装目录中没有多余私有 ROS 头进入纯导出接口，也没有缺失 required 头。
- [x] 示例、文档命令、Markdown 链接、路径引用和导出目标名称正确。
- [x] 不依赖当前开发机的工作区绝对路径才能运行。

**完成产物：** 清晰目录与完整接入文档；此步不新增控制功能。

## 第 14 步：最终验收、交付与回退资料

### 代码修改与整合边界

本步冻结生产代码，汇总验收脚本、构建配置和交付文档。验收发现缺陷时回到对应步骤修复，再重跑受影响的检查；不在发布整理过程中无记录地修改控制行为。

### 验收矩阵

| 构建/运行组合 | 必须通过 |
|---|---|
| 无 ROS，Release | 全部纯测试、完整 JTAC 示例、安装消费者 |
| 无 ROS，Debug 或合适的检查构建 | 数组/生命周期/异常输入检查；工具可用时进行内存检测 |
| ROS，legacy 开启 | JTAC、旧串联插件、配置包与两套必要集成回归 |
| ROS，legacy 关闭 | JTAC 全部必要回归；不能隐式链接 legacy |
| 双实例/双臂 | 状态隔离、目标身份、无资源串扰 |
| 干净交付树 | 不含旧包、不依赖开发工作区残留也能构建 |

### 最终执行清单

- [ ] 汇总每个旧测试映射到哪个新 target/用例；没有无解释的测试删除和 skip。
- [ ] 跑完回放差分，对每项非一致输出给出分类：允许的元数据变化、已批准的独立修复、缺陷或未完成。
- [ ] 按第 11 步验证源代码、传递依赖、安装导出和独立运行都无 ROS。
- [ ] 运行现有模式启停及左右 MoveIt E2E，并保存测试域、配置、命令和日志。
- [ ] 性能按同平台、同负载、同编译模式比较完整周期与核心周期；记录新增分配、延迟分布及最坏样本。
- [ ] 对既有反馈缺陷、目标硬件新鲜度来源、SDK/实机缺项保留结论，不把软件重构验收扩大成实机验收。
- [ ] 输出配置与公共接口迁移说明、已知问题、版本/源码哈希、测试日志索引及安装包。
- [ ] 完成基线版本恢复演练：使用独立安装前缀切回旧版本，恢复匹配配置；停止中的实例不能热切换二进制。
- [ ] 若还有单独的旧包兼容 shim 或 sibling 源码引用，标记整合未完成，不发布为最终单包交付。

**最终完成定义：** 非 ROS 宿主提供配置、运动学、反馈、时钟和命令出口后，就能执行现有 JTAC 的轨迹、导纳、取消、停止、故障与结果流程；ROS 插件只是该核心的适配器；统一包中只有一份导纳和公共执行实现。

## 附录 A：当前文件到最终模块的迁移表

本表路径以 `/home/swh/lanyue/jtac/src` 为根。目标路径为建议布局，实施时以第 1 步契约与第 13 步最终清单为准。

| 当前文件/组件 | 最终归属 | 主要改法 | 阶段 |
|---|---|---|---|
| `admittance_controller/include/.../admittance_core.hpp`、`src/admittance_core.cpp` | `admittance/` | 保留算法，仅调整来源/头路径 | 6、12、13 |
| `wrench_processor.hpp/.cpp` | `admittance/` | 保留旋转、补偿和滤波语义 | 6、12、13 |
| `admittance_rule.hpp` / `admittance_rule_impl.hpp` | `admittance/admittance_runtime.*` + ROS facade | 数值/状态与参数/插件拆开 | 5、6 |
| `kinematics_adapter.hpp` | `ros/ros_kinematics_adapter.*` | 实现纯运动学契约，节点与插件留外层 | 5、6 |
| `fault_types.hpp` | `types/` 或执行基础头 | 保留枚举与故障字段 | 2、3、12 |
| `command_history.hpp/.cpp` | `execution/` | 换纯命令类型，保留差分/检查 | 3、12 |
| `execution_state_machine.hpp/.cpp` | `execution/` | 原样迁移，测试保持 | 3、12 |
| `stop_generator.hpp/.cpp` | `execution/` | 原样迁移，显式候选状态 | 3、12 |
| `brake_feasibility.hpp/.cpp` | `execution/` | 原样迁移 | 3、12 |
| `execution_common.hpp` | `execution/` 聚合头或兼容头 | 不引入 ROS 兼容声明 | 3、12 |
| `admittance_controller.hpp/.cpp` | `ros/legacy/` | 保留串联插件，委托纯模块 | 6、12 |
| `admittance_controller_parameters.yaml` | ROS 兼容参数定义 | 迁移生成位置，保持名称/默认值 | 5、12 |
| `moon_jtac_controller.hpp/.cpp` | 原插件入口 + `core/jtac_core.*` | 主流程抽取，ROS 类缩减 | 8、9、10 |
| `trajectory_validator.hpp/.cpp` | `trajectory/` | ROS Goal 改纯请求 | 2、4 |
| `trajectory_tolerances.hpp/.cpp` | `trajectory/` | 请求/时长改纯类型 | 2、4 |
| `trajectory_sampler.hpp/.cpp` | `trajectory/` | 保留算法及预分配接口 | 4、13 |
| `prepared_trajectory.hpp` / `trajectory_polynomial.hpp` | `trajectory/` | 保留数值结构/公式 | 4、13 |
| `goal_context.hpp` / `goal_ledger.hpp/.cpp` | `core/` | 去消息类型，保留身份/账本规则 | 2、7 |
| `admittance_input.hpp/.cpp` | 纯导纳接口 + ROS 工厂 | 去 Node/消息，拆参数和订阅 | 5、6 |
| `external_transform_buffer.hpp/.cpp` | `ros/` | 保留交接实现，输出纯快照 | 5、10 |
| `triple_buffer.hpp` | `core/` 或公共纯工具 | 保留并发契约，避免无关重写 | 7、13 |
| `execution_trace.hpp` | `core/` | 数值事件及有界缓冲 | 7、9 |
| `feedback_snapshot.hpp/.cpp` | 纯快照 + 非实时格式化 | 拆数据和序列化，不把格式化带入 RT | 9、10 |
| `configuration_record.hpp/.cpp` | 非实时支撑/ROS 装配 | 纯摘要可复用，环境 ID/文件输出不进 RT | 5、10 |
| `parameter_snapshot.hpp/.cpp` | 纯版本策略 + ROS 参数分类 | 分离策略与名字/ROS 内部参数 | 5、10 |
| `result_mapping.hpp/.cpp` | `ros/` | 领域结果到 Action 标准/项目码 | 2、10 |
| `moon_jtac_controller_parameters.yaml` | `ros/` 参数定义 | 保留外部参数契约 | 5、12 |

## 附录 B：主控制器方法迁移核对表

此表用于逐块迁移主文件，不要求新增同名类。每组完成后检查原类是否还保留第二份状态。

| 方法或成员组 | 保留在 ROS 侧 | 迁入纯层 |
|---|---|---|
| `on_init` / 参数监听器 | 声明参数、创建 ROS 对象 | 无效配置拒绝规则不依赖节点 |
| `on_configure` | 解析参数、加载模型、装配适配器 | 配置验证、组件初始化、缓冲分配 |
| `on_activate` | 获取硬件接口、读取初始输入 | 建立保持/历史/积分基准，激活判断 |
| `on_deactivate/on_cleanup/on_error` | ROS 生命周期/资源解绑 | 核心退出、目标终态和状态清理 |
| `read_joint_*` / FT 接口 | 读值、可获得的状态与时间 | 有效性、速度来源选择、新鲜度及接管策略 |
| `resolve_stop_parameters` / `update_command_limits` | 获取模型/参数原始值 | 校验、优先级、有效限值生成 |
| `handle_goal/handle_accepted` | 转换消息、管理 GoalHandle | 接收条件、轨迹准备、占槽、目标发布 |
| `handle_cancel` | Action 取消响应转换 | token 匹配、取消请求及执行策略 |
| `deliver_goal_results` | Action 发送、发送状态反馈 | 决定结果、待送达账本、确认后回收 |
| `prepare_normal_candidate/prepare_endpoint_candidate` | 无 | 完整迁入核心 |
| `check_*tolerance` / 完成条件 | 无 | 完整迁入核心 |
| `start_*stop/prepare_stop_candidate/confirm_stop_feedback` | 无 | 完整迁入核心 |
| `write_checked_command` | 实际命令出口实现 | 候选历史、最终检查、写后提交规则 |
| `capture_feedback_snapshot` | ROS 时间/消息映射 | 纯快照采集 |
| `publish_feedback/publish_traces/publish_*status` | 格式化、发布、落盘 | 只提供快照/事件 |
| `on_parameter_set` | ROS 参数请求解析和响应 | 固定配置及版本一致性规则 |
| `handle_stop_and_exit_request` | 服务调用和状态发布 | 退出请求、停止和结果完成条件 |
| `UpdateTimingGuard` | 测完整封装周期 | 可另测核心周期，口径分别命名 |

## 附录 C：重点测试追踪表

完整用例以第 0 步运行时枚举为准，下表列出不能在重构中遗漏的既有覆盖。每行在实施记录中填写新 target、用例、日志和结果。

| 原覆盖/代表用例 | 最终测试归属 | 必须证明 |
|---|---|---|
| `reorders_joints_and_prepares_immutable_trajectory` | 纯轨迹 | 关节重排、不可变准备结果一致 |
| `rejects_effort_and_inconsistent_derivative_fields` | 转换 + 纯轨迹 | 不支持字段不能在转换时被丢弃 |
| `locates_non_finite_values_and_bad_timestamps` | 转换 + 纯轨迹 | 非法时间/数值定位一致 |
| `rejects_cubic_interior_position_excursion` | 纯轨迹 | 段内越限仍被拒绝 |
| `builds_quintic_segments_and_reconstructs_endpoints` | 纯轨迹 | 五次系数及端点重构一致 |
| `delayed_first_point_requires_start_snapshot` | 纯轨迹 | 缺接管快照不能构造延迟过渡 |
| `cubic_and_quintic_match_installed_jtc_2_54_1` | ROS 对照 | 保留与现有 JTC 版本的插值参考 |
| `resolves_action_joint_and_global_defaults_per_component` | 纯容差 + 转换 | 逐分量默认值优先级一致 |
| `wraps_only_continuous_joint_errors` | 纯容差 | 连续关节误差与命令展开不混淆 |
| `future_stamp_waits_and_starts_at_stamp` / `backward_ros_clock_keeps_waiting_without_negative_time` | 纯核心 + ROS 时间映射 | 预约时间与积分时间独立 |
| `trajectory_time_starts_at_zero_and_commits_after_write` | 纯核心 | tau 与写入确认绑定 |
| `admittance_uses_sampled_reference_and_commits_after_write` | 纯核心/导纳 | 同一采样时刻、写后提交 |
| `admittance_discards_candidate_when_final_check_rejects` | 纯核心/导纳 | 最终拒绝不提交积分 |
| `brake_infeasible_inside_position_bounds` | 纯执行/核心 | 未越位置界也可因停不住而拒绝 |
| `cancel_at_speed_stops_multiple_cycles_before_result` | 纯核心 + ROS 集成 | 非零速度取消先停止后结果 |
| `write_failure_falls_back_to_stop_in_same_cycle` | 纯核心 | 保留同周期替代写入路径 |
| `stop_write_failure_reports_unconfirmed_fault` | 纯核心 + ROS 映射 | 写入失败不报告正常停止 |
| `goal_reception_reserves_slot_and_rejects_concurrent` | 纯目标 + ROS | 接收与占槽的原子性 |
| `cancel_request_identity_ignores_old_goal` | 纯目标 | 旧目标请求不影响新目标 |
| `pending_goal_slot_is_registered_before_context_access` / `newly_taken_over_goal_is_registered_in_first_update` | 并发目标测试 | 先登记 RT 访问再读上下文 |
| `release_waits_for_realtime_access_to_finish` | 并发目标测试 | 非实时回收不能破坏 RT 生命周期 |
| `stop_failure_preserves_task_reason_and_finishes_once` | 纯目标 | 任务原因与停止失败原因独立 |
| `unavailable_velocity_and_offset_are_null_not_zero` | ROS/诊断序列化 | 无效值不能变成有效零 |
| `slow_consumer_never_observes_torn_snapshot` | 纯快照 | 慢消费者不读到撕裂状态 |
| `test_admittance_equivalence.cpp` | 纯导纳 | 多周期公式与状态一致 |
| `test_manager_integration_admittance.cpp` | ROS 集成 | 实际 KDL/FT/外部变换接线 |
| `test_installed_entries.py` | 配置包独立进程 | 消费安装结果而非误用源码模块 |

新增测试以拆分风险为目标：转换缺省语义、命令出口确认、跨层状态提交、核心独立构建、安装导出、部分写入/状态未知、生命周期并发。避免只检查 getter/setter 或照抄实现分支而没有行为预期的测试。

## 附录 D：建议验收命令

以下命令供实施时使用。本次编制清单未执行这些构建和 E2E。带新 CMake 选项、独立示例或新导出名称的命令，在相应步骤实现后才可运行。

### D1. 当前双包基线及过渡阶段

使用新的验收目录；示例目录名如已存在，应换新名称，避免混入旧 XML 或安装产物。基础环境依赖以实际构建输出为准；实机驱动缺 SDK 时按既有方法跳过。

```bash
JTAC_REPO=/home/swh/lanyue/jtac/src
JTAC_VERIFY=/home/swh/lanyue/jtac/validation/decoupling/run_20261202_01

cd "$JTAC_REPO"
source /opt/ros/humble/setup.bash

colcon --log-base "$JTAC_VERIFY/log-build" build \
  --build-base "$JTAC_VERIFY/build" \
  --install-base "$JTAC_VERIFY/install" \
  --packages-up-to moon_jtac_controller moon_moveit_config \
  --packages-skip rokae_inex_hardware \
  --cmake-args -DBUILD_TESTING=ON

source "$JTAC_VERIFY/install/setup.bash"

colcon --log-base "$JTAC_VERIFY/log-test" test \
  --build-base "$JTAC_VERIFY/build" \
  --install-base "$JTAC_VERIFY/install" \
  --packages-select admittance_controller moon_jtac_controller moon_moveit_config \
  --return-code-on-test-failure \
  --event-handlers console_direct+

colcon test-result --test-result-base "$JTAC_VERIFY/build" --verbose
```

在受控 shell 中只 source 预期 underlay 与本次验收安装。若需要其他本地依赖 overlay，列出其路径/版本，确认其中不含旧 JTAC/导纳产物掩盖缺失。部分依赖无法构建时标明具体包和原因，不把未执行项记为通过。

### D2. 单包合并后 ROS 验收

采用全新的 `JTAC_VERIFY` 目录。构建选项增加：

```text
-DBUILD_TESTING=ON
-DJTAC_BUILD_ROS=ON
-DJTAC_BUILD_TESTS=ON
-DJTAC_BUILD_LEGACY_PLUGIN=ON
```

测试包改为 `moon_jtac_controller moon_moveit_config`；legacy 测试已归统一包。再用另一独立构建目录将 `JTAC_BUILD_LEGACY_PLUGIN=OFF`，验证 JTAC 不依赖兼容插件。任何构建脚本不得仍要求源码树中存在旧包目录。

### D3. 假硬件 E2E

在 source 本次安装后，选取未使用且无已有 controller_manager 的 ROS 域。下列域仅是示例，运行前检查占用，不影响现有控制进程。

```bash
cd /home/swh/lanyue/jtac/src
python3 moon_moveit_config/test/run_jtac_mode_integration.py --domain-id 188
python3 moon_moveit_config/test/run_jtac_moveit_integration.py --side left --domain-id 191
python3 moon_moveit_config/test/run_jtac_moveit_integration.py --side right --domain-id 192
```

沿用脚本假硬件保护，不改成实机入口来满足软件验收。保存脚本实际输出的日志路径，并复制到该次验收记录目录。

### D4. 最终单包无 ROS 构建

以下选项和示例名称为第 11 步的实现约定。使用新的 build/install 路径，不与 ROS 构建共用缓存。

```bash
cmake -S /home/swh/lanyue/jtac/src/moon_jtac_controller \
  -B /tmp/jtac-standalone-check \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DJTAC_BUILD_ROS=OFF \
  -DJTAC_BUILD_LEGACY_PLUGIN=OFF \
  -DJTAC_BUILD_TESTS=ON \
  -DJTAC_BUILD_EXAMPLES=ON

cmake --build /tmp/jtac-standalone-check -j2
ctest --test-dir /tmp/jtac-standalone-check --output-on-failure
cmake --install /tmp/jtac-standalone-check --prefix /tmp/jtac-standalone-install
```

该命令还需在无 ROS 环境中运行一遍，并用已安装包构建 `examples/installed_consumer`。真实干净环境的编译器、Eigen、GoogleTest 版本应记录。不能只设置 `ROS_DISTRO` 为空就宣称机器没有 ROS。

### D5. 依赖与引用检查

```bash
rg -n '#include.*(rclcpp|rclcpp_action|rclcpp_lifecycle|rcl_interfaces|builtin_interfaces|trajectory_msgs|control_msgs|geometry_msgs|hardware_interface|controller_interface|pluginlib|realtime_tools|tf2)' \
  /home/swh/lanyue/jtac/src/moon_jtac_controller/include/moon_jtac_controller/types \
  /home/swh/lanyue/jtac/src/moon_jtac_controller/include/moon_jtac_controller/core \
  /home/swh/lanyue/jtac/src/moon_jtac_controller/include/moon_jtac_controller/trajectory \
  /home/swh/lanyue/jtac/src/moon_jtac_controller/include/moon_jtac_controller/admittance \
  /home/swh/lanyue/jtac/src/moon_jtac_controller/include/moon_jtac_controller/execution

rg -n 'admittance_controller' \
  /home/swh/lanyue/jtac/src/moon_jtac_controller \
  /home/swh/lanyue/jtac/src/moon_moveit_config \
  /home/swh/lanyue/jtac/src/rokae_ros2/rokae_dual_arm_moveit_config
```

第一条按最终目录执行，并检查纯 `src`、测试 target、实际依赖文件和导出 target；未匹配时 `rg` 退出码 1 表示无命中。第二条必须人工分类，保留的参数名和插件名不是失败。额外检查所有实际外部消费者，尤其旧包的 CMake 导出/资源目录使用者。

## 附录 E：每一步的完成记录模板

每个步骤随提交提供一份记录，避免只写“测试通过”。

```text
步骤编号与名称：
基线提交：
本步提交/工作树差异：
新增/移动/删除文件：
修改的公共接口：
依赖关系变化：
旧逻辑与新逻辑对应位置：
需保持的 Bxx 基线：

构建模式与依赖版本：
运行命令及工作目录：
通过/失败/跳过用例数与原因：
旧测试到新测试映射：
回放场景与数值误差：
状态/事件/写入尝试差分：
分配、mean/p99/max 与超周期统计：
日志、XML、配置、回放输出路径：

尚未解决的问题：
预期兼容性变化：
回退提交与安装前缀：
是否满足本步完成条件：
```

## 附录 F：实施中应避免的做法

| 做法 | 会造成的问题 | 本方案采用的处理 |
|---|---|---|
| 把两个目录合并后继续链接原 ROS 控制器库 | 只有物理合并，没有依赖解耦 | 先抽纯库，再移动所有权 |
| 核心头无 ROS，但私有实现仍访问 Node | 无法独立构建/运行 | 检查实现与传递依赖 |
| 核心每周期返回一个命令，调用方不反馈写入结果 | tau/积分可能领先真实本地命令历史 | 同步命令出口及原提交时序 |
| 强制每周期只能有一次写入尝试 | 丢失同周期停止回退行为 | 保留尝试序列与失败策略 |
| 把 ROS Action GoalHandle 放进核心上下文 | 核心仍依赖 ROS 与其生命周期 | 核心 token，封装 handle 映射 |
| 将所有 ROS 参数默认值直接作为核心默认值 | 非 ROS 用户可能误用未标定运行参数 | 显式配置映射、校验、记录来源 |
| 重构时顺便替换滤波、积分、求逆或停止算法 | 无法定位行为变化来源 | 独立功能提交与重新基线 |
| 为旧串联插件复制一份导纳/命令检查实现 | 修复与行为长期分叉 | facade 委托统一纯实现 |
| 因旧包删除而全局替换 `admittance_controller` | 破坏参数前缀、插件名和兼容 namespace | 按引用语义迁移 |
| 在旧 build/install 上证明旧包已可删除 | 残留产物可能掩盖缺失依赖 | 干净前缀、干净交付树验证 |
| 删除不易迁移的并发/异常用例 | 最易出错的边界失去验证 | 建立测试追踪并补接入 seam |
| 只记录平均耗时和正常轨迹 | 无法证明停止与最坏周期行为 | 注入失败并记录分布、超周期与状态 |

执行优先级：先完成第 0～4 步，形成可复现基线和无 ROS 的数据/执行/轨迹基础；再进入第 5～10 步的配置、导纳和主流程迁移。第 12 步包合并必须在两侧行为通过后进行。

## 附录 G：阶段失败后的处理边界

| 步骤 | 出现什么情况就停止推进 | 回退或修正范围 |
|---|---|---|
| 0 | 基线无法重复、测试结果混入历史产物 | 修正环境/记录工具，不开始控制逻辑搬迁 |
| 1 | 状态所有权不唯一、线程契约缺失、依赖出现环 | 修改接口设计，再写实现 |
| 2 | 原拒绝输入被接受、缺省信息/时间精度丢失 | 修正转换与纯类型，保留原计算路径 |
| 3 | 最终检查优先级或命令历史变化 | 回退命令类型迁移对应提交，核对视图可写性与长度 |
| 4 | 插值、极值或容差决策不一致 | 修正类型/时间转换；不改公式去迎合差异 |
| 5 | 参数值、单位、坐标或求逆策略变化 | 修正配置/运动学适配；禁止进入实机验收 |
| 6 | 滤波/积分提交次数变化、遗漏限值检查 | 回到 runtime/facade 边界，不切换主控制器调用 |
| 7 | 目标误匹配、重复终态、提前回收或结果丢失 | 修正交接/身份协议，保留原已验证账本机制 |
| 8 | 激活/清理残留状态或双实例串扰 | 修正核心持有与生命周期，不搬迁整个 update |
| 9 | 写入尝试序列、状态或故障分支发生非预期差异 | 按迁移方法组回退，使用同一回放定位 |
| 10 | ROS 外部协议、配置包或 Action 集成失败 | 修正 ROS 适配，不把业务规则重新复制回封装 |
| 11 | 干净无 ROS 构建或安装消费者失败 | 修正依赖/导出，不能仅靠开发环境设置绕过 |
| 12 | 新安装还依赖旧包、插件冲突或旧模式丢失 | 保留旧发布产物，回退整个包归属切换提交 |
| 13 | 目录变更引入数值变化或导出失效 | 回退纯路径整理提交，恢复已验收结构 |
| 14 | 任一必需验收失败或证据缺失 | 不标记最终完成；回到对应步骤修正并复验 |

回退使用保存的提交和独立安装前缀，不对用户未提交修改执行强制清理。回退后只 source 与该版本配套的安装环境及配置，避免新旧共享库混装。

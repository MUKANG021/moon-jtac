# 非 ROS 宿主接入与交接说明

统一包提供完整 JTAC 轨迹/导纳执行核心。非 ROS 宿主链接 `MoonJtac::core`，实现自己的配置加载、设备接口和调度；只复用数值导纳时链接 `MoonJtac::admittance`。构建与安装按 [BUILDING.md](BUILDING.md) 执行。

## 1. 复用边界

| 统一核心负责 | 宿主负责 |
|---|---|
| 轨迹校验、容差、采样、目标身份与结果账本 | 上层任务协议与目标投递/取消/结果发送 |
| 导纳、力处理、限值、停止计划、反馈确认 | 机器人/工具配置、标定、运动学实现 |
| 最终命令检查、同周期停止/故障回退、成功写后提交 | 关节映射、SDK 接收结果、设备通信与硬件保护 |
| 周期反馈、事件和 final 数值快照 | 非实时诊断、记录、用户界面 |
| 生命周期状态与未送达结果保留 | 调度线程、输入快照交接、停机/销毁顺序 |

ROS Action、Node、TF、pluginlib、controller_manager 都在 ROS 层。非 ROS 接入直接提供纯 C++ 数据与适配对象。保留的 `admittance_controller` namespace/include 前缀属于兼容 API，不代表 ROS 依赖。

## 2. 接收方必须准备的配置与接口

| 项目 | 具体输入与要求 | 接口/参考 |
|---|---|---|
| 关节身份与单位 | 关节名称、固定顺序、位置命令/状态接口；转动关节用 rad，移动关节用 m | `JtacConfigurationInput` |
| 运动约束 | 位置上下界、速度/加速度上限、轨迹点数/时长、起点/路径/终点/跟随容差 | [字段映射](configuration_mapping.md) |
| 停止配置 | 每关节减速度、停止位置/速度容差、跟随误差、边界裕量、连续稳定时间、超时 | `stop_*` 输入；空减速度表示无软件停止能力 |
| 周期与时钟 | dt（秒）、调度时间/启动时间（ns）、周期序号、新鲜度所用单调时间 | `CycleClock` |
| 关节反馈 | 位置、可用速度、可用性/有限性标记；硬件能提供时再附序列/接收时刻 | `JointFeedbackSample` |
| FT 数据 | 原始六维力/力矩、valid/age/sequence 显式证据；缺失按缺失传入 | `CycleInputSource`、`FtMetadataView`、`WrenchView` |
| 导纳参数 | 6 轴选择、质量、刚度、阻尼比、关节阻尼、偏移/步长/总量限值 | `AdmittanceRuntimeParameters` 与配置映射 |
| 模型和坐标 | FK、笛卡尔/关节增量转换、FT/tip/control/CoG/world frame、模型身份 | `KinematicsModel` |
| 重力与外部变换 | CoG 位置、重量（N）、变换是否必需、有效性及新鲜度 | 导纳运行参数与 `TransformView` |
| 命令出口 | 同步提交完整关节命令；明确接受、拒绝、部分写入或结果未知 | `CommandSink::write()` |
| 上层任务通道 | 请求身份、执行代次、请求序号、取消匹配、结果发送与确认 | `GoalContext`、`GoalLedger`、`PendingGoal/Cancel` |

完整字段名称、默认值、数组覆盖关系、单位和参数版本见 [configuration_mapping.md](configuration_mapping.md)。非 ROS 宿主填写 `JtacConfigurationInput` 后调用 `build_jtac_configuration()`，检查返回结果，再配置核心。启用导纳还需构造运行参数及 `AdmittanceRuntimeAdapter`；配置记录里的模型/参数身份应与实际注入对象一致。

运动学必须使用同一关节顺序、坐标系和作用点。FT frame 同时用于 FK 与雅可比；现有力处理保留原旋转/重力语义，不自动增加 TCP 力矩平移。配置中的 plugin 名称/模型摘要作为现有身份字段填写；非 ROS 路径不通过 pluginlib 加载它们。

## 3. 接入顺序

1. **先跑离线例程。** [pure_jtac_demo.cpp](../src/moon_jtac_controller/examples/pure_jtac_demo.cpp) 展示正常执行、非零速度取消和无停止能力的故障结案；使用真实 `AdmittanceRuntimeAdapter`，运动学/反馈/命令出口为合成实现。示例采用单线程和便于观察的容器写入，实际 RT 出口应提前分配。
2. **构造适配对象。** 运动学对象先建立并保持有效；`AdmittanceRuntimeAdapter` 借用它的引用，需活得比适配器久。通过 `set_admittance_input()` 将适配器所有权交给核心，然后 `configure()`。导纳关闭的实例仍提供有效 `CycleInputSource`，核心按需读取。
3. **激活。** 采集真实反馈，调用 `activate(feedback)` 并检查 `CoreOperationResult`。配置、分配、模型加载在控制循环启动前完成。
4. **准备目标。** 非实时侧构造 `TrajectoryRequest`，校验轨迹、建立起点和容差快照、捕获参数版本，填充完整目标身份；通过 `GoalLedger::admit()` 入账，再 `publish_pending()` 并发布匹配的 `PendingGoal`。槽位不足或校验失败时拒绝请求。现有核心接口暴露部分账本/校验器，接入时遵循示例与头文件，不假设已有单一 `submit_goal()` 门面。
5. **推进周期。** 宿主构造 `CycleClock`、一帧 `JointFeedbackSample`、稳定的待执行/取消快照及输入源，将它们放入 `CycleInput`，调用一次 `core.update(clock, input, sink)`。默认采样/写入/事件 hook 保持空，由核心完成既有流程。
6. **处理反馈和结果。** 非实时侧读取核心快照；用 `take_ready()` 获得 `ResultReceipt`，完成对外发送后 `acknowledge_result(receipt)`。发送条件不满足时 `requeue(receipt)`。凭据包含槽位、goal_id、execution_generation、delivery_sequence；不能只按槽位确认。
7. **退出与恢复。** 正常退出先请求受控停止并持续推进周期直到停止反馈确认，处理终态结果后再停循环。`deactivate()`/`cleanup()` 不是物理停止过程的替代品。未送达结果继续保留；配置/重激活若返回 `ResultsPending`，先处理账本。停止控制线程、停止非实时访问，再销毁核心和被借用对象。

## 4. 时间、写入与状态提交

- `dt_seconds` 来自本次控制周期，是轨迹、导纳积分、停止和等待计时的依据；应有限且大于零，并满足配置上下界。调度时间用于目标启动判断，单调时间/硬件 age 用于新鲜度，二者不互换。
- 时间辅助接口 `advance_cycle_clock()` 能区分非法周期、时钟回退和重复。宿主接入时要处理这些状态；`JtacCore::update()` 并不替宿主自动调用该辅助接口。真实系统的单调接收时刻不能用可跳变的墙钟伪造。
- FT 的 valid、age、sequence 必须来自真实输入证据。关节驱动没有序列/接收时间时保留 `FreshnessEvidence::Unknown`，不能通过控制循环自增计数宣称硬件更新。
- 命令视图仅在同步 `write()` 调用期间有效。`Accepted` 表示宿主接口完整接收，并不表示机械臂运动完成；`Rejected`、`Partial`、`Unknown` 都不能作为成功提交。
- 一个周期可能依次尝试正常、停止、故障保持命令。SDK 适配应支持这个调用顺序；不要在出口里推进轨迹、积分或停止状态。成功写后提交由核心唯一执行，力滤波与运动候选各自沿既有规则提交。
- 当前数值和停止行为以现有测试/回放为准，接入者不在适配器里增加第二套限幅或“成功”推断。驱动必须明确自身接收语义以及部分写入/未知结果的设备处置。

## 5. 线程、所有权和实时约束

同一实例只允许一个控制周期写者。配置、生命周期转换、目标准备和结果发送位于非实时侧；非实时操作按原契约串行化，生命周期切换前停止周期访问。每个实例持有自己的核心、时钟状态、输入/输出适配和账本。

多线程宿主必须补齐目标交接协议：当前目标槽位与本周期 pending 槽位，在访问上下文前用 `GoalLedger::rt_enter()` 登记，周期所有返回路径用 `rt_exit()` 配对退出，重复槽位只登记一次。登记覆盖完整 `update()` 及后续相关上下文访问。结果回收在非实时侧等待访问计数归零；同一线程仍持有登记时不得执行等待该登记的结果回收。ROS 封装的 `RtSlotGuard` 展示了此模式；纯 `update()` 本身不自动建立该 guard。单线程离线示例在周期返回后处理结果，因此无需并发登记。

跨线程 pending/cancel 输入使用稳定快照及明确的发布/消费顺序；原始可变指针、普通 vector 的并发读写不构成交接协议。所有借用输入在调用期间有效，核心/出口不保留瞬时视图；配置对象、运动学引用的寿命依各接口约定管理。

`CommandSink`、运动学和周期输入读取必须有界、不阻塞、不抛异常，并在实时路径避免分配、互斥锁、日志和文件 I/O。适配器 setter 和参数更新不能与周期读取并发。完整所有权、容量及目标回收规则见 [核心契约](core_contract.md)，实际类型和方法签名以安装头文件为准。

## 6. 接收侧验收

先通过纯构建、完整示例及源码树外安装消费者，再替换宿主适配层。至少验证关节顺序/单位、运动学 frame、FT 冻结与缺失、非法 dt、写入拒绝/部分/未知、运动中取消、停止多周期反馈确认、停止超时、迟到取消、结果发送延迟、停用重激活和双实例隔离。

软件回归的环境与范围见 [验收边界](ACCEPTANCE_SCOPE.md)。具体机器人仍需验证模型与标定、设备反馈新鲜度、停止距离和调度预算。示例中的合成反馈跟随不作为实机确认依据。

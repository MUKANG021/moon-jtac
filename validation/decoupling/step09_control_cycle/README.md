# 第 9 步基线：完整控制周期与命令出口

- 状态：**基线已记录，实施未开始**。
- 冻结对象：`MoonJtacController::update()` 现有的周期顺序、原因优先级、
  候选/提交分离和命令写入回退行为。
- 基线提交：`5556bfe`（记录本文件时的工作树；生产代码、接口和测试未修改）。
- 回放语料：`validation/decoupling/baseline_20261202_1114/replay/`
  （19 个场景、310 条确定性记录，录制提交 `346f3ee`）。
- 本文件只把“保持原代码块顺序”落实为可核对约束；具体迁移方案在后续
  修改中另行提交，且不得违反这里的行为。

## 一、八项固定约束

行号是基线提交 `5556bfe` 时
[`moon_jtac_controller.cpp`](../../../src/moon_jtac_controller/src/moon_jtac_controller.cpp)
中的位置；迁移后行号会变化，约束以行为和所属代码块为准。

| # | 约束 | 必须保持的行为 | 基线锚点 |
|---:|---|---|---|
| 1 | 输入顺序 | 周期检查 → 关节输入 → 目标交接 → 按需 FT/变换检查 → 候选生成 → 最终检查/写入，先后关系不变。 | `update()` 4464 → 4474 → 4516/4736 → 4884/4919/4933；FT 检查在 `prepare_normal_candidate` 2239，位于路径/跟随检查之后、读取力之前。 |
| 2 | 原因优先级 | 取消、参数变化、路径超限、跟随超限等同时出现时，仍选择原来的首要原因；已在 Stopping 时首个停止原因不被覆盖。 | 取消 4792-4841 → 参数变化 4845-4871 → 路径/跟随 4919-4925；两者同时失败时 `path_ok ? following_detail : path_detail`；Stopping 只在 `outcome == None` 时补充 4835-4838；Fault 优先于取消 5054-5068。 |
| 3 | 候选与正式状态 | 生成候选不等于提交；拒绝候选不能推进对应正式状态（tau、导纳积分、停止阶段）。 | `admittance_candidate_prepared_` 2368；停止候选 2900-2993；写入成功后才提交 5297-5333、5216；写失败丢弃候选 5141-5146。 |
| 4 | 滤波提交 | 滤波成功可以独立保留；后续力检查、候选或写入失败不撤销本周期已提交的滤波状态。 | [`admittance_input.cpp`](../../../src/moon_jtac_controller/src/admittance_input.cpp) 217-224；`discard_candidate()` 只清候选，不改正式积分/输出或已提交滤波（`admittance_runtime.hpp:126`）；写失败路径 5141-5146 不触碰滤波。 |
| 5 | 写入与历史 | 只有实际被接受的命令才更新对应历史。 | `write_checked_command()` 2146-2170：`write_joint_positions()` 成功后才复制候选历史、更新 `last_commanded_` 与写入序号；被拒绝的候选只留诊断。 |
| 6 | 同周期回退 | 正常命令失败后，仍在同周期尝试停止；停止生成/写入失败时，同周期继续故障保持。 | 4a 正常写入 5129-5184；失败后调用 `start_controlled_stop` 5161；4b 停止写入 5187-5233；失败后 `enter_fault_for_stop` 转 Fault；4c 故障保持写入 5237-5257；三次都失败才按“停止未确认”结案 5259-5293。 |
| 7 | 目标终态 | 到达末点、停止曲线结束、反馈确认停止是三个不同事件；只有反馈确认后才决定成功。 | 到达末点只 `mark_endpoint_wait`，不产生成功 5322-5354；`StopProfileComplete` 只推进停止阶段 5366-5371；`confirm_stop_feedback` 成功后才 `finish_goal` 5373-5427，并对成功结果再核对目标/收尾条件 5386-5408。 |
| 8 | 线程交接 | 请求身份、序号去重、实时访问登记和结果领取凭据保持有效。 | `RtSlotGuard` 4434-4435、4522-4525；`last_consumed_request_`/`last_consumed_cancel_` 4544/4587/4643/4803；结果凭据 `ResultReceipt` 见 [`goal_ledger.hpp`](../../../src/moon_jtac_controller/include/moon_jtac_controller/goal_ledger.hpp)。 |

## 二、一个周期最多三次写入尝试

当前实现不是“一周期一个命令”，也不是“最多两次写入”。4a 失败后 4b、4c
是两个独立的 `if`（不是 `else if`），因此同一周期可能依次发生：

1. **正常命令**：`OutputSource::Trajectory`，写候选轨迹/导纳命令；
2. **停止命令**：正常写入被拒绝/失败后，丢弃候选并在同周期启动受控停止，
   生成第一段减速命令；
3. **故障保持命令**：停止生成或停止写入失败后，转入 Fault，并以最近一次
   成功写入位置为保持点再写一次。

所以一次 `update()` 最多调用 `write_checked_command()` /
`write_joint_positions()` 三次；回放录制器为写入尝试预留 4 个槽位。
新接口必须逐次报告每次尝试的命令内容与本地接收结果，不能合并为单个
“本周期命令”返回值，也不能预设最多两次写入。正常写入被拒绝时，候选的
“已生成”状态仍要进入诊断事件（5176-5182），不能因为没有采用而抹掉。

## 三、迁移协议

1. **保留调度入口**：迁移期间 `MoonJtacController::update()` 仍是唯一周期
   调度入口，按原代码块顺序逐组委托给核心；不在同一提交里同时搬走整条流水线。
2. **单一实现**：每迁移一组方法，生产代码只保留一份实现。旧实现移入核心或
   删除，不保留可被误调用的第二套逻辑。
3. **逐组验收**：每组迁移后至少执行受影响的 gtest、普通 CMake 测试和
   `tools/verify_replay.sh`，并用 `tools/compare_replay.py --require-all`
   与冻结语料逐周期比较。比较范围包括写入尝试序列及接受结果、tau、正式
   命令历史、导纳记忆、停止阶段和终态事件。
4. **最后搬调度**：各组方法验收通过后，才把剩余周期调度搬入
   `JtacCore::update()`，并删除 ROS 层保留的第二份控制状态。
5. **不改语义**：第 9 步不同时改变队列算法、停止曲线、错误优先级或异常策略；
   任何行为变化必须作为单独提交、单独验收。

## 四、约束与冻结回放场景对照

| 约束 | 主要对照场景 |
|---|---|
| 输入顺序 / 反馈可用性 | `feedback_unavailable` |
| 原因优先级 | `parameter_version_mismatch`、`delayed_cancel`、`endpoint_wait_cancel` |
| 候选与正式状态 | `candidate_limit`、`brake_infeasible` |
| 滤波提交 | `ft_freeze`、`transform_interruption` |
| 写入与历史 / 同周期回退 | `write_failure_same_cycle_stop`、`stop_write_failure` |
| 目标终态 | `normal_trajectory`、`stop_confirmation_timeout`、`result_consumer_lag` |
| 启动与取消交接 | `future_start`、`expired_start`、`delayed_first_point`、`nonzero_velocity_cancel` |
| 双实例隔离 | `dual_instance_interleaving` |

## 五、记录方式

- 每组迁移在 `validation/decoupling/` 下新增自己的验收目录，记录提交号、
  迁移的代码块、执行命令、测试范围与实际结果。
- 冻结基线 `baseline_20261202_1114/` 不覆盖、不修改；新的故障预期单独记录。
- 本文件是第 9 步的行为基线，不替代逐组验收记录。

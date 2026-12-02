# 第 9 步拆分 9.1：冻结控制周期顺序与逐周期对照字段

- 状态：**完成（只增强观察能力，未搬移执行逻辑）**。
- 基线提交：`5556bfe`。
- 范围：`MoonJtacController::update()` 的提前返回点、接管/取消/版本顺序、
  四类输出来源、状态更新位置、全部检查与写入尝试，以及对应的逐周期对照字段。
- 本提交不改变控制决策、命令写入顺序或冻结回放 `run1/run2` 的 schema。

## 一、提前返回点

行号是基线提交 `5556bfe` 时
[`moon_jtac_controller.cpp`](../../../src/moon_jtac_controller/src/moon_jtac_controller.cpp)
中的位置。

| 行 | 条件 | 本周期记录/结果 |
|---:|---|---|
| 4424 | 核心未配置 | 直接 `ERROR`；尚未生成周期 trace |
| 4471 | 控制周期非法 | `TraceKind::PeriodAnomaly`，原因 `PeriodAnomaly`，`ERROR` |
| 4494 | 关节反馈校验失败 | `TraceKind::Anomaly`，原因 `FeedbackStale`，停止失败原因 `StopNotAvailable`；有目标时按“停止未确认”结案，`ERROR` |
| 4853 | 目标轨迹槽与当前槽不一致 | `TraceKind::Anomaly`，原因 `ExecutionNotReady`，`ERROR` |
| 4964 | 末端缓冲尺寸错误 | `TraceKind::Anomaly`，原因 `InvalidInput`，`ERROR` |
| 5092 | 命令/历史缓冲尺寸错误 | `TraceKind::Anomaly`，原因 `InvalidInput`，`ERROR` |
| 5247 | 保持/故障基准尺寸错误 | `TraceKind::Anomaly`，原因 `InvalidInput`，`ERROR` |
| 5292 | 最终写入失败（最多三次尝试后） | `TraceKind::Anomaly`，保留任务原因与停止失败详情；有目标时按“停止未确认”结案，`ERROR` |
| 5569 | 正常结束 | `OK` |

待接管目标的取消、过期、起点拒绝等路径会结案但不会提前返回；它们继续走
本周期流水线或直接进入保持/停止。

## 二、接管、取消与版本变化顺序

1. 读取待接管目标和取消请求，登记两个槽位的实时访问。
2. `exit_requested` 已开始：队列中的待接管目标直接结案，不再启动（4527-4545）。
3. 待接管请求身份不符：只消费序列号，不影响槽位当前目标（4549-4563）。
4. 控制器已不在 Hold、槽位失效或目标已结束：立即结案（4574-4578）。
5. **启动前取消优先于启动**：同一目标直接 `Cancelled`，不产生运动（4579-4595）。
6. 未来启动时间：保持等待，不消费请求（4596-4606）。
7. 已过期：拒绝为 `OldHeaderTimestamp`（4607-4617）。
8. 起点复核：`start_snapshot_matches`、`reset_for_hold`（4620-4638）。
9. 启动提交：复位停止诊断、建立命令历史基准、账本 `start`、状态机
   `StartRequested`（4641-4674）。
10. 进入流水线后，**活动目标取消先于参数变化检查**（4792-4841 → 4845-4871）。
    已在 Stopping 时，只有 `outcome == None` 才补充取消结果，首个停止原因不被覆盖。
11. 状态机已 Fault 时，Fault 输出来源优先于取消（5054-5068）。

## 三、四类输出来源

| 来源 | 选择条件 | 候选/写入 | 写后处理 |
|---|---|---|---|
| `Trajectory` | Running + Executing，或 Running + EndpointWait，且未冻结、未请求停止 | 采样或固定末端名义终点，生成正常/导纳候选；4a 写入 | 写入成功后才提交 tau、导纳积分；到达末点只进入末端等待 |
| `Stopping` | 本周期或之前已启动受控停止 | `prepare_stop_candidate`，4b 写入 | 写入成功才 `commit_stop_candidate`；多周期推进 `StopCommandReady`/`StopProfileComplete`，反馈确认后才结案 |
| `Hold` | 非 Fault/Stopping 且没有轨迹来源 | 以保持点/零速度组装命令，4c 写入 | 只更新命令历史；不提交轨迹、导纳或目标结果 |
| `Fault` | 状态机 Fault；或停止生成/写入失败后转入 | 以最近成功写入位置为保持点，4c 写入 | 写入成功后按任务原因/停止失败原因结案 |

选择顺序固定为：先按 Running 生成轨迹来源；没有轨迹来源时再按
Fault → Stopping → Hold 选择。`OutputSource::None` 不会留到写入阶段。

## 四、状态更新位置

| 状态 | 唯一更新位置 |
|---|---|
| 命令历史 / 最后命令 | `write_checked_command()`：接口实际写入成功后才提交（2146-2170） |
| 轨迹 tau / 段号 | 写入成功后 `commit_trajectory_time`；到达末点提交一次并 `mark_endpoint_wait`（5302、5326、5347） |
| 导纳候选/积分 | 正常来源写入成功后 `commit_candidate`；拒绝/失败时 `discard_candidate`，不撤销已提交滤波（5315、5331、5144-5146） |
| 停止候选/阶段 | 停止写入成功后 `commit_stop_candidate`；之后推进阶段（5216、5360-5371） |
| 执行状态机 | `BaselineEstablished`、`StartRequested`、`StopCommandReady`、`StopProfileComplete`、`StopConfirmed`、`StopFailed` |
| 目标结果 | `finish_goal` / `finish_goal_with_stop_failure`；启动前取消/拒绝直接 `finish` |
| 保持基准 | 首次反馈建立 Hold；停止确认后 `establish_hold_baseline`（4509、5409） |

## 五、检查与写入尝试

检查顺序：

1. 控制周期合法性；
2. 关节反馈尺寸/有限性/新鲜度；
3. 待接管身份、启动时间、起点复核；
4. 活动目标取消匹配；
5. 参数版本；
6. 参考采样与有限性；
7. 路径容差、跟随保护；
8. 末端目标容差、收尾条件；
9. 正常候选准备内的 FT 新鲜度、变换/运动学、力退出、候选尺寸；
10. `write_checked_command()` 内的尺寸、制动可行性、最终命令检查、接口写入；
11. 停止生成/提交/反馈确认/停止超时；
12. 停止成功后再次核对目标与收尾条件。

一个周期最多三次写入尝试：

| 顺序 | 来源 | 条件 | 失败后 |
|---:|---|---|---|
| 4a | `Trajectory` | 正常候选 | 丢弃候选，同周期启动停止；停止启动失败则转 Fault |
| 4b | `Stopping` | 已启动停止 | 转向 Fault，仍在本周期继续 4c |
| 4c | `Hold`/`Fault` | 无轨迹/停止写入 | 写入仍失败才按“停止未确认”结案 |

4a/4b/4c 是独立的 `if` 而不是 `else if`，所以同一周期可实际完成
正常→停止→故障保持三次尝试；接口不得合并为单命令返回。

## 六、新增观察字段

`run1.jsonl`/`run2.jsonl` 保持冻结 schema 不变；每个场景另写
`observe1.jsonl`/`observe2.jsonl`。观察记录包含完整周期记录的嵌套副本
（`base`）以及：

- `current_goal_id`、`current_execution_generation`、`current_request_sequence`；
- `filter_committed`：本周期滤波成功并保留的补偿力；
- `admittance_candidate_prepared`；
- `joints`：逐关节有效标志与完整数值：
  - 名义参考 `nominal_source`（0 无、1 轨迹采样、2 末端名义终点）和
    position/velocity/acceleration；
  - 导纳候选 position/velocity/acceleration；
  - 最近一次接受命令 position/velocity/acceleration，以及是否本周期写入；
  - 正式命令历史 position/velocity 及两者有效标志；
- `checks`：每次 `write_checked_command` 尝试的完整命令 position/velocity/
  acceleration、`accepted`、接口是否调用/接受、原因、状态、约束、关节、
  分量、误差、阈值及允许/剩余空间。

`ExecutionTrace` 新增 `nominal_source`，用于区分末端等待的固定名义终点
和“复用了上一采样值”；不写入 `run1/run2`。

## 七、验证结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/step09a_portable
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/step09a_ros
JTAC_JOBS=8 bash tools/verify_replay.sh \
  .artifacts/step09a_ros/build .artifacts/step09a_ros/install \
  .artifacts/step09a_replay
python3 tools/compare_replay.py .artifacts/step09a_replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay --require-all
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 10 个程序、179 用例全部通过；隔离审计通过 |
| ROS gtest | 507 用例（admittance 260 + moon 247），0 失败 |
| colcon 汇总 | 529 tests（507 gtest + 22 CTest 包装），0 errors/failures/skipped |
| `test_moon_jtac_controller` | 114/114 通过（新增 1 个观察用例） |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条周期记录一致 |
| 观察流确定性 | 同场景两次运行逐字节一致 |
| 控制器零分配用例 | 通过（生产 RT 路径未增加记录/分配） |

**关于用例总数**：本次使用全新构建目录 `.artifacts/step09a_ros`。此前记录中的
558 个 gtest 来自复用旧构建目录，其中残留了已从 CMake 删除的
`test_moon_jtac_trajectory_layers` 目标。全新构建实际为 507 个 gtest；
轨迹覆盖由 `test_moon_jtac_trajectory_pure`（47）和
`test_moon_jtac_trajectory_ros`（8）提供，没有删除夹具或降低覆盖。

## 八、边界与记录

- 未搬移任何执行逻辑；`update()` 的顺序、原因优先级和写入尝试保持不变。
- 生产代码只增加：`write_checked_command` 的 `virtual` 限定（测试观察用）和
  `ExecutionTrace::nominal_source`（诊断用）。二者都不分配、不改变控制结果。
- 录制只在测试子类开启 `replay_capture_` 且设置 `JTAC_REPLAY_DIR` 时发生，
  写文件在 `update()` 返回后；生产实时路径不写文件、不分配。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`，回放场景计数见 `replay_summary.json`。

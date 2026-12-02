# 第 9 步拆分 9.11：迁移周期入口与待执行请求处理

- 状态：**完成（周期入口与 pending/cancel 处理迁入核心）**。
- 起始提交：`4c7509e`（9.10 目标结案与 Hold/Fault 转换）。
- 本提交不改变控制周期流水线的来源选择、写入、提交与结果发送。

## 一、迁移内容

`update()` 开头按固定三段迁入 `JtacCore`：

1. `begin_cycle(time_ns, dt, trace)`
   - 记录诊断采样时间；清除本周期 FT/力新鲜标志；
   - 填写 `trace.execution_state` 与当前目标身份；
   - 校验周期；非法周期返回 `InvalidPeriod`，`trace` 带 `PeriodAnomaly`。
2. `ingest_cycle_feedback(feedback, dt, trace)`
   - 调用既有 `ingest_joint_feedback()`，填写速度来源与 `actual_velocity0`；
   - 失败时用“停止未确认”结案当前目标（原始原因 `FeedbackStale`，
     停止失败 `StopNotAvailable`），不启动停止运行，返回
     `FeedbackUnavailable`。
3. `process_pending_requests(pending, cancel, exit_requested, now_seconds, trace)`
   - 发布接管快照并建立初始保持基准；
   - 处理纯 `PendingGoal` / `PendingCancel`：身份与序号校验、exit 拒绝、
     启动前取消、未来/过期判断、起点与参数版本二次复核、导纳
     `reset_for_hold()`、启动时重建命令历史基准并清空旧停止运行状态；
   - 结束时填写本周期诊断身份（当前目标优先，等待启动目标次之）。

`RealtimeBuffer` 仍留在 ROS 层。`update()` 保留一个 `RtSlotGuard`，先登记
当前槽位，读取 pending 前登记 pending 槽位，作用域覆盖整个 `update()`；
核心入口方法不参与槽位登记，也不会提前退出登记。

## 二、验收对照

- [x] 未来目标继续保持、不提前消费：核心测试传入未来
      `start_time_ns`，断言 `last_consumed_request_ == 0`、槽位仍 Active、
      状态仍 Hold，trace 仍记录目标身份。
- [x] 过期目标按原规则拒绝：核心测试断言只消费一次并结案 Aborted /
      `OldHeaderTimestamp`，不进入执行、不占据当前槽位。
- [x] 启动前取消不产生轨迹运动：核心测试断言目标直接 Cancelled、
      `current_goal_slot_` 仍无效、`current_trajectory_slot_ == 0`、状态 Hold。
- [x] 旧 pending、旧 cancel 不影响新目标：序号不匹配的 pending 只消费；
      身份不匹配的取消不取消目标、不消费新请求；当前目标保持 Active。
- [x] 非法周期不推进时间和状态：核心测试断言状态机序号、命令历史序号
      不变，trace 为 `PeriodAnomaly`；ROS 集成测试断言目标仍活动。
- [x] 反馈失效时不使用旧反馈生成停止命令：核心测试断言目标按
      `FeedbackStale`/`StopNotAvailable` 结案、`stop_runtime_` 未激活、
      命令历史与最后命令不变。
- [x] 所有提前返回路径均正确退出访问登记：新增集成测试
      `early_return_paths_release_rt_slot_registration` 验证非法周期与反馈
      失效返回后槽位访问计数为 0；原有
      `pending_goal_slot_is_registered_before_context_access`、
      `newly_taken_over_goal_is_registered_in_first_update` 仍通过。

## 三、验证结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/portable
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/ros
JTAC_JOBS=8 bash tools/verify_replay.sh
python3 tools/compare_replay.py .artifacts/replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay --require-all
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 11 程序、209 用例通过；隔离审计通过 |
| ROS gtest | 545 用例（admittance 260 + moon 285），0 失败 |
| colcon 汇总 | 620 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 四、边界

- 未改变 `update()` 后续的来源选择、候选生成、最终检查、写入与结果发送。
- 未改变 pending/cancel 的消费序号、过期阈值或取消身份匹配规则。
- 未改变成功结案前的目标/收尾条件复核与保持基准逻辑。
- 没有新增实时分配：入口只使用预分配缓冲、账本与状态机。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

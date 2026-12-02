# 第 9 步拆分 9.10：迁移目标结案与 Hold/Fault 转换

- 状态：**完成（结案与状态转换迁入核心）**。
- 起始提交：`ce707b5`（9.9 停止提交与反馈确认）。
- 本提交不改变成功复核、保持基准建立、结果发送或退出请求流程。

## 一、迁移内容

`JtacCore` 新增以下唯一实现：

- `finish_goal(outcome, reason, detail)`：把当前槽位从 Active 提交为
  ResultReady，释放运动输出权并清空当前槽位；`goal_active_` 置 false。
  结果继续占用原槽位，直到非实时侧按领取凭据确认。
- `finish_goal_with_stop_failure(task_reason, stop_reason, stop_detail)`：
  原始任务原因与停止失败原因分别写入目标上下文，终态固定 Aborted、
  `stop_unconfirmed=true`；没有活动槽位时返回 false 且不修改任何状态。
- `return_to_hold()`：按 `StopRequested → StopCommandReady →
  StopProfileComplete → StopConfirmed` 的既定序列把状态机推进到
  Hold/Confirmed；不使用 final/Hold 标签代替多周期停止确认。

控制器保留 `finish_goal_with_stop_failure()` 与 `return_to_hold()` 薄包装，
只同步 `exit_requested_` 的对外退出阶段；`finish_goal()` 调用点直接委托核心。

## 二、保持不变的行为

- 成功结案前的目标/收尾条件复核仍在 `update()` 的原位置执行；建立保持
  基准失败时结果从 Succeeded 改为 Aborted，不报告成功。
- 结果决定后槽位立即变为 ResultReady，不再持有运动输出权；新目标可以先
  入账，旧结果按槽位独立发送。
- 结果槽位与领取凭据语义不变：`take_ready()` 分配新序号，旧凭据失效，
  `acknowledge_result()` 才回收槽位。
- Hold 保持基准取 `hold_positions_`；Fault 保持基准取
  `last_written_positions_`，避免停止失败后位置回跳。
- 新目标启动前仍执行 `reset_stop_runtime()`、命令历史基准重建和导纳
  `reset_for_hold()`，不继承旧目标的停止确认、停止原因或积分基准。

## 三、验收对照

- [x] 成功、取消、停止失败各自仅产生一次终态：核心测试断言重复
      `finish_goal()` 不覆盖已决定结果、无活动槽位时
      `finish_goal_with_stop_failure()` 返回 false；集成用例
      `cancel_at_speed_stops_multiple_cycles_before_result`、
      `stop_generation_failure_emits_diagnostic_without_rt_log` 通过。
- [x] Hold 基准和故障保持基准来源正确：`hold_positions_` /
      `last_written_positions_` 来源未变；既有保持/故障保持用例与回放
      `stop_write_failure`、`write_failure_same_cycle_stop` 一致。
- [x] 新目标不继承旧目标停止状态或积分基准：核心测试验证结案后新目标可
      在同一核心入账且旧结果独立保留；集成用例
      `new_goal_accepted_after_old_finish_before_result_delivery`、
      `new_goal_starts_at_tau_zero_while_old_result_pending` 通过。
- [x] 已修复的结果保留和旧凭据测试全部通过：`result_is_retained_when_handle_not_ready`、
      `deactivate_retains_unsent_result_and_pending_cleanup`、
      `ledger_reset_waits_for_realtime_access` 等目标管理纯测试与集成测试
      全部通过；核心测试额外断言旧 `ResultReceipt` 确认后失效。

## 四、验证结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/portable
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/ros
JTAC_JOBS=8 bash tools/verify_replay.sh
python3 tools/compare_replay.py .artifacts/replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay --require-all
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 11 程序、202 用例通过；隔离审计通过 |
| ROS gtest | 537 用例（admittance 260 + moon 277），0 失败 |
| colcon 汇总 | 612 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 五、边界

- 未改变成功复核、保持基准建立、停止确认或结果发送顺序。
- 未改变 `update()` 中 Fault 转换与超时结案路径。
- 没有新增实时分配：结案只写核心账本上下文与原子标志。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

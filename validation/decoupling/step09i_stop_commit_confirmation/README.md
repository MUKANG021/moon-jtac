# 第 9 步拆分 9.9：迁移停止提交与反馈确认

- 状态：**完成（停止提交与反馈确认迁入核心）**。
- 起始提交：`cf4bbbb`（9.8b 停止候选生成）。
- 本提交不改变停止超时、结果结案或命令写入顺序。

## 一、迁移内容

`JtacCore` 新增以下唯一实现：

- `commit_stop_candidate()`：只有候选已生成时才能提交；写入成功后把候选
  `StopState` 提交为正式状态。曲线最后一条命令提交时锁存
  `command_complete`、`endpoint_valid` 和停止终点（取 `last_written_positions_`），
  并清零反馈确认窗口。失败不部分提交。
- `confirm_stop_feedback(dt, detail)`：要求命令侧已完成且终点有效；用实际
  反馈速度、终点位置误差和停止跟随误差逐关节比较，连续满足
  `stop_settle_duration` 后才置 `confirmed`。速度来源不可用、缓冲尺寸不符或
  非有限反馈按 `InvalidInput`/`InputError` 处理，不用零速度替代；任一关节
  越界都重置确认窗口。

控制器删除重复方法，`update()` 在写入成功后调用核心提交，并在停止来源中
调用核心确认。

## 二、四个停止阶段的边界

| 阶段 | 唯一状态 | 未发生时的行为 |
|---|---|---|
| 候选已生成 | `stop_candidate_ready_`、候选缓冲/候选状态 | `commit_stop_candidate()` 返回 false，正式状态不动 |
| 命令已接受 | `stop_state_` 推进、候选就绪清零 | 写入失败不调用提交，本周期正式状态不前进 |
| 曲线已结束 | `command_complete`、`endpoint_valid`、停止终点锁存 | 未完成时 `confirm_stop_feedback()` 只清零窗口，不确认 |
| 反馈已确认 | `feedback_settled`、连续窗口、`confirmed` | 反馈运动则继续等待；超时由 `update()` 原规则进入 Fault |

## 三、验收对照

- [x] 写入失败不提交停止候选：提交只在 `write_ok` 分支调用；核心测试
      验证没有候选时 `commit_stop_candidate()` 返回 false 且正式状态不变；
      回放 `stop_write_failure`、`write_failure_same_cycle_stop` 一致。
- [x] 成功写入后才推进停止状态：核心测试逐周期“生成→模拟写入→提交”，
      断言提交前正式 `elapsed_time` 不变、提交后恰好前进一个 `dt`。
- [x] 曲线结束但反馈仍运动时继续等待或按原规则超时：核心测试在确认窗口
      中途把速度设为超限，确认返回 false、窗口清零、原因
      `StopConfirmationTimeout`；`update()` 的超时累计未改动，既有
      `stop_confirmation_timeout_enters_fault_without_result` 与回放
      `stop_confirmation_timeout` 通过。
- [x] 停止超时不能报告正常取消完成：超时路径仍由原代码进入 Fault 并按
      “停止未确认”结案，既有集成用例通过（fault、`stop_unconfirmed`）。
- [x] 速度不可用、反馈越界和连续确认窗口保持原语义：
  - 速度来源 `Unavailable` → `InvalidInput`/`InputError`，不清零冒充确认；
  - 非有限反馈记录关节并拒绝；
  - 终点位置/速度越界 → `StopConfirmationTimeout`/`NotReady`，携带
    joint/value/limit；
  - 跟随误差越界 → `StopFollowingError`/`ConstraintViolation`；
  - 窗口必须连续累计，任一越界都从零重新计时。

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
| 普通 CMake | 11 程序、199 用例通过；隔离审计通过 |
| ROS gtest | 534 用例（admittance 260 + moon 274），0 失败 |
| colcon 汇总 | 609 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 五、边界

- 未改变停止超时阈值、超时后的 Fault 转换、结果结案或最终反馈采集顺序。
- 未改变正常完成在停止确认后再次核对目标/收尾条件的逻辑。
- 没有新增实时分配：确认过程只使用核心预分配缓冲和标量。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

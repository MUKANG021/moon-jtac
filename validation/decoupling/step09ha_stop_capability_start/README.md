# 第 9 步拆分 9.8a：迁移停止能力与停止启动

- 状态：**完成（能力判断与启动迁入核心）**。
- 起始提交：`e98c98c`（9.7c 终点候选准备）。
- 本提交不改变停止候选生成、停止结果确认或命令写入顺序。

## 一、迁移内容

`JtacCore` 新增以下唯一实现：

- `stop_capability_available(detail)`：停止参数数组、最后一次成功写入的命令
  历史（位置与差分速度均有效）和已配置的 `StopGenerator` 必须同时可用；
  失败只报告 `StopNotAvailable`/`NotReady`，不改状态机或运行状态。
- `start_controlled_stop(outcome, task_reason, task_detail, failure_detail)`：
  只允许从 Running 启动新停止；可行时进入 Stopping/Requested、分配新的
  `stop_id` 并保存首次任务结果；不可行时状态机进入 Fault，保留原故障语义。
- `start_stop_profile(detail)`：从命令历史建立 `StopGenerator` 计划，写入
  初始 `StopState`；不推进正式停止状态、不生成命令。初始速度为零时曲线已在
  起点完成，终点锁存为最后一条已写命令。

控制器删除这些重复方法，`update()` 与停止候选入口直接委托核心。

## 二、验收对照

- [x] 停止初值来自已接受命令历史：核心测试断言停止目标由历史位置/速度
      计算（`0.1 + 0.3²/2`、`0.2 - 0.2²/2`），不读取当前反馈。
- [x] 首次停止原因保存、后续取消不覆盖：第二次 `start_controlled_stop()`
      返回 `ExecutionNotReady`，`stop_id`、`outcome`、`task_reason` 均不变。
- [x] 停止参数与目标关联版本一致：停止参数在目标活动期间由 ROS 参数边界
      延迟应用，既有 `stop_parameter_update_is_deferred_until_idle` 用例通过；
      核心只读取该快照。
- [x] 停止能力不足保留原故障语义：历史速度失效时返回
      `StopNotAvailable`/`NotReady`，状态机进入 Fault/Failed，且不启动
      `StopRuntime`。
- [x] 能力不足不产生半成品：失败路径只填 `detail`，不修改状态机或运行状态。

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
| 普通 CMake | 11 程序、191 用例通过；隔离审计通过 |
| ROS gtest | 526 用例（admittance 260 + moon 266），0 失败 |
| colcon 汇总 | 601 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 四、边界

- 未改变 `update()` 中各退出路径调用停止的时机、状态机事件或结果结案顺序。
- 未改变停止候选生成、提交、反馈确认和命令写入流程（下一步迁移）。
- 没有新增实时分配：新增参数均为栈上 POD/引用。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

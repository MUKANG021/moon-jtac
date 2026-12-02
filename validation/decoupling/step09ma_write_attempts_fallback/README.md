# 第 9 步拆分 9.13a：迁移写入尝试与失败回退

- 状态：**完成（尝试链迁入核心）**。
- 起始提交：`1eb8ba0`（9.12 输出来源与优先级）。
- 本提交只迁移“尝试与回退”；写后提交、停止阶段推进与结案留给 9.13b。

## 一、迁移内容

`JtacCore::execute_write_attempts()` 承载原 `update()` 的连续尝试链：

```
正常候选尝试
→ 失败：丢弃未提交的轨迹/导纳候选，同周期发起停止
→ 停止候选尝试
→ 停止写入失败或停止候选提交失败：进入故障保持
→ 保持/故障命令尝试
```

- 四个分支保持原来的连续 `if`，**没有**改成互斥 `else if`。
- 只有命令出口接受后，停止候选才调用 `commit_stop_candidate()`。
- 命令出口通过 `CycleWriteHook` 调用宿主既有 `write_checked_command`；
  “候选拒绝”诊断事件通过 `CycleEventHook` 在停止候选推进前同步发出。
- ROS 保留虚拟出口、接口写入与 trace 队列；尝试顺序只有核心一份实现。

## 二、验收对照（本提交覆盖的矩阵行）

| 尝试序列 | 实际检查 |
|---|---|
| 正常接受 | 出口调用 1 次；来源 Trajectory；`write_ok` 与候选写入标记正确 |
| 正常拒绝→停止接受 | 调用 2 次；正常候选未提交；第二段命令为历史减速曲线；停止候选已提交（`elapsed` 前进一个 `dt`） |
| 正常拒绝→停止拒绝→故障保持接受 | 调用 3 次；任务原因 `NumericalFailure` 与停止失败原因 `StopNotAvailable` 分别保留；第三段命令来自最后成功写入 |
| 全部拒绝 | 调用 3 次；`write_ok=false`；正式历史与最后写入位置保持原值，不虚构成功 |
| 停止写入接受→停止状态提交失败 | 调用 3 次；停止命令已被接受并更新最后写入位置；故障保持从该命令衔接；提交失败按 `StopNotAvailable` 记录 |
| FT 失败发生在候选前 | 决策已请求停止；写入尝试只有停止命令 1 次，`candidate_write_attempted=false` |

命令出口调用次数、每次命令内容、正式历史与停止状态由 `ScriptedWriteAttempts`
逐次核对；终态原因与结果事件在 9.13b 迁移时继续核对。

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
| 普通 CMake | 11 程序、218 用例通过；隔离审计通过 |
| ROS gtest | 554 用例（admittance 260 + moon 294），0 失败 |
| colcon 汇总 | 629 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 四、边界

- 未改变写后提交、停止阶段推进、确认与结果结案（9.13b）。
- 未改变最终命令检查、出口接受语义或失败原因枚举。
- 命令已接受时的实际写入记录保留；提交失败不抹掉该记录。
- 没有新增实时分配：钩子、scratch 与候选缓冲均为栈上或预分配。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

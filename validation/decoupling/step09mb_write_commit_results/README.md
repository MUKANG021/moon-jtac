# 第 9 步拆分 9.13b：迁移写后提交与结案

- 状态：**完成（写后提交、停止阶段推进与结案迁入核心）**。
- 起始提交：`75b2182`（9.13a 写入尝试与回退）。
- 本提交不改变尝试顺序、最终命令检查或命令出口语义。

## 一、迁移内容

`JtacCore::complete_cycle()` 承载写入被接受后的唯一提交/结案路径：

- 轨迹时间提交与首采样标记；
- 导纳候选提交（`commit_candidate()`）；
- 到达 tau=T 时固定名义终点并切换到末端等待；
- 停止阶段推进：`StopCommandReady` → `StopProfileComplete` →
  `confirm_stop_feedback()` → `StopConfirmed`，含停止超时转 Fault；
- 目标结案、结果原因与 final 快照回调；
- 终端写入失败路径：按“停止未确认”结案，返回 `CommandWriteFailed`。

`CycleCompletion` 向控制器返回 `Ok`/`CommandWriteFailed` 与退出状态
`None`/`Stopped`/`Fault`；ROS 只同步 `exit_requested_` 对应的退出阶段。

## 二、关键不变量

- 命令已被接受后，后续内部提交失败不能抹掉这次实际输出：正式历史与最后
  写入位置保留接受结果；停止候选提交失败按 `StopNotAvailable` 记录并进入
  Fault，故障保持从实际写入的命令衔接。
- 成功结案前仍执行原有的目标/收尾条件复核；`establish_hold_baseline()`
  失败时结果从 Succeeded 改为 Aborted，不报告成功。
- 停止未确认（反馈运动或超时）只能按“停止未确认”结案，不能把取消报告为
  正常完成。
- 失败返回路径保持原有 trace 字段集合，不额外填充成功周期才有的字段。

## 三、验收矩阵（9.13 整体）

| 尝试序列 | 检查结果 |
|---|---|
| 正常接受 | tau 0.5/段 1 提交；导纳积分提交 1 次；首采样标记与观察快照正确 |
| 正常拒绝→停止接受 | tau/段保持 0；导纳提交 0 次；停止历史为减速曲线；停止阶段推进到 Generated |
| 正常拒绝→停止拒绝→故障保持接受 | 任务原因 `NumericalFailure` 与停止失败原因 `StopNotAvailable` 分开保存；故障保持取最后写入命令 |
| 全部拒绝 | `CommandWriteFailed`；目标 Aborted/停止未确认；正式历史不虚构 |
| 停止写入接受→停止状态提交失败 | 最后写入位置保留被接受的停止命令；结果按停止失败结案；退出状态 Fault |
| FT 失败发生在候选前 | 只有停止命令被尝试，`candidate_write_attempted=false` |
| 停止确认成功 | 目标 Succeeded 仅一次；状态 Hold/Confirmed；final 快照 Result |
| 保持基准建立失败 | 结果由 Succeeded 降为 Aborted/ExecutionNotReady |
| 停止超时 | Aborted，原始原因 Cancel，停止失败 `StopConfirmationTimeout`，`stop_unconfirmed=true` |

命令出口调用次数、每次命令内容、正式历史、停止状态与终态原因均由
`ScriptedWriteAttempts` 与账本断言逐项核对。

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
| 普通 CMake | 11 程序、224 用例通过；隔离审计通过 |
| ROS gtest | 560 用例（admittance 260 + moon 300），0 失败 |
| colcon 汇总 | 635 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 五、边界

- 未改变命令出口、最终检查、停止生成或结果发送流程。
- 未改变 trace/观察字段集合；失败路径不新增成功周期字段。
- 没有新增实时分配：结案只使用核心预分配缓冲与钩子。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

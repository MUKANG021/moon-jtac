# 第 9 步拆分 9.8b：迁移停止候选生成

- 状态：**完成（停止候选生成迁入核心）**。
- 起始提交：`a02c14f`（9.8a 停止能力与启动）。
- 本提交不改变停止候选的提交、反馈确认或命令写入顺序。

## 一、迁移内容

`JtacCore::prepare_stop_candidate(dt, detail)`：

- 要求 `StopRuntime` 已激活且候选输出缓冲尺寸与关节数一致；
- 首次生成（状态机阶段 `Requested`）调用 `start_stop_profile()` 建立计划，
  之后只读正式 `StopState`；
- 用最后成功写入的命令历史、停止参数和减速度调用唯一一份
  `StopGenerator::step()`，候选写入核心 `stop_positions_` /
  `stop_velocities_` / `stop_accelerations_` / `stop_target_position_`；
- 只写候选状态 `stop_candidate_state_` / `stop_candidate_complete_` /
  `stop_candidate_ready_`，不修改正式 `stop_state_`、不写命令；
- 失败原因映射（`StopNotAvailable`、`BrakeInfeasible`、`NumericalFailure`）
  唯一保留在核心。

控制器删除该重复方法，`update()` 的停止来源直接调用核心。

## 二、验收对照

- [x] 停止初值连续、无位置/速度回跳：核心测试断言第一次候选
      `q_next = q + v_next*dt`、`v_next = v - b*dt`，且位置不超过匀速外推点。
- [x] 连续生成候选但不提交时正式停止状态不推进：连续两次生成得到相同候选，
      `stop_state_.elapsed_time` 保持 0、`complete` 保持 false；即使阶段被
      外部推进到 `Generated`，生成仍只读正式状态。
- [x] 停止生成失败的原因、状态和输出选择一致：
  - 候选缓冲尺寸失效 → `StopNotAvailable`/`NotReady`；
  - 停止目标越界 → `BrakeInfeasible`/`ConstraintViolation`/`CommandPosition`；
  - `dt <= 0` → `NumericalFailure`/`InputError`；
  - 三种失败都不置 `stop_candidate_ready_`，`update()` 仍按原路径
    `enter_fault_for_stop()` 结案。
- [x] 运动中取消、超限、参数变化、候选失败进入原停止路径：回放
      `nonzero_velocity_cancel`、`brake_infeasible`、`parameter_version_mismatch`、
      `candidate_limit`、`stop_write_failure`、`write_failure_same_cycle_stop`
      逐条一致。
- [x] 候选生成与正式停止状态分离：生成只写候选，`commit_stop_candidate()`
      仍是唯一提交入口。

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
| 普通 CMake | 11 程序、194 用例通过；隔离审计通过 |
| ROS gtest | 529 用例（admittance 260 + moon 269），0 失败 |
| colcon 汇总 | 604 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 四、边界

- 未改变停止候选→最终检查→写入→提交的顺序，也未改变停止失败回退。
- `commit_stop_candidate()`、反馈确认与结果结案仍留在控制器，留待后续迁移。
- 没有新增实时分配：生成器与候选缓冲均为核心预分配。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

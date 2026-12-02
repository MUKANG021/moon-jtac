# 第 9 步最终放行：完整无 ROS 验收、双入口对照与性能

- 状态：**完成（第 9 步核心循环在无 ROS 构建中运行，ROS 入口仍通过既有验收）**。
- 起始提交：`4bde798`（9.14 核心周期入口组装）。

## 一、功能验收

普通 CMake（`standalone/`）构建纯核心完整循环，不初始化 ROS：

| 场景 | 测试 | 实际结果 |
|---|---|---|
| 正常执行 + 末端等待 + 停止确认 + 恢复 | `JtacCoreFullLoopTest.normal_goal_with_real_admittance_runtime` | Succeeded；导纳 prepare/commit > 0；非零修正 |
| 取消 | `JtacCoreFullLoopTest.cancel_goal_reaches_stopped_cancelled` | Cancelled；经过 Stopping 后 Hold |
| 故障 + 恢复 | `JtacCoreFullLoopTest.fault_then_recovery_reaches_success` | 首次 Aborted/NumericalFailure；第二次 Succeeded |
| 双实例交错 | `JtacCoreFullLoopTest.two_instances_interleave_without_shared_state` | 两个独立目标均成功，命令与状态互不影响 |
| 真实导纳运行 | `JtacCoreFullLoopTest.normal_goal_with_real_admittance_runtime` | 使用真实 `AdmittanceRuntime`（滤波系数 0.5），覆盖滤波、积分与 commit |

纯命令出口为 `CountingSink`（实现 `CommandSink`）；纯运动学为
`SimpleKinematics`（实现 `KinematicsModel`）。

## 二、双入口对照

`MoonJtacControllerTest.pure_core_and_ros_entry_produce_same_cancel_sequence`
使用同一组规范化输入（起点 `{0.1,0.2}`、轨迹 `+0.4/2 s`、反馈跟随命令、
取消周期 20），分别驱动：

1. 纯 `JtacCore::update()`（harness + 纯 sink）；
2. ROS `MoonJtacController::update()`（假硬件 + 既有 Action 夹具）。

从首次进入 Stopping 的周期开始对齐，比较逐周期：执行状态、停止阶段、
输出来源、写入尝试/接受、提交标记、停止曲线完成、停止确认、正式命令位置
与最终结果。实际结果：对齐后逐周期完全一致，终态均为 Cancelled/Cancel。

## 三、回放与追加场景

- 冻结基线：19 场景、310 条确定性记录逐条一致
  （`--require-all --baseline-only`）。
- 跨进程：22 场景、731 条 `run1` 一致；观察流 22 场景、724 条一致。
- 追加边界场景（单独记录在 `replay_append/`，不覆盖旧基线）：
  - `invalid_period_hold`：非法周期不推进、不写入、不产生结果；
  - `endpoint_wait_timeout`：末端等待超时 → `GoalCompletionTimeout`；
  - `second_goal_after_cancel`：旧结果未发送时新目标可接管并完成。
- 追加场景跨进程比较：3 场景、421 条一致。

## 四、实时性验收

口径：9.1 冻结了“零分配 + 报告 mean/p99/max/超周期”的要求，没有冻结数值
延迟上限；本步在测量前固定保守上限，不因结果调整。地址检查构建与性能
构建分开。

实际测量（Release 普通构建，固定预热 20 周期，同一机器/输入）：

| 度量 | 实际值 | 预设上限 | 结果 |
|---|---|---|---|
| 核心分配（正常+停止+故障+恢复） | 0 | 0 | 通过 |
| 核心 p99 | 1.971 µs | 2 000 µs | 通过 |
| 核心 max | 2.018 µs | 20 000 µs | 通过 |
| 停止段 p99 | 0.509 µs | 2 000 µs | 通过 |
| 完整 ROS update p50 | 0.458 µs | — | 记录 |
| 完整 ROS update p99 | 0.511 µs | 5 000 µs | 通过 |
| 完整 ROS update max | 23.577 µs | 20 000 µs | 通过 |

说明：核心测量在 120 个 Release 周期上完成；故障运行没有周期以 Fault 状态
结束（停止确认后直接回 Hold），因此 `fault_p99` 记为 0，但故障运行的分配
计数同样为 0。地址/UB 检查使用独立 Debug 构建，仅用于正确性与零分配，
不套用上面的 Release 延迟门槛。

## 五、验证结果

```bash
bash tools/verify_portable.sh .artifacts/portable
bash tools/verify_ros.sh .artifacts/ros
bash tools/verify_replay.sh
python3 tools/compare_replay.py .artifacts/replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay \
  --require-all --baseline-only
# 独立 ASAN/UBSAN 构建（不以性能门槛验收）
cmake -S standalone -B .artifacts/asan915 -DCMAKE_BUILD_TYPE=Debug \
  -DBUILD_TESTING=ON \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
cmake --build .artifacts/asan915 -j2 && ctest --test-dir .artifacts/asan915
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 11 程序、233 用例通过；隔离审计通过 |
| ROS gtest | 574 用例（admittance 260 + moon 314），0 失败 |
| colcon 汇总 | 649 tests，0 errors/failures/skipped |
| ASAN + UBSAN | 11/11 程序通过 |
| 冻结回放 | 19 场景、310 条一致 |
| 追加场景回放 | 3 场景、421 条一致 |
| 跨进程回放 | 22 场景、731 条一致 |
| 观察流 | 22 场景、724 条一致 |
| 双入口对照 | 逐周期一致，终态一致 |

已知测试抖动：`AdmittanceControllerTest.publish_status_success` /
`receive_message_and_publish_updated_status` 偶发 1 ms 状态消息等待超时；
完整复跑通过，未修改测试或阈值。该包不属于本步改动范围。

## 六、完成判定

- 核心可以在无 ROS 构建中执行完整控制循环（正常、末端等待、取消、停止、
  故障、恢复），并使用真实导纳运行层覆盖滤波、积分与提交。
- ROS 插件仍通过原有假硬件与 Action/controller_manager 集成验收。
- 包整合、安装导出与独立安装消费者仍按原清单作为后续任务，不在本步宣称
  已完成。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改；追加场景记录在
  `replay_append/`。

## 七、产物路径

- 原始日志：`logs/`（portable、ROS、replay、ASAN/UBSAN、两类耗时、对照）。
- gtest XML 与用例清单：`ros/`、`test_index.tsv`、`ros_results.json`。
- 追加回放语料：`replay_append/<scenario>/{run1,run2}.jsonl`。
- 汇总：`replay_summary.json`。

# 第 9 步拆分 9.14：组装 `JtacCore::update()` 并切换 ROS 入口

- 状态：**完成（核心周期入口组装，ROS 入口切换）**。
- 起始提交：`d17bd49`（9.13b 写后提交与结案）。

## 一、最终接口

```cpp
CycleStatus JtacCore::update(
  const CycleClock & clock, const CycleInput & input, CommandSink & output);
```

`CycleInput` 明确列出宿主借用输入：

- 已读取的 `JointFeedbackSample`；
- 已发布的 `PendingGoal` / `PendingCancel` 纯快照（`RealtimeBuffer` 仍在 ROS）；
- 退出请求、按需 `CycleInputSource`、`ExecutionTrace` 输出槽；
- 采样/写入/事件/结果四个非捕获钩子。

核心内部按固定顺序连接已有方法：`begin_cycle` → `ingest_cycle_feedback` →
`process_pending_requests` → `select_cycle_output` → `execute_write_attempts`
→ `complete_cycle`，并在最后填写 trace 的成功/失败字段。没有第二套输入
估计、滤波、轨迹推进或来源选择。

## 二、ROS 入口只剩职责清单

`MoonJtacController::update()` 现在只做：

1. 配置守卫；2. 转换 `rclcpp::Time`/周期到 `CycleClock`；3. 读取一次关节
反馈；4. 从 `RealtimeBuffer` 读取 pending/cancel 快照并登记槽位访问；
5. 组装 `CycleInput` 与钩子；6. 调用一次 `core_.update()`；7. 映射
`CycleStatus` 到 `controller_interface::return_type`；8. 同步退出状态；
9. 镜像候选并推入 trace；10. 记录整个 ROS 入口耗时（`UpdateTimingGuard`）。

ROS 不再选择轨迹/停止/保持/故障来源，不再直接修改正式命令历史或停止进度。

## 三、验收对照

- [x] 一个 ROS 周期只调用一次核心周期入口：`update()` 中只有一处
      `core_.update(...)`；核心测试逐项断言单次入口只推进一个 `dt`、只写
      一次命令。
- [x] 输入估计、滤波、轨迹时间没有重复推进：停止测试断言
      `stop_runtime_.elapsed == 0.01`（一次入口）；回放 310 条逐条一致。
- [x] ROS 层不再独立选择来源：来源决策只存在于 `select_cycle_output()`；
      控制器不再包含该逻辑。
- [x] ROS 层不再直接修改正式命令历史或停止进度：写入/提交/停止推进只在
      核心；ROS 仅提供出口钩子与退出状态同步。
- [x] 核心异常返回不被误映射为成功：`InvalidPeriod`/`FeedbackUnavailable`
      分别返回对应状态，核心测试断言不写命令、trace 原因正确；ROS 只做
      `return_type_for()` 映射。
- [x] 非法周期不推进状态：核心测试断言状态机序号与命令历史序号不变。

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
| 普通 CMake | 11 程序、228 用例通过；隔离审计通过 |
| ROS gtest | 564 用例（admittance 260 + moon 304），0 失败 |
| colcon 汇总 | 639 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 五、边界与说明

- 关节反馈仍由宿主在调用核心前读取一次；非法周期路径会先读取接口但不
  ingest，不推进任何状态。FT/力/变换仍由核心在原点按需读取。
- 命令写入默认可直接走 `CommandSink`；ROS 提供写钩子以保留既有最终检查
  诊断/回放记录与虚拟出口测试缝，两者语义一致。
- 核心诊断字段 `written_command_*` 随实际接受写入更新，生命周期复位已迁入
  核心；ROS 只读取用于快照输入与 trace。
- `CycleClock` 引入时避免了与核心 `FtFreshnessSample` 的重名：核心结构改名
  为 `FtFreshnessEvidence`，行为不变。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。

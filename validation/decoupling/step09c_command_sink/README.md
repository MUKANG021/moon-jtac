# 第 9 步拆分 9.3：同步命令出口

- 状态：**完成（旧流程已通过纯 CommandSink 写入，检查流程未变）**。
- 起始提交：`9cf5e80`（9.2 纯周期接口）。
- 新增：`command_sink.hpp`、ROS `RosCommandSink`、测试用
  `ScriptedCommandSink`。
- 本步不改变控制决策、检查优先级、命令提交时点或冻结回放记录。

## 一、纯出口契约

`command_sink.hpp`：

- `CommandSink::write(const JointCommandView&) noexcept`；
- `WriteOutcome`：`Accepted`、`Rejected`、`Partial`、`Unknown`；
- `WriteResult`：结果类别、拒绝原因、关节/分量/误差/阈值；
- `Accepted` 只表示本地命令接口完整接受，**不表示机器人已经执行完成**；
  `Partial`/`Unknown` 明确不能按成功处理；
- 同步返回、不抛异常、同一周期可多次调用、不保存输入视图；
- 出口只写本地接口，不推进轨迹、不提交停止阶段、不修改导纳积分。

## 二、ROS 实现与接线

- `RosCommandSink` 把命令视图交给原 `write_joint_positions()` 原语；
  尺寸检查、非有限整体校验和关节顺序映射保持原规则。
- `write_joint_positions()` 的参数从 `std::vector` 改为借用 span，内部逻辑
  不变；只有全部检查通过并写接口成功后才更新最后写入位置。
- `write_checked_command()` 在尺寸、制动可行性、最终命令检查通过后调用
  `command_sink().write(...)`；只有 `Accepted` 才复制命令历史、更新
  `last_commanded_` 和写入序号。
- 出口拒绝仍映射为原有 `WriteFailure` 外部原因，保持冻结回放一致；更细的
  `WriteResult` 保存在诊断字段和观察流中。

## 三、测试命令出口

`test/scripted_command_sink.hpp`：

- 预分配固定容量，按调用次序消费脚本结果；超出脚本默认拒绝；
- 接受的结果可委托真实 ROS 出口执行，保证命令接口和状态提交仍走生产路径；
- 记录每次实际调用的命令、脚本结果和实际结果，不分配内存。

覆盖：

| 场景 | 期望 |
|---|---|
| 第一次拒绝，第二次接受 | 正常候选拒绝→同周期停止写入接受 |
| 第一次拒绝，第二次拒绝，第三次接受 | 正常→停止→故障保持均调用出口，第三次接受 |
| 全部拒绝 | 三次出口均拒绝，本周期按“停止未确认”结案 |

## 四、验收对照

- [x] 正常输出与原接口写入一致：冻结回放 `run1` 19 场景、310 条逐条一致。
- [x] 尺寸、非有限输入拒绝规则一致：直接调用 ROS 出口的用例断言
      `InvalidInput`/`WriteFailure` 且无部分写入。
- [x] 记录每次实际出口调用：观察流 `checks` 新增 `sink_called`、
      `sink_outcome`、`sink_reason`；`interface_called` 继续记录底层接口调用。
- [x] 区分最终检查拒绝与硬件出口拒绝：`sink_called=false` 表示最终检查拒绝，
      `sink_called=true` 且 `interface_called` 依底层结果区分出口拒绝/接口拒绝。
- [x] 多次尝试顺序正确：三种脚本序列用例逐次核对出口调用次数和顺序。
- [x] 出口不更新轨迹、停止状态或导纳积分：提交仍只发生在 `write_checked_command`
      接受后和 `update()` 的后续状态更新中；出口自身只写接口与最后写入位置。

## 五、验证结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/step09c_portable
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/step09c_ros
JTAC_JOBS=8 bash tools/verify_replay.sh \
  .artifacts/step09c_ros/build .artifacts/step09c_ros/install \
  .artifacts/step09c_replay
python3 tools/compare_replay.py .artifacts/step09c_replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay --require-all
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 10 程序、182 用例通过；隔离审计通过 |
| ROS gtest | 516 用例（admittance 260 + moon 256），0 失败 |
| colcon 汇总 | 538 tests，0 errors/failures/skipped |
| `test_moon_jtac_controller` | 120/120 通过 |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 六、边界

- 没有改变 `update()` 的检查顺序、停止回退或目标终态规则。
- 没有新增实时分配：出口结果字段都是定长 POD；测试出口使用固定数组。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

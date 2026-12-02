# 可用性语义修正（第 3 步后续独立提交）

- 状态：**完成**。
- 起始提交：`12790bc`（第 3 步提交）。
- 目的：让 `position_available` / `velocity_available` /
  `acceleration_available` 真正约束消费方，阻断“缓冲有残留数值、字段标记不可用”
  时被误当成有效命令的路径。

## 问题

第 3 步引入纯命令视图后，消费代码仍只根据数组长度和指针判断：

- 候选历史计算不检查 `position_available`，会读取不可用字段的残留值并生成有效候选。
- 最终命令检查不检查可用性标志，会接受缓冲残留值。
- 纯命令转 ROS 无条件复制数组，转换往返把 `000` 变成 `111`。

非 ROS 宿主复用预分配缓冲时，不可用字段不保证已清零，因此必须把标志作为
“字段是否存在”的唯一依据。

## 处理规则

| 字段 | 规则 |
|---|---|
| `position_available=false` | 不读取位置缓冲；候选历史保持无效；最终检查返回 `InvalidInput` / `InputError`。位置是命令的必需字段。 |
| `velocity_available=false` | 最终检查返回 `InvalidInput` / `InputError`。候选差分不读取速度字段，因此该标志只影响最终检查。 |
| `acceleration_available=false` | 最终检查返回 `InvalidInput` / `InputError`。加速度“是否可信”仍由 `reference_acceleration_available` / `command_acceleration_trustworthy` 独立表达，只影响加速度限值检查，不能把缺失字段变成有效命令。 |
| `available=true` 但数组为空 | ROS 转换按输入错误拒绝（`InconsistentAvailability`）。 |
| `available=false` 但数组非空 | 转换时省略该字段，输出空数组；再次 ROS→纯转换仍为不可用，绝不导出残留值。 |
| `last_commanded.position_available=false` | 没有有效命令基准，返回 `ExecutionNotReady`。 |
| `last_commanded` 速度/加速度不可用 | 已写入命令快照不完整，返回 `InvalidInput` / `InputError`。 |

## 修改文件

| 文件 | 变化 |
|---|---|
| `admittance_controller/src/command_history.cpp` | 候选计算在 `position_available=false` 时直接返回；最终检查校验命令与最近命令快照的可用性，不可用时不读取缓冲 |
| `admittance_controller/include/admittance_controller/command_history.hpp` | 写明字段可用性规则，区分“字段存在”与“加速度可信” |
| `moon_jtac_controller/include/moon_jtac_controller/ros_conversions.hpp` | `joint_command_to_ros` 改为返回 `bool` 并输出 `ConversionError`；新增 `InconsistentAvailability` |
| `moon_jtac_controller/src/ros_conversions.cpp` | 按标志导出字段：不可用省略，可用但为空拒绝 |
| `admittance_controller/test/test_execution_common.cpp` | 新增 3 个测试：不可用位置不生成候选/不展开/不改正式历史；不可用 q/v/a 的最终检查；不可用的 `last_commanded` |
| `moon_jtac_controller/test/test_ros_conversions.cpp` | 往返测试适配新签名；新增不可用字段省略与可用但为空拒绝测试 |

## 测试

| 项目 | 结果 |
|---|---|
| 普通 CMake | 5 个程序、68 个用例全部通过；`execution_common` 15/15 |
| ROS gtest 总数 | 422（admittance 245 + moon 177），0 失败 |
| `test_ros_conversions` | 7/7 通过 |
| 跨进程回放 | 19 类场景、310 条确定性记录完全一致 |
| 与第 0 步保存基线比较 | 19 类场景、310 条确定性记录完全一致 |
| 旧导纳包 | 最终重跑 245/245 通过；首次重跑复现 2 个既有 1 ms 等待抖动 |
| JTAC 包 | 177/177 通过 |

已知抖动：首次全量重跑时 `publish_status_success` 与
`receive_message_and_publish_updated_status` 在
`test_admittance_controller.hpp:667` 的 1 ms 消息等待处失败（实际未收到消息）；
立即重跑全部通过。两者共用同一测试辅助，属于既有 K09 类问题，未修改测试或放宽等待。
失败日志见 `logs/ros_flake_run.log`。

新增测试覆盖：

- 位置缓冲为有限值但 `position_available=false`：候选无效、连续关节不展开、
  正式历史的位置/速度/加速度/有效标志/序号均不变。
- q/v/a 任一不可用（缓冲仍有有限值）：最终检查拒绝为输入错误。
- `last_commanded` 位置不可用返回 `ExecutionNotReady`；速度不可用返回输入错误。
- 纯命令三个字段均不可用但数组非空：转 ROS 后字段为空，往返后仍为不可用。
- 仅位置可用时只导出位置，速度和加速度保持不可用。
- 可用但数组为空时转换拒绝，并给出具体字段。

## 行为影响

- 生产控制器通过 ROS 视图适配，标志由数组是否为空生成；内部命令始终写满 q/v/a，
  因此行为不变。第 0 步保存的 19 类回放场景与当前实现逐条一致。
- 修正只影响“标志与缓冲内容不一致”的纯类型调用方，以及转换往返的可用性语义。
- 未修改 `execution_state_machine`、`stop_generator`、`brake_feasibility`、
  `fault_types`、命令历史差分公式或最终检查优先级。

## 记录

- `ros_results.json`、`test_index.tsv`：ROS 全量结果。
- `logs/ros_test.log`、`logs/portable_run.log`：运行日志。
- `logs/replay_cross_process.log`：两次独立进程的回放比较。
- `logs/replay_vs_stored_baseline.log`：当前回放语料与第 0 步保存基线的比较。

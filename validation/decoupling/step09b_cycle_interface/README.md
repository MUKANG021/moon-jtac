# 第 9 步拆分 9.2：纯周期接口与数据所有权

- 状态：**完成（只确定接口/所有权，未迁移执行逻辑）**。
- 起始提交：`e3e760f`（9.1 周期观察字段）。
- 新增纯头文件：`src/moon_jtac_controller/include/moon_jtac_controller/types/cycle_interface.hpp`。
- 本步不改变控制决策、写入顺序或冻结回放记录。

## 一、数据所有权

| 数据 | 所有者及有效期 |
|---|---|
| 关节反馈、FT 元数据、原始力 | 宿主读取；核心在本周期内借用或复制到预分配缓冲 |
| 待执行目标、取消请求 | 宿主交接设施持有；核心消费纯请求快照 |
| 参数版本 | 非实时更新；核心按固定边界读取 |
| 候选、命令历史、停止状态 | 核心持有 |
| 最终反馈、诊断事件 | 核心生成；ROS 非实时侧发送 |
| GoalHandle、ROS 接口句柄 | ROS 封装持有 |

## 二、接口内容

新增 `types/cycle_interface.hpp`：

- **请求快照**：`PendingGoal`、`PendingCancel` 从 ROS 控制器头文件原样迁入，
  字段仍为 `slot / goal_id / execution_generation / request_sequence`。
  ROS 的 `RealtimeBuffer<PendingGoal>`、`RealtimeBuffer<PendingCancel>` 保留；
  请求身份与序号去重语义不变。
- **纯返回状态**：`CycleStatus` 区分 `Ok`、`NotConfigured`、`InvalidPeriod`、
  `FeedbackUnavailable`、`InternalStateMismatch`、`InvalidBuffers`、
  `CommandWriteFailed`。ROS 层通过 `MoonJtacController::return_type_for()`
  唯一映射为 `controller_interface::return_type::OK/ERROR`；所有非 `Ok`
  仍返回 `ERROR`。
- **输入视图**：`JointFeedbackView`、`FtMetadataView`、`WrenchView`、
  `TransformView` 使用指针/`BorrowedSpan` 和定长数组，不拥有容器或字符串。
- **宿主输入适配器**：`CycleInputSource` 只暴露纯读取入口；核心不能访问
  ROS 传感器、TF 或 `controller_interface` 对象。
- **输出视图**：`CycleOutput` 复用现有 `JointCommandView` 和 `FaultDetail`；
  命令缓冲区由核心持有，视图只在同步写入调用期间有效。
- 编译期断言：请求快照、输入视图和输出视图必须保持可平凡复制；防止后续
  无意加入 `std::string`/`std::vector`。

`CycleClock` 保留在 `types/cycle_clock.hpp`，由宿主在周期入口单独传入；
本头不复制时钟字段，也不把其 FT 策略样本与核心的 FT 输入样本混用。

## 三、输入读取时点

- 关节反馈在周期入口读取一次；核心若需跨周期保留，必须复制到配置期
  预分配缓冲，不能保存视图指针。
- FT 有效性元数据、六维力和外部变换保留**按需读取**：仍在原分支完成 FT
  有效性检查后读取，没有为了组装“大输入包”而提前读取。
- 因此检查优先级、`fresh` 的含义和现有命令写入顺序都不变。

## 四、验收对照

- [x] 新头文件在无 ROS 包含路径的 standalone 编译检查中通过。
- [x] 输入视图只借用：测试断言视图指针指向调用方数组，类型无可平凡复制
      之外的拥有成员。
- [x] 周期值构造/填充不分配：新增零分配用例通过。
- [x] 请求身份与去重语义不变：原 goal/ledger 用例全部通过，回放逐条一致。
- [x] `CycleStatus` 到宿主返回码的映射有独立用例：仅 `Ok` 映射 `OK`。

## 五、验证结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/step09b_portable
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/step09b_ros
JTAC_JOBS=8 bash tools/verify_replay.sh \
  .artifacts/step09b_ros/build .artifacts/step09b_ros/install \
  .artifacts/step09b_replay
python3 tools/compare_replay.py .artifacts/step09b_replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay --require-all
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 10 程序、182 用例通过；隔离审计通过 |
| ROS gtest | 512 用例（admittance 260 + moon 252），0 失败 |
| colcon 汇总 | 534 tests，0 errors/failures/skipped |
| `test_moon_jtac_controller` | 116/116 通过 |
| `test_moon_jtac_core_pure` | 26/26 通过（新增 3 个纯接口用例） |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 六、边界

- 只新增纯类型与映射；ROS `update()` 的流水线、检查优先级、写入尝试和
  目标交接行为没有改变。
- 没有新增源文件、库或构建依赖；新头文件由现有纯头编译检查覆盖。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

# 第 4 步：使轨迹校验、采样和容差层无 ROS

- 状态：**完成**。
- 起始提交：`762e3d4`（可用性语义修正提交）。
- 目标：轨迹校验、容差快照和采样形成无 ROS 的纯子模块；ROS Goal 只在
  转换层转换一次，后续验证、容差解析和采样都使用纯请求。

## 主要改动

### 时间值接口

- `TrajectoryTime` 明确 `nanoseconds` 为 `valid=true` 时的唯一权威值；
  `sec/nanosec` 只保留原始编码，用于诊断、错误定位和无效值往返。
- 新增 `TrajectoryTimeKind`、`make_trajectory_time_from_nanoseconds()`、
  `make_trajectory_time_from_parts()`：
  - 由纳秒构造时生成规范 `sec/nanosec`（负时长向负无穷取整）；
  - 由原始编码构造时检查 `nanosec < 1e9`、绝对时间非负；
  - 失败时保留原始编码并置 `valid=false`。
- `trajectory_request_to_ros()` 改为返回 `bool + ConversionError`：
  `valid=true` 时从 `nanoseconds` 生成 ROS 时间；`valid=false` 时原样写回
  原始编码。修复了“只设置纯请求 nanoseconds、反向转换仍为 0”的问题。

### 轨迹校验

- `TrajectoryValidator` 不再包含 `control_msgs`/`trajectory_msgs`；
  - `validate(const TrajectoryRequest &, ...)`：完整请求；
  - `validate(joint_names, points, ...)`：仅轨迹；
  - `validate_tolerances()` 使用纯 `JointToleranceRequest`。
- ROS 时间编码格式校验留在转换层；纯层检查：
  - `time.valid=false` 按字段/点拒绝；
  - 轨迹点时间为负、严格递增、时长上限；
  - 起点/终点、段内位置/速度/加速度极值。
- `effort`、positions/velocities/accelerations 是否提供改用纯字段的
  `*_provided` 标志，避免把缓冲残留当成已提供字段。

### 容差

- `build_tolerance_snapshot()` 接收 `TrajectoryRequest`，移除
  `rclcpp::Duration`；`goal_time_tolerance` 从纯纳秒值转换。
- 四类容差、0/-1/正数覆盖规则、逐关节/统一默认值优先级和来源标记保持不变。
- `GoalContext` 的原始容差改为纯 `JointToleranceRequest`，有效快照仍保存在核心。

### 测试拆分与构建

- 新增无 ROS 的 `moon_jtac_trajectory` 静态库（校验、容差、采样）和
  `moon_jtac_core_types` 静态库（账本、诊断、配置记录、参数快照）。
- `moon_jtac_controller` 共享库改为链接上述纯库。
- `test_trajectory_layers.cpp` 拆分为：
  - `test_trajectory_pure.cpp`：47 个纯测试，不包含任何 ROS 头；
  - `test_trajectory_ros.cpp`：8 个 ROS 对照测试（JTC 插值、结果映射、
    外部变换缓冲、ROS Goal→纯请求对照）。
- `test_ros_conversions` 扩展到 9 个用例，覆盖时间构造与反向转换。
- 普通 CMake 增加 `jtac_portable_trajectory` 和 `test_trajectory_pure`。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 6 个程序、115 个用例全部通过 |
| ROS gtest 总数 | 427（admittance 245 + moon 182），0 失败 |
| 纯轨迹测试 | 47/47 通过 |
| ROS 轨迹对照 | 8/8 通过 |
| `test_ros_conversions` | 9/9 通过 |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步保存基线比较 | 19 类场景、310 条确定性记录逐条一致 |

首次全量运行复现了既有 K09 抖动（`receive_message_and_publish_updated_status`
的 1 ms 消息等待）；立即重跑全部通过，未修改该测试。失败日志见
`logs/ros_flake_run.log`。

## 依赖证据

`deps/pure_trajectory_dependencies.txt` 记录：

- `test_moon_jtac_trajectory_pure` 链接命令只包含 gmock、`moon_jtac_trajectory`、
  `moon_jtac_core_types`、`libadmittance_execution`/`admittance_stop`；
  `ldd` 只列出 libstdc++/libm/libgcc/libc 和纯 `libadmittance_execution.so`。
- 三个轨迹源编译命令不含 `/opt/ros`、`rclcpp`、`trajectory_msgs`、
  `control_msgs`、`joint_trajectory_controller`。
- 纯轨迹头/源没有 ROS `#include`；注释中的 ros2_controllers 语义来源说明不是依赖。

## 对照验收

- [x] 校验通过/失败、错误字段/点/关节、关节重排和段系数保持原断言；
  纯请求与 ROS Goal 转换后的结果逐项一致。
- [x] 单点保持、首点延迟补段、非零末速度拒绝、段内位置/速度极值、
  连续关节展开均有独立用例并通过。
- [x] `sample_into` 使用预分配数组；首点、段边界、终点加速度来源测试保持不变。
- [x] 0/-1 容差、逐关节/全局默认值、正加速度容差拒绝、误差比较对象保持不变。
- [x] 纯测试不链接 `joint_trajectory_controller`；ROS 测试保留 JTC 2.54.1 对照。
- [x] 时间边界覆盖转换层到校验层：点纳秒越界、负点时间、负 stamp、
  负 `goal_time_tolerance`。
- [x] 第 0 步保存的回放语料与当前实现逐条一致。

## 说明

- `moon_jtac_trajectory` 与 `moon_jtac_core_types` 仍是旧包内的过渡目标；
  第 12 步统一迁移包所有权。
- 控制器现在在 `handle_goal`/`handle_accepted` 各转换一次 ROS Goal；
  启动时间戳无效仍映射为 `OLD_HEADER_TIMESTAMP`，其余时间/字段错误由纯校验层定位。
- 未修改状态机、停止生成、制动可行性、命令历史或导纳数值实现。

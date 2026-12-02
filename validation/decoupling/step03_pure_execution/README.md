# 第 3 步：公共执行模块完全无 ROS

- 状态：**完成**。
- 起始提交：`1d7618f`（第 2 步提交）。
- 目标：`execution_state_machine`、`stop_generator`、`brake_feasibility`、
  `fault_types` 与 `command_history` 的公共实现不依赖 ROS 消息类型；
  旧导纳和 JTAC 通过同一份纯接口接入。

## 新增/修改文件

| 文件 | 变化 |
|---|---|
| `admittance_controller/include/admittance_controller/joint_command_types.hpp` | 新增 `BorrowedMutableSpan`、`MutableJointCommandView`、`mutable_view(JointCommand&)`、`view(MutableJointCommandView)` |
| `admittance_controller/include/admittance_controller/command_history.hpp` | 移除 `trajectory_msgs`；差分入口改用 `MutableJointCommandView`，最终检查改用 `JointCommandView`；`FinalCommandCheckContext::last_commanded` 改为持有只读视图 |
| `admittance_controller/src/command_history.cpp` | 差分原地展开与最终检查改为访问视图的指针/长度；计算和拒绝顺序不变 |
| `admittance_controller/include/admittance_controller/command_history_ros.hpp` | 新增 ROS 兼容层，只提供 `JointTrajectoryPoint` 的只读/可写视图适配 |
| `admittance_controller/include/admittance_controller/admittance_controller.hpp` | 旧控制器内部接口改用纯视图 |
| `admittance_controller/src/admittance_controller.cpp` | 调用点用 `view`/`mutable_view` 适配；命令历史和最终检查仍调用同一份公共实现 |
| `admittance_controller/test/test_execution_common.cpp` | 改用纯 `JointCommand`/`CommandHistory` 输入；原行为断言保留，新增空视图、长度不匹配、拒绝不写回测试 |
| `admittance_controller/test/test_admittance_controller.hpp` | 测试辅助通过 ROS 兼容视图调用纯接口 |
| `admittance_controller/CMakeLists.txt` | `admittance_execution` 移除 `trajectory_msgs` 依赖 |
| `standalone/CMakeLists.txt` | 纯执行目标加入 `command_history.cpp`；新增 `execution_common` 可移植测试 |
| `moon_jtac_controller/src/moon_jtac_controller.cpp` | 候选历史与最终检查改用纯视图 |
| `docs/core_contract.md` | 拆分点表注明 ROS 视图适配头 |

没有修改 `execution_state_machine.*`、`stop_generator.*`、`brake_feasibility.*`、
`fault_types.hpp` 的枚举取值、数学实现或状态转移。

## 接口语义

- `JointCommandView` 是只读借用视图；`MutableJointCommandView` 只在同步调用期间
  有效。两者都不拥有数值，核心不保存指针。
- 连续关节的原地展开仍发生在 `compute_candidate_command_history`：
  `command.position` 必须是可写视图；最终检查只接收只读视图。
- `FinalCommandCheckContext::last_commanded` 由 `const JointTrajectoryPoint *`
  改为 `JointCommandView`。默认空视图（`position.data == nullptr`）仍返回
  `ExecutionNotReady`；长度不足仍返回 `InvalidInput`。
- 差分公式、历史有效性传播、候选与正式历史分离、检查优先级均未改变：
  字段有限性 → CommandPosition → CommandVelocity → CommandAcceleration →
  CommandStepPosition → 历史差分速度/加速度/速度阶跃。
- ROS 消息适配只存在于 `command_history_ros.hpp`；纯头
  `command_history.hpp`/`execution_common.hpp` 不再包含任何消息头。

## 依赖验证

`admittance_execution` 的实际构建证据见
`deps/pure_execution_dependencies.txt`：

- `command_history.cpp` 编译命令只有源码 include 目录，没有 `/opt/ros`、
  `rclcpp`、`trajectory_msgs`、`control_msgs`。
- 链接命令只包含自身目标文件和 `libadmittance_stop.a`。
- `ldd libadmittance_execution.so` 只列出 libstdc++/libm/libc/libgcc。
- 纯执行头 grep 上述 ROS 标识符无匹配。
- 普通 CMake（`standalone/`）在无 ROS 环境中编译并运行
  `jtac_portable_execution` 与 `test_execution_common`。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 5 个 CTest 程序、65 个用例，全部通过 |
| 纯执行库隔离审计 | 101 个生成依赖文件通过，无 ROS 路径 |
| ROS gtest 总数 | 417（admittance 242 + moon 175），0 失败 |
| `test_execution_common` | 12/12 通过（原 9 个 + 新增 3 个） |
| `test_execution_state_machine` | 9/9 通过 |
| `test_stop_generator` | 14/14 通过 |
| 旧导纳包 | 242/242 通过，K09 本轮未复现 |
| JTAC 包 | 175/175 通过 |

`test_execution_common` 保留的数值断言包括：位置差 0.01 s 得到 1.0 rad/s、
80.0 rad/s²，连续关节展开值，位置/历史差分速度拒绝，基线未就绪，
位置越界拒绝；新增：

- 空命令视图与长度不足视图不产生有效候选，也不越界写入。
- 最终检查对空 `last_commanded` 返回 `ExecutionNotReady`，对长度不足命令
  返回 `InvalidInput`。
- 候选被拒绝后正式历史与候选历史均未被修改。

## 验收对照

- [x] `execution_state_machine.*`、`stop_generator.*`、`brake_feasibility.*`、
  `fault_types.hpp` 行为未改。
- [x] `command_history.hpp/.cpp` 使用纯命令类型/视图；
  `FinalCommandCheckContext::last_commanded` 已同步。
- [x] 连续关节原地展开使用可写视图；最终检查使用只读视图。
- [x] `compute_candidate_command_history`、`establish_command_history_baseline`、
  `invalidate_command_history`、`copy_command_history`、`check_final_command`
  的计算与优先级保持。
- [x] 旧导纳与 JTAC 调用点均接入纯接口；ROS 兼容适配集中在
  `command_history_ros.hpp`，纯执行头未重新包含消息头。
- [x] `admittance_execution` 移除 `trajectory_msgs`；普通 CMake 可独立编译并测试。
- [x] `test_execution_common.cpp` 改用纯输入，原断言保留。
- [x] 执行状态机、停止生成器、制动可行性用例通过。
- [x] 新增空/长度不匹配视图及候选拒绝不更新正式历史的测试。
- [x] 旧导纳和 JTAC 构建通过，现有命令检查、取消停止测试通过。
- [x] 实际编译/链接依赖不含 ROS（见 `deps/`）。
- [x] 双包保持单向依赖：JTAC → 旧包纯执行库，只编译一份实现。

## 说明与未完成项

- `command_history_ros.hpp` 属于旧包的 ROS 兼容层，仍是过渡结构；第 12 步
  统一迁移所有权时删除或迁入 ROS 封装层。
- `admittance_execution` 是共享库，安装导出仍沿用旧包整体 `export_dependencies`；
  单个 target 已不链接 ROS。完整 ROS-free 声明仍按契约等待源码、传递构建依赖、
  测试和已安装消费者全部就绪。
- 旧导纳包 K09（`receive_message_and_publish_updated_status` 的 1 ms 消息等待）
  本轮全量测试未复现；不修改该测试。
- 未改变任何生产控制行为；本步只替换命令历史的输入表示与视图适配。

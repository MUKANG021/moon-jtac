# 旧包引用清单（第 0 步基线）

- 基线分支：`codex/jtac-core-decoupling`
- 基线提交：`346f3ee660b438af520374751a4231213f2c8232`
- `src` 树：`fb735ffe7dd4ef21c09d73198b4d576ea3d090d0`
- 统计范围：`src/`、`standalone/`、`tools/`；不把 `.artifacts/`、`log/`、历史文档中的说明当作代码依赖。

本清单区分五类引用。合并包时不能对 `admittance_controller` 做全局文本替换：包依赖、C++ 头/命名空间需要迁移；插件 ID 和参数前缀属于外部兼容契约，必须保留。

## 1. 包与构建依赖（合并时必须处理）

| 位置 | 内容 | 处理类别 |
|---|---|---|
| `src/moon_jtac_controller/package.xml:13` | `<depend>admittance_controller</depend>` | 包依赖 |
| `src/moon_jtac_controller/package.xml:6` | 描述中说明保留旧包 | 文档，可更新 |
| `src/moon_jtac_controller/CMakeLists.txt:9` | `THIS_PACKAGE_INCLUDE_DEPENDS` 含 `admittance_controller` | 构建依赖 |
| `src/moon_jtac_controller/CMakeLists.txt:93` | 链接 `admittance_controller::admittance_execution` | 构建目标 |
| `src/moon_jtac_controller/CMakeLists.txt:95` | 链接 `admittance_controller::admittance_controller`（复用 AdmittanceRule 的 ROS 实现） | 构建目标，需拆成纯运行模块 |
| `tools/verify_ros.sh:22-23,41` | 同时构建/测试两个包并 `--allow-overriding admittance_controller` | 验收脚本 |
| `tools/verify_ros.sh:32` | 校验两个包的安装来源 | 验收脚本 |
| `standalone/CMakeLists.txt:5` | 直接引用 `../src/admittance_controller` 源码目录 | 源码位置，不是包依赖 |

旧包导出的构建目标（`src/admittance_controller/CMakeLists.txt`）：

- `admittance_core`（静态，Eigen-only）
- `admittance_stop`（静态，纯 C++）
- `admittance_execution`（共享；`trajectory_msgs` 公共依赖）
- `admittance_controller`（共享，ROS 插件）
- `admittance_controller_parameters`（generate_parameter_library 生成）
- 以上经 `export_admittance_controller` 导出。

依赖方向：`moon_jtac_controller -> admittance_controller`，仓库内没有反向依赖。

## 2. C++ 头文件与命名空间依赖（合并时必须迁移）

`src/moon_jtac_controller` 直接包含旧包头文件 12 处：

| 文件 | 包含 |
|---|---|
| `include/.../admittance_input.hpp:24` | `admittance_controller/fault_types.hpp` |
| `include/.../goal_context.hpp:25` | `admittance_controller/fault_types.hpp` |
| `include/.../result_mapping.hpp:20` | `admittance_controller/fault_types.hpp` |
| `include/.../trajectory_tolerances.hpp:30` | `admittance_controller/fault_types.hpp` |
| `include/.../moon_jtac_controller.hpp:30-32` | `command_history.hpp`、`execution_state_machine.hpp`、`stop_generator.hpp` |
| `src/admittance_input.cpp:22` | `admittance_rule_impl.hpp` |
| `src/feedback_snapshot.cpp:21` | `execution_state_machine.hpp` |
| `src/moon_jtac_controller.cpp:19` | `brake_feasibility.hpp` |
| `test/test_trajectory_layers.cpp:29-30` | `brake_feasibility.hpp`、`execution_state_machine.hpp` |

`admittance_controller::` 命名空间在 `src/moon_jtac_controller` 中的使用（文件:次数）：

```text
include/admittance_input.hpp:3          include/execution_trace.hpp:3
include/feedback_snapshot.hpp:3        include/goal_context.hpp:14
include/goal_ledger.hpp:3              include/moon_jtac_controller.hpp:35
include/result_mapping.hpp:2           include/trajectory_tolerances.hpp:5
src/admittance_input.cpp:13            src/feedback_snapshot.cpp:13
src/goal_ledger.cpp:3                  src/moon_jtac_controller.cpp:297
src/result_mapping.cpp:42              src/trajectory_tolerances.cpp:9
test/test_moon_jtac_controller.cpp:180 test/test_trajectory_layers.cpp:50
```

旧包头文件按实际包含关系分类：

| 头文件 | 现状 | 目标归属 |
|---|---|---|
| `admittance_core.hpp` | 纯 Eigen/C++ | `admittance/` |
| `wrench_processor.hpp` | 纯 Eigen/C++ | `admittance/` |
| `fault_types.hpp` | 纯 C++ 枚举/结构 | `types/` 或执行基础 |
| `execution_state_machine.hpp` | 纯 C++ | `execution/` |
| `stop_generator.hpp` | 纯 C++ | `execution/` |
| `brake_feasibility.hpp` | 纯 C++ | `execution/` |
| `command_history.hpp` | 依赖 `trajectory_msgs::msg::JointTrajectoryPoint` | `execution/`，需换纯命令类型 |
| `kinematics_adapter.hpp` | 依赖 `kinematics_interface`、`pluginlib`、`rclcpp` 参数接口 | 纯运动学契约 + ROS 适配器 |
| `admittance_rule.hpp` / `_impl.hpp` | 依赖 ROS 参数生成头、消息、`tf2_eigen`、`rclcpp` | 拆分数值/状态与 ROS facade |
| `admittance_controller.hpp` | `ChainableControllerInterface` 插件 | `ros/legacy/` |
| `execution_common.hpp` | 聚合头，传递包含 `command_history.hpp`，实际非纯 | 迁移后重新定义 |

`src/admittance_controller/src/` 中纯实现：`admittance_core.cpp`、`wrench_processor.cpp`、`stop_generator.cpp`、`execution_state_machine.cpp`、`brake_feasibility.cpp`、`command_history.cpp`（含消息类型）；ROS 实现：`admittance_controller.cpp`。

## 3. 插件与运行时标识（必须保持兼容）

| 位置 | 值 |
|---|---|
| `src/admittance_controller/admittance_controller.xml:1` | library path `admittance_controller` |
| `src/admittance_controller/admittance_controller.xml:2-3` | class `admittance_controller/AdmittanceController`，type `admittance_controller::AdmittanceController` |
| `src/admittance_controller/src/admittance_controller.cpp:4589` | 插件类注册 |
| `src/admittance_controller/test/test_load_admittance_controller.cpp:137` | 加载类型字符串 |
| `src/admittance_controller/test/test_manager_integration.cpp:119` | 加载类型字符串 |
| `src/moon_jtac_controller/moon_jtac_controller.xml:2-3` | JTAC 插件 `moon_jtac_controller/MoonJtacController`，同样必须保留 |

## 4. 参数前缀（必须保持兼容）

`admittance_controller.` 是 JTAC 现有外部参数块前缀，不能随包合并改成 `moon_jtac_controller.`：

- 生产代码：`src/moon_jtac_controller.cpp:729,903,906,911,1515`；
- 分类器：`src/parameter_snapshot.cpp:27` 的 `kAdmittanceMarker`；
- 参数 YAML 注释与描述：`src/moon_jtac_controller_parameters.yaml:32,85`；
- 测试：`test_moon_jtac_controller.cpp:652,2064,3428,3457,3481`；`test_trajectory_layers.cpp:1277-1416,2047-2049`。

## 5. 测试与外部消费者

旧包测试目标 9 个（全部在 `src/admittance_controller/CMakeLists.txt`）：

```text
test_load_admittance_controller  test_manager_integration
test_admittance_controller       test_stop_generator
test_execution_state_machine     test_execution_common
test_admittance_core             test_admittance_equivalence
test_kinematics_adapter
```

JTAC 包测试目标 4 个：

```text
test_jtac_manager_integration  test_jtac_admittance_integration
test_moon_jtac_controller      test_moon_jtac_trajectory_layers
```

普通 CMake 测试目标 4 个：`admittance_core`、`admittance_equivalence`、`stop_generator`、`execution_state_machine`。

外部消费者：

- 仓库内没有 `<depend>moon_jtac_controller</depend>` 或 `moon_jtac_controller::` 的下游包。
- 仓库内没有 launch、配置包或 Python 客户端；本仓库不包含 `moon_moveit_config`、`rokae_inex_hardware`、MoveIt 整机配置。
- 部署工程可能按插件 ID `admittance_controller/AdmittanceController`、`moon_jtac_controller/MoonJtacController` 和参数前缀 `admittance_controller.*` 使用产物；这些属于第 3、4 类兼容契约，本仓库无法枚举全部外部部署文件。

## 6. 文档/历史说明（不作为代码依赖）

`README.md`、`docs/*.md`、`src/moon_jtac_controller/README.md`、`src/moon_jtac_controller/docs/*` 中的旧包名称属于历史说明。第 12、13 步按实际迁移结果更新，不能与代码依赖混在一起替换。

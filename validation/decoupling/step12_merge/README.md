# 第 12 步：原子合包、legacy 插件迁移与旧包删除

- 状态：**完成**。`src/admittance_controller` 已删除，
  `moon_jtac_controller` 是唯一 ROS 包；legacy 串联插件作为可选目标保留。
- 基准提交：`2e65d468098a39c481ad6dda1c8cfd0ab714fce9`（合包前）。
- 合包提交记录见本目录日志与 Git 历史；验收在全新构建/安装目录完成。

## 一、合包布局

| 内容 | 位置/目标 |
|---|---|
| 纯导纳 | `moon_jtac_admittance`：`admittance_core.cpp`、`wrench_processor.cpp` |
| 纯执行 | `moon_jtac_execution`：停止、状态机、命令历史、运动学契约、导纳运行时、制动 |
| 轨迹/核心 | 原 `moon_jtac_trajectory`、`moon_jtac_core_types`、`moon_jtac_core`，改为链接上述纯目标 |
| 共享 ROS/KDL 适配 | `moon_jtac_admittance_ros`（`RosKdlKinematicsModel`），始终构建 |
| JTAC 插件 | `moon_jtac_controller`，链接纯目标、共享适配和 JTAC 参数生成 |
| legacy 插件 | `jtac_legacy_admittance_ros`，可选，XML 库名指向该库 |
| 参数生成 | `moon_jtac_controller_parameters` 与 `jtac_legacy_admittance_parameters` |
| 测试 | 旧包测试全部迁入 `src/moon_jtac_controller/test/` |

- `JTAC_BUILD_LEGACY_PLUGIN` 默认 ON；关闭时只移除 legacy 库、XML 和旧模式
  测试，JTAC、共享适配和参数生成仍保留。
- 旧插件 class name `admittance_controller/AdmittanceController`、C++ type
  `admittance_controller::AdmittanceController`、base class 和参数前缀
  `admittance_controller` 不变。
- 旧参数头路径由
  `include/admittance_controller/admittance_controller_parameters.hpp` 转发头
  保留；生成头位于统一包 include 根。
- `test_manager_integration` 迁移时重命名为
  `test_legacy_admittance_manager_integration`，避免与 JTAC 同名测试冲突。
  旧→新 target 映射见 `test_target_mapping.tsv`。

旧包 54 个受控文件全部按
[处置表](../step12_premerge/legacy_file_disposition.tsv)处理；删除后
`git ls-files src/admittance_controller` 为空，`src/` 只剩
`moon_jtac_controller`。`check_legacy_disposition.py` 在删除后使用冻结清单
复核通过（`logs/disposition_check.log`）。

## 二、验收环境

使用全新 ROS Humble 容器，根文件系统不安装
`ros-humble-admittance-controller` / `ros-humble-ros2-controllers`：

| 项目 | 值 |
|---|---|
| 系统 | Ubuntu 22.04.5 LTS |
| ROS | Humble |
| 旧插件 | `/opt/ros/humble/share/admittance_controller` 不存在 |
| 构建/安装/日志 | `/work/build_legacy_*`、`/work/install_legacy_*`、`/work/log_*` |
| 无 ROS 纯构建 | 独立 Ubuntu 22.04 容器，无 `/opt/ros` |

依赖版本和容器信息见 `logs/container_environment.log`、
`logs/run_metadata.log`。

## 三、验收结果

| 项目 | 实际结果 |
|---|---|
| legacy ON 构建 | 成功；23 个 ctest 程序 |
| legacy ON 回归 | **608 tests，0 errors/failures/skipped** |
| legacy OFF 构建 | 成功；20 个 ctest 程序 |
| legacy OFF 回归 | **429 tests，0 errors/failures/skipped** |
| legacy OFF 安装树 | 无 `libjtac_legacy_admittance_ros.so`、无 legacy XML、无测试 FTS 插件 |
| 插件声明来源 | 唯一 provider 为 `moon_jtac_controller`，manifest 为 `jtac_legacy_admittance.xml` |
| 实际加载库 | `libjtac_legacy_admittance_ros.so`（`dladdr` 与 `/proc/self/maps`） |
| 旧 underlay 库 | 未加载；`admittance_controller` 包不可发现 |
| 纯构建/安装消费者 | 12/12 ctest；43 个声明/33 个头审计通过；两个消费者运行成功 |
| 最小生产库 | 关闭测试/示例后只构建/安装四个纯静态库，无可执行文件 |
| 旧包引用 | 构建/包清单无旧包依赖；插件 ID、参数前缀、C++ namespace 保留 |

首轮官方 `verify_ros.sh` 复现了既有的
`AdmittanceControllerTest.receive_message_and_publish_updated_status` 1 ms
状态消息等待抖动；同一提交重跑 608 全通过，未修改测试或阈值。

## 四、兼容与下游

- 插件 ID 和 C++ namespace 保留，现有 `ros2_controllers.yaml` 的插件 ID 和
  `jtac_left_controllers.yaml` 等参数前缀无需改名。
- 包名 `admittance_controller` 不再由本仓库提供。外部
  `find_package(admittance_controller)`、`admittance_controller::...` target
  和 `get_package_share_directory("admittance_controller")` 必须改为统一包；
  这些配置包不在本仓库，属于仓库外集成。
- 部署环境不得安装系统 `ros-humble-admittance-controller`；否则同名插件声明
  会与统一包冲突。`tools/check_plugin_origin.sh` 用于合包后的来源验收。

## 五、边界

- 整机 MoveIt、外部配置包和模式脚本回归仍是仓库外集成，未在本记录中执行。
- legacy 插件保留原在线参数行为；JTAC 的固定配置策略未应用到 legacy 测试。
- 无 ROS 容器使用宿主内核和 x86_64 CPU，不覆盖其他架构。

## 六、产物

- `logs/container_environment.log`、`logs/run_metadata.log`：环境与提交。
- `logs/container_build_legacy_on.log`、`logs/container_test_legacy_on.log`。
- `logs/container_build_legacy_off.log`、`logs/container_test_legacy_off.log`。
- `logs/verify_ros_legacy_on.log`、`logs/verify_ros_legacy_off.log`：官方入口
  完整日志与汇总。
- `logs/origin_check.log`、`logs/origin_probe.log`：插件声明来源和实际加载库。
- `logs/link_audit.log`：两个插件中的纯实现符号、旧 underlay 依赖检查。
- `logs/legacy_off_artifacts.log`：legacy 关闭时无插件库/XML/测试 FTS 插件，
  JTAC 核心插件不依赖 legacy。
- `logs/pure_verify_install.log`、`logs/rosfree_verify_install.log`、
  `logs/rosfree_minimal_build.log`：纯构建、安装消费者和最小生产库。
- `logs/reference_audit.log`：旧包删除和剩余引用审计。
- `test_target_mapping.tsv`：旧测试/库 target 到统一包的映射。

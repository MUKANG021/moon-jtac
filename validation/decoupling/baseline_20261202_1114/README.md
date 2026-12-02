# JTAC 解耦改造基线：2026-12-02 11:14

## 结论

本次解耦改造的基线已在实施分支 `codex/jtac-core-decoupling` 上重新建立。基线提交为
`346f3ee660b438af520374751a4231213f2c8232`，生产源码与构建文件未修改。

两类验收均从清洁环境重新执行并通过：

| 构建入口 | 范围 | CTest 程序数 | gtest 用例数 | 失败/错误/禁用/跳过 |
|---|---|---:|---:|---|
| ROS 2 Humble | `admittance_controller` | 9 | 239 | 0 / 0 / 0 / 0 |
| ROS 2 Humble | `moon_jtac_controller` | 4 | 151 | 0 / 0 / 0 / 0 |
| ROS 合计 | 两个包 | 13 | 390 | 0 / 0 / 0 / 0 |
| 普通 CMake | 导纳核心、公式一致性、停止生成、执行状态机 | 4 | 53 | 0 / 0 / 0 / 0 |

`colcon test-result` 的 403 项由 390 个 gtest 用例和 13 个 CTest 包装项组成，不能写成
403 个独立控制器用例。普通 CMake 的 53 个用例与 ROS 构建重叠，不是额外增量。

## 基线身份

| 项目 | 值 |
|---|---|
| 分支 | `codex/jtac-core-decoupling`（从 `main` 创建） |
| 基线提交 | `346f3ee660b438af520374751a4231213f2c8232` |
| `src` 树 | `fb735ffe7dd4ef21c09d73198b4d576ea3d090d0` |
| `src/moon_jtac_controller` 树 | `afb615ec0feecbb4a26ff1b40d126eef62c8324a` |
| `src/admittance_controller` 树 | `5e974c50cae263fa2fa4cce625f2f295991b8190` |
| 工作树 | 已跟踪文件无改动；仅 `?? .vscode/` |
| 主机 | `mk021`，Linux 6.8.0-138-generic，Ubuntu 22.04 |
| ROS | Humble；`rclcpp 16.0.21`、`controller_interface/controller_manager/hardware_interface 2.54.3` |
| 工具链 | GCC 11.4.0、CMake 3.22.1、Python 3.10.12、Eigen 3.4.0、GTest 1.11.0 |

完整包版本、工具链和 Git 清单见 `environment.txt`、`git_manifest.txt`、`git_status.txt`。

## 实际执行

```bash
# ROS：清空继承环境，只加载 /opt/ros/humble；ROS_DOMAIN_ID=203，ROS_LOCALHOST_ONLY=1
JTAC_JOBS=4 bash tools/verify_ros.sh \
  /home/swh/lanyue/jtac/.artifacts/decoupling_baseline/ros_20261202

# 普通 CMake：C++17 + Eigen + GTest
JTAC_JOBS=4 bash tools/verify_portable.sh \
  /home/swh/lanyue/jtac/.artifacts/decoupling_baseline/portable_20261202
```

两个命令退出码均为 0。ROS 构建包含包内简化 URDF、假硬件、真实
`controller_manager`、Action 和 KDL 接线；本仓库不包含实机驱动、MoveIt 或配置包，
因此实机/整机 E2E 不属于本次执行范围。

### 分目标用例数

| 包 | 目标 | 用例数 |
|---|---|---:|
| `admittance_controller` | `test_admittance_controller` | 174 |
| | `test_admittance_core` | 26 |
| | `test_admittance_equivalence` | 4 |
| | `test_execution_common` | 9 |
| | `test_execution_state_machine` | 9 |
| | `test_kinematics_adapter` | 1 |
| | `test_load_admittance_controller` | 1 |
| | `test_manager_integration` | 1 |
| | `test_stop_generator` | 14 |
| `moon_jtac_controller` | `test_jtac_admittance_integration` | 7 |
| | `test_jtac_manager_integration` | 6 |
| | `test_moon_jtac_controller` | 86 |
| | `test_moon_jtac_trajectory_layers` | 52 |
| 普通 CMake | `admittance_core` | 26 |
| | `admittance_equivalence` | 4 |
| | `stop_generator` | 14 |
| | `execution_state_machine` | 9 |

每个用例的名称、所属目标、状态与耗时见 `test_index.tsv`（390 行），原始结果见
`ros/<package>/*.gtest.xml`。

### 独立性检查

- ROS 生成依赖文件检查 266 个，普通 CMake 检查 93 个，均未发现原工作区路径；`src/` 无软链接。
- 两个被测包均从本次安装前缀解析，而非系统 underlay 的同名包。
- 普通 CMake 依赖检查未发现 `/opt/ros/` 或本次检查的 ROS 头文件路径。

## 证据索引

```text
validation/decoupling/baseline_20261202_1114/
├── README.md                 本记录
├── results.json              结构化结果、环境、证据和未完成项
├── environment.txt           工具链与包版本
├── git_manifest.txt          HEAD 下源码/工具/文档的 blob 清单
├── git_status.txt            基线与记录阶段的 Git 状态
├── config_snapshot/          两个包的 manifest、CMake、插件 XML、参数 YAML、验收脚本
├── dependency_inventory.md   旧包引用分类清单
├── known_issues.md           既有缺陷、不可执行项和记录差异
├── ros_results.json          ROS 分目标汇总
├── test_index.tsv            390 个 gtest 用例索引
├── logs/ros_run.log          ROS 完整运行日志
├── logs/portable_run.log     普通 CMake 完整运行日志
├── logs/portable_ctest_junit.xml
└── ros/<package>/*.gtest.xml 13 份原始 gtest XML
```

原始构建与安装目录（Git 忽略，可用上面命令重建）：

```text
.artifacts/decoupling_baseline/ros_20261202/
.artifacts/decoupling_baseline/portable_20261202/
```

## 依赖与兼容边界

完整的分类清单见 `dependency_inventory.md`。要点：

- **必须迁移**：`moon_jtac_controller` 对 `admittance_controller` 的包依赖、12 处头文件
  包含、`admittance_controller::` 命名空间引用，以及 `admittance_controller::admittance_execution`
  和 `admittance_controller::admittance_controller` 两个链接目标。
- **必须保留**：插件 ID `admittance_controller/AdmittanceController` 和
  `moon_jtac_controller/MoonJtacController`；JTAC 外部参数前缀 `admittance_controller.*`。
- **需要拆分**：`command_history.hpp` 仍依赖 `trajectory_msgs`；
  `kinematics_adapter.hpp` 依赖 `kinematics_interface`/`pluginlib`/`rclcpp`；
  `admittance_rule.hpp` 依赖 ROS 参数生成头、消息和 `tf2_eigen`。
- **已纯**：`admittance_core`、`wrench_processor`、`fault_types`、
  `execution_state_machine`、`stop_generator`、`brake_feasibility` 的头/实现不含 ROS。
- **外部消费者**：仓库内没有下游包、launch 或 Python 客户端；部署工程对本仓库插件 ID、
  参数前缀和安装产物的使用无法在本仓库内枚举。

## B01–B14 证据索引

“保持”指当前有测试证据的现有行为；B14 是本次改造目标，尚不能宣称完整核心已满足。

| 编号 | 当前证据 |
|---|---|
| B01 轨迹校验/重排/首点/末速度/插值/段内极值 | `test_moon_jtac_trajectory_layers`（52），含 `reorders_joints_and_prepares_immutable_trajectory`、`rejects_cubic_interior_position_excursion`、`builds_quintic_segments_and_reconstructs_endpoints` |
| B02 tau=0、不超过终点、写后提交 | `test_moon_jtac_controller`，含 `trajectory_time_starts_at_zero_and_commits_after_write` |
| B03 导纳公式/方向/积分/候选接受 | `test_admittance_core`（26）、`test_admittance_equivalence`（4）、`test_jtac_admittance_integration`（7） |
| B04 力滤波独立提交、拒绝不回滚、候选不提交 | `test_admittance_controller`（174）、`test_admittance_core`、`test_admittance_equivalence` |
| B05 命令差分/连续关节展开/约束优先级 | `test_execution_common`（9） |
| B06 写失败同周期停止、停止写失败故障路径 | `test_moon_jtac_controller`，含 `write_failure_falls_back_to_stop_in_same_cycle`、`stop_write_failure_reports_unconfirmed_fault` |
| B07 取消/保护退出/正常完成的多周期停止与原因分离 | `test_moon_jtac_controller`、`test_jtac_manager_integration`（6），含 `cancel_at_speed_stops_multiple_cycles_before_result` |
| B08 实际 dt、预约启动、单调新鲜度时钟 | `test_moon_jtac_controller`，含 `future_stamp_waits_and_starts_at_stamp`、`backward_ros_clock_keeps_waiting_without_negative_time` |
| B09 目标 ID/代次/槽位、延迟取消、终态一次、回收时序 | `test_moon_jtac_controller`，含 `goal_reception_reserves_slot_and_rejects_concurrent`、`cancel_request_identity_ignores_old_goal`；`test_moon_jtac_trajectory_layers` 含 `release_waits_for_realtime_access_to_finish`、`stop_failure_preserves_task_reason_and_finishes_once` |
| B10 三类配置版本一致、固定配置拒绝行为 | `test_moon_jtac_controller`、`test_moon_jtac_trajectory_layers` 参数策略用例、`test_jtac_admittance_integration` |
| B11 RT 路径无分配/格式化/ROS 发布/阻塞/文件 I/O | `test_moon_jtac_controller` 的全局 `new/delete` 统计用例；仅覆盖该测试可达路径 |
| B12 双臂/多实例隔离 | `test_moon_jtac_controller` 多实例用例（含左右臂交错） |
| B13 插件/Action/服务/话题/参数/诊断兼容 | `test_load_admittance_controller`、`test_manager_integration`、`test_jtac_manager_integration`、`test_moon_jtac_controller` 插件加载与诊断序列化 |
| B14 源码/传递依赖/独立构建均无 ROS | **未满足**：普通 CMake 仅覆盖 5 个纯实现文件；完整 JTAC 核心仍依赖 ROS，是本次改造目标 |

## 已知问题摘要

详见 `known_issues.md`。

- **K01（既有缺陷，仍存在）**：硬件 `read()` 失败后，状态接口保留的有限旧值仍会被
  `read_joint_positions()` 当作有效反馈。现有 `FeedbackMode::ReadError` 可注入故障，
  `hardware_read_error_never_reports_successful_stop` 只验证最终停用结果，没有逐周期
  有效性断言。本次不修复。
- **K02/K03/K04**：实机/SDK、MoveIt/整机 E2E、配置包 239 项 Python 测试均不在本仓库，
  本轮不可执行，未计入通过数。
- **K05**：根 README 与旧 `results.json` 写“无远程地址”，实际 `origin` 已配置为
  `https://github.com/MUKANG021/moon-jtac.git`；属记录不一致，不影响构建。
- **K06/K07/K08**：清单引用的 `test_installed_entries.py` 不存在；工作树有未跟踪
  `.vscode/`；`libgmock-dev` 未作为独立包安装但 gmock 源随 `libgtest-dev` 提供。

## 第 0 步完成状态

已完成：

- 实施分支、基线提交、树哈希、工作树差异和依赖版本已记录；
- 唯一基线目录、构建命令、日志、13 份 gtest XML、配置快照和 Git 清单已保存；
- 旧包引用已按包依赖、C++ 头/命名空间、插件 ID、参数前缀、测试/外部消费者分类；
- 两个入口均从清洁环境重跑，结果可追溯到当前源码；
- 既有缺陷与不可执行项已登记。

尚未完成，不能宣称第 0 步全部关闭：

- 测试专用“单周期输入/返回/写入尝试序列/状态快照”录制入口；
- 清单要求的 20 类场景统一回放样本与重复运行确定性对比。

这两项不修改生产控制逻辑，应在开始第 1 步接口搬迁前单独完成。当前基线已足以作为
后续结构修改的构建/测试对照，但还不能作为逐周期差分回放的完整对照。

## 下一步

按执行清单第 1 步先写 `docs/core_contract.md`，冻结纯类型、数据所有权、线程边界和
`CommandSink` 语义；在此之前不移动 6100 行主实现，也不改变写入/提交/回收时序。

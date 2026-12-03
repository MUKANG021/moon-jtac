# 第 10 步：收敛 ROS 封装层

- 状态：**仓库内代码与验收完成；配置包/MoveIt 等仓库外集成未执行，未计入通过**。
- 起始提交：`df2fd9b`（同条件实时性对照）。
- 本步不改变控制算法、命令写入/提交顺序或外部协议；只收敛 ROS 封装职责。

## 一、代码修改

### 1. 删除 ROS 侧残留的转发/镜像

- 删除仅转发核心的四个容差检查包装（`check_path_tolerance`、
  `check_following_protection`、`standard_goal_satisfied`、
  `completion_conditions_satisfied`）；测试 seam 直接调用 `core_`。
- 删除未再使用的 `finish_goal_with_stop_failure`/`return_to_hold`/
  `abort_active_goal` 包装和 `command_hash`；退出状态统一由 `update()`
  读取 `CycleExitState` 后同步。
- 删除无人消费的 ROS 消息镜像缓冲 `output_command_`、`last_commanded_`、
  `reference_point_`、`candidate_point_`、`current_state_point_` 及
  `mirror_admittance_candidate()`。反馈、候选和命令数值只来自核心快照；
  ROS 只保留六维力消息读取缓冲和 Action/诊断消息组装。
- 测试中的候选观察改为读取 `core_.admittance_candidate_`。

### 2. 外部变换超时决定移入核心

- `ExternalTransformBuffer` 只保留订阅交接和纯快照：
  `snapshot(now, transform, age_s)` 返回完整有限样本及年龄，不再做业务
  超时判断；原有 `read(now, timeout)` 保留为测试/兼容入口并复用 snapshot。
- `AdmittanceInput` 新增 `read_transform_status()`：返回
  `required/available/age_seconds/timeout_seconds/transform` 纯快照。
- `JtacCore::prepare_normal_candidate()` 在候选准备点用唯一阈值决定
  `age <= timeout`；失败时按原 `KinematicsFailure`/`NotReady` 拒绝并保留
  原始力/无效变换诊断。核心通过 `AdmittanceCycleInput` 把已接受的变换交给
  导纳实现。
- 生产 `AdmittanceRuleInput` 的 `prepare()` 不再读缓冲或判断超时，只消费
  核心已决定的本周期变换；无效状态仍做防御性拒绝。
- 回放 `transform_interruption` 与真实 KDL/FT/外部变换集成测试保持通过。

## 二、职责与兼容审计

`logs/wrapper_audit.log` 记录实际 grep：

| 检查 | 结果 |
|---|---|
| 纯核心头/实现包含 ROS 头 | 无匹配 |
| ROS 类定义 StopRuntime/StateMachine/AdmittanceRuntime/TrajectorySampler/Validator/GoalLedger | 无匹配 |
| ROS 给核心控制状态赋值 | 无匹配 |
| ROS 消息镜像缓冲残留 | 无匹配 |
| 插件 XML | `moon_jtac_controller/MoonJtacController`，类型与动态库路径不变 |

生命周期：`on_configure` 读取参数、准备模型/接口后调用 `core_.configure()`；
激活/停用/清理/错误在 `non_realtime_mutex_` 内调用核心，非实时定时器用
`lifecycle_generation_` 拒绝旧代次回调；未送达结果保留发送通道。

Action：`handle_goal` 只做 ROS→纯请求转换、纯 `prepare_goal`/账本预留；
`handle_cancel` 只做身份匹配与 `PendingCancel` 发布；`handle_accepted` 绑定
handle 并发布 pending；结果错误码由 `result_mapping` 映射。

参数：ROS 侧只做参数名分类、ROS 内部参数和事务记录；配置可应用性与版本
一致性由纯配置/核心规则决定。JSON、配置记录落盘、RCLCPP 日志、topic 发布
均在非实时定时器/回调；`update()` 只映射状态。

反馈：标准 Feedback 的 `desired` 保持名义参考、`actual` 为实际反馈；导纳后
命令与候选偏移在 `~/jtac_status` JSON 中单独输出；速度不可用时
`velocity_valid=false` 且不输出冒充零速度的数组，加速度不补零。

`~/request_stop_and_exit`/`~/exit_status` 顺序保持：请求 → 多周期停止确认 →
目标结果发送 → `exit_status` 发布（`deliver_goal_results_locked()` 先于
`update_exit_state_locked()`）。

## 三、外部兼容清单

| 项目 | 证据 |
|---|---|
| 包名/插件 ID | 插件 XML 未改；`PluginLoad.loads_moon_jtac_controller` 通过 |
| C++ 类型/动态库路径 | `PLUGINLIB_EXPORT_CLASS(moon_jtac_controller::MoonJtacController, ...)`，库名 `moon_jtac_controller` |
| FollowJointTrajectory 名称/字段/错误码 | Action 集成测试、`result_mapping` 测试、回放通过 |
| FT 接口、position 命令、外部变换话题/坐标 | `test_jtac_admittance_integration` 通过 |
| 固定配置、嵌套导纳前缀、三类版本 | 配置/参数/版本测试通过 |
| 四个状态话题字段/QoS/晚订阅 | 发布器均为 `QoS(1).transient_local().reliable()`；`status_topics_are_latched_and_reliable` 断言 depth/durability/reliability；JSON 字段由诊断/反馈测试覆盖；“晚订阅”由 transient_local QoS 契约保证，未另做跨进程订阅用例 |
| Python 脚本解析 | `start_jtac_mode.py`/`stop_jtac_mode.py`/`jtac_client.py`/`joint_run_logger.py` 不在本仓库，未执行 |

## 四、验收结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/step10_portable
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/step10_ros
JTAC_JOBS=8 bash tools/verify_replay.sh
python3 tools/compare_replay.py .artifacts/replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay \
  --require-all --baseline-only
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 11 程序、240 用例，0 失败；隔离审计通过 |
| ROS gtest | 585 用例（admittance 260 + moon 325），0 失败 |
| colcon test-result | 608 tests，0 errors/failures/skipped |
| 真实 controller_manager 集成 | `test_jtac_manager_integration` 通过 |
| 真实 KDL/FT/外部变换集成 | `test_jtac_admittance_integration` 通过 |
| 冻结回放 | 19 场景、310 条一致 |
| 完整/观察回放 | 22 场景 731 条 / 724 条一致 |
| ASAN + UBSAN | 11/11 程序通过 |
| 旧用例映射 | 基线 390 个用例全部在当前测试中找到同名 suite+case（`test_mapping.tsv`），0 缺失 |

## 五、未执行/不在本仓库的验收

以下项目需要 `moon_moveit_config`、配置包 Python 测试和左右臂 MoveIt 入口；
本独立仓库不包含这些包或脚本，按 AGENTS.md 作为外部集成，未执行、未计入
通过：

- 配置包按 CMake 注册的独立 Python 测试进程；
- 假硬件模式启停、重复启动拒绝、左右 MoveIt 规划执行、取消后新目标；
- 无第二个 controller_manager/JSB/基座变换发布者的整机启动检查、另一臂
  资源隔离。

本仓库内只存在测试夹具创建的一个 `controller_manager`；仓库源码中没有
launch/JSB/TF 发布器。该结论不能替代上述整机 E2E。

## 六、产物

- 日志：`logs/`（portable、ROS、replay、冻结基线、ASAN/UBSAN、职责审计）。
- ROS gtest XML：`ros/`。
- 用例清单与旧→新映射：`test_index.tsv`、`test_mapping.tsv`。
- 依赖说明：`deps/step10_dependencies.txt`。

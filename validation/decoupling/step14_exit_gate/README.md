# 退出门槛空槽位判断修复与复验

- 状态：**已复核并补强回归**。退出门槛改为按账本状态判断；新增空账本
  和无目标停止退出用例，并重新验证实际安装后的插件。
- 源码：`1a2cace14e001203c8b95b11b5a7fd11f6e3ed68`（修复本身在该提交）；
  本次只新增测试，未修改控制算法。
- 相关记录：[第十四步发布验收](../step14_release/README.md)、
  [第十二步合包](../step12_merge/README.md)。

## 一、缺陷与修复

`GoalLedger::context(slot)` 对任何合法槽位都返回 `entries_[slot].context`
的地址，即使槽位是 `Free`。`d993bb6` 曾用

```cpp
ledger.context(slot) != nullptr
```

遍历槽位判断是否仍有目标，因此空账本也始终“有目标”，停止服务后的
`stopped` 永远无法发布。`d993bb6` 最终矩阵失败记录保留在
`step14_release/logs/rejected_d993_release_ros_on.log` 和
`rejected_d993_release_ros_off.log`。

`1a2cace` 改为有序状态判断：

```cpp
const bool outstanding_goal =
  ledger.has_active_goal() || ledger.has_pending_results();
```

- `has_active_goal()` 只把 `active_slot_` 指向的 `Reserved`/`Active` 槽位
  视为活动目标；账本允许的 Reserved/Active 目标最多一个。
- `has_pending_results()` 统计 `ResultReady`/`Delivering`，覆盖已产生终态
  但尚未成功发送或确认的结果。
- 先读活动/预留、后读待发送结果：RT 在两次读取之间把 Active 转为
  ResultReady 时，后一次读取仍能看到结果；槽位回收只由持有非实时锁的
  接收/回收路径完成。
- 其他 `context(slot)` 调用只用于已确定槽位的结果发送/诊断，不用来判断
  是否仍有目标。

## 二、新增回归覆盖

- `GoalLedgerManagementTest.free_slot_storage_is_not_occupancy`：
  直接断言空槽 `context(0) != nullptr`，但 `is_active`/`is_ready`/
  `has_active_goal`/`has_pending_results` 均为 false；并覆盖
  `ResultReady` → `Delivering` → `Free` 的结果计数变化。
- `MoonJtacControllerTest.stop_and_exit_accepts_empty_ledger_after_stationary_hold`：
  Hold 已确认静止、账本为空时，停止并退出必须到达 `stopped`；空槽的
  `context` 地址不得阻止退出。
- 原有 `stop_and_exit_cancels_goal_and_confirms_stop` 继续覆盖“结果未确认
  前保持 stopping”，`stop_and_exit_rejects_pending_goal_before_takeover`
  覆盖预留目标，`stop_and_exit_fault_is_not_reported_as_confirmed` 覆盖
  Fault 不得宣称停止。

## 三、复验结果

在 ROS Humble 容器中从当前源码重新构建、安装，运行安装前缀中的插件：

| 项目 | 结果 |
|---|---|
| `test_moon_jtac_goal_pure` | 16 tests 全通过（含空槽回归） |
| `test_moon_jtac_controller` 全量 | **132 tests 全通过** |
| `stop_and_exit*` | 5 tests 全通过（含空账本回归） |
| `JtacManagerIntegrationTest.stop_service_delivers_terminal_before_unload` | 通过；实际从安装前缀加载 `moon_jtac_controller` 插件 |
| legacy OFF 全量 | **432 tests，0 失败** |
| 无 ROS 纯构建/安装 | 12/12 ctest、安装消费者通过（含新增账本用例） |
| 代码版本戳 | `1a2cace14e00[-codex/jtac-core-decoupling]+dirty`（仅测试改动） |

安装插件测试的配置记录显示代码版本来自安装后的运行库；不是直接用测试
类构造控制器。

### 全量 legacy ON 的既有失败分类

中间轮次曾在
`AdmittanceControllerTest.diagnostics_trace_rejection_and_commit_cycles`
失败。该失败同时出现在冻结的 `1a2cace` 源码归档构建（本次新增测试之前）、
第十四步最终交付的测试二进制（隔离运行）和第十四步验收容器内从当前源码
重建的同一用例，因此不是退出门槛修改引入的；也没有删除或放宽该用例。

最终矩阵随后在 `1a2cace` 上重跑全量 legacy ON：首轮命中既有
`receive_message_and_publish_updated_status` 1 ms 状态消息抖动，同配置
重跑为 **609 tests，0 失败**（`step14_release/logs/release_ros_on_retry.log`、
`release_ros_on_retry_summary.log`）。legacy OFF 全量 432 tests 通过。

## 四、边界

- 第十四步发布源码仍冻结于 `1a2cace`；本记录新增的两个测试属于验收补强，
  不进入已冻结的源码归档计数。`step14_release/test_results.json` 的
  585/409/240 仍是冻结版本计数，不在本记录中改写。
- 本次没有修改控制算法、命令写入顺序或结果协议。
- 整机/MoveIt 和外部模式脚本仍按第十四步记录执行，不属于本复验范围。

## 五、产物

- `logs/targeted_tests.log`：账本、退出门槛、安装插件测试及代码版本戳。
- `logs/wrapper_full_tests.log`：`test_moon_jtac_controller` 全量 132 用例。
- `logs/build.log`：当前源码重建日志。
- `logs/frozen_head_legacy_failure.log`：冻结 `1a2cace` 源码上的既有失败。
- `logs/step14_env_legacy_full_failure.log`：第十四步环境中的同一失败。
- `logs/environment.log`：提交、容器和 ROS 版本。
- `logs/pure_verify_install.log`：无 ROS 纯构建、测试和安装消费者。

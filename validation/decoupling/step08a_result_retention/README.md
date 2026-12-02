# 第 8 步补充：停用、清理与未送达结果

- 状态：**完成**。
- 起始提交：`5c12c53`（第 8 步提交）。
- 目标：修复停用/清理时发送失败的结果被清空的问题，并处理 `handle_accepted`
  晚于停用的目标。

## 修改

### 核心

- 新增 `CoreOperationStatus::ResultsPending`。
- 将原 `reset_configured_runtime()` 拆分为：
  - `reset_motion_runtime()`：执行状态、停止状态、命令基准、输入估计、当前
    槽位与待执行请求；不清账本、不清各槽位 final 反馈。
  - `reset_delivery_runtime()`：清空账本与交付期 final 反馈，只在确认没有
    未送达结果时调用。
- `deactivate()` 只复位运动状态，保留 `GoalLedger` 中的
  `ResultReady/Delivering` 记录、final 反馈和配置；结果继续由非实时通道发送。
- `cleanup()/error()`：先停运动；仍有未送达结果时返回 `ResultsPending`，
  保留账本、final 反馈和配置；结果确认后再次调用才完成资源清理。
- `configure()/activate()` 在存在未送达结果时返回 `ResultsPending`，拒绝用
  新配置覆盖旧结果所需数据。
- `GoalLedger` 增加 `find_by_uuid`、`has_pending_results`、
  `pending_result_count`；`reset()` 在清空前等待所有槽位实时访问计数归零，
  不再强制把计数清零。
- `reset_allocated_buffers()` 不再隐式清空账本，清理路径显式决定是否清交付状态。

### ROS 生命周期

- `on_deactivate()`：结案并尝试发送后调用核心停用，只释放运动期 ROS 资源
  （接口引用、命令/反馈缓冲、接管通道）；`goal_handles_` 和各槽位 final 反馈保留。
- `on_cleanup()/on_error()`：检查核心返回状态。`ResultsPending` 时保留发送
  定时器、Action 服务、handle 与 final 反馈，并置 `cleanup_pending_`；
  非实时定时器继续发送，排空后完成资源回收。
- `handle_accepted()`：先按预留槽位查找；失败时按 Goal UUID 在账本中查找。
  若账本已记录终态（停用/清理先于 handle 绑定），绑定 handle 后交给同一发送
  通道，不重新发布 pending、不重新启动运动。
- 结果发送失败仍 `requeue`；发送成功只回收对应槽位。多个待发送结果逐个确认。

## 保持的基线

- 一个目标的终态只决定一次。
- 发送失败不会释放目标槽位。
- 未送达结果不持有运动输出权。
- 停用/清理不把未确认停止改成“停止成功”。
- 非实时等待 RT 访问计数归零；不强制清零。

## 新增测试

### 纯核心

- 停用保留 Aborted 结果；未送达时 configure/activate/cleanup 返回
  `ResultsPending`；确认后 cleanup 完成。
- 多个待发送结果逐个释放，只确认一个时其余仍保留。
- handle 未绑定就停用：账本保留终态，`find_by_uuid` 能找到槽位。
- 停用/清理保留按槽位锁存的 final 反馈，排空后才清除。
- `GoalLedger::reset()` 等待 RT 访问计数归零。

### ROS 控制器

- 目标执行中停用：结果、final 反馈、定时器与 Action 服务保留；清理挂起。
- 结果未排空时 `on_configure` 被拒绝。
- 首次发送因 handle 缺失失败，停用后由晚到的 `handle_accepted` 按 UUID
  绑定并发送成功，只回收该槽位。
- 目标接收后、handle 绑定前停用：槽位不再是 Active，但 UUID 查找仍能定位终态。
- 既有 108 个控制器用例（含生命周期、目标、停止与回放）全部通过。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 10 个程序、160 个用例全部通过 |
| ROS gtest | 481（admittance 257 + moon 224），0 失败 |
| colcon 汇总 | 503 tests，0 errors/failures/skipped |
| `test_moon_jtac_core_pure` | 17/17 通过 |
| `test_moon_jtac_controller` | 108/108 通过 |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步基线比较 | 19 类场景、310 条逐条一致 |
| 纯依赖审计 | 无 ROS 头/库；隔离审计通过 |

## 说明

- 结果发送成功仍只表示进程内终态调用完成，不等同于网络端业务恰好处理一次。
- 生命周期清理在结果未排空时保留发送通道；外部入口在存在未送达结果时
  不应卸载控制器。
- 依赖证据见 `deps/pure_core_dependencies.txt`。
- 验证期间既有 `AdmittanceControllerTest.receive_message_and_publish_updated_status`
  的状态订阅等待出现一次已知 1 ms 时序抖动；随后完整复跑通过，未修改测试或
  降低覆盖。该用例必须通过 `tools/verify_ros.sh` 的参数环境运行，单独执行
  可执行文件不加载测试参数文件，不属于有效验证方式。

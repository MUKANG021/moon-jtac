# 第 8 步补充（二）：结果领取凭据

- 状态：**完成**。
- 起始提交：`5f5b591`（停用与清理保留未送达结果）。
- 目标：结果确认不能只凭槽位号；旧确认不得释放槽位复用后的新目标，也不得
  影响同一目标的新一次领取尝试。

## 修改

### 账本

- 新增 `GoalLedger::ResultReceipt{slot, goal_id, execution_generation,
  delivery_sequence}`。
- `take_ready(ResultReceipt &)`：成功切换为 `Delivering` 后返回完整凭据；
  每次领取（含同一目标重试）分配新的 `delivery_sequence`。
- `requeue(receipt)`、`acknowledge_result(receipt)`：必须同时匹配槽位、状态、
  目标 ID、执行代次和本次领取序号，任一不符返回 `false` 且不改动槽位。
- 领取序号只增不减；`reset()` 和各槽位回收都不回退计数，旧凭据不能因生命
  周期复位重新变得有效。
- 公开的无条件 `release(slot)` 移除，收敛为私有 `discard_slot()`；新增
  `cancel_reservation(slot, goal_id, execution_generation)`，只撤销结果未决定
  且身份匹配的预留。结果已决定的槽位只能经送达确认回收。
- `reset()` 仍等待所有槽位的实时访问计数归零后才清空。

### ROS 发送循环

- 每次 `take_ready` 保存 `receipt`；缺 handle/上下文、结果准备异常（final
  反馈补发、结果分配/字符串构造）、发送异常或未完成时用同一凭据 `requeue`，
  发送成功后用同一凭据确认。
- 只有确认成功才释放 `goal_handles_[slot]`、final 反馈快照与槽位；确认失败
  保留 handle 以便诊断，不放宽身份校验。
- `handle_accepted` 的失败回滚改用 `cancel_reservation()`，按目标 ID/代次
  校验后回收，不再绕过领取机制。

### 线程约束

- 目标接收、结果领取/确认和生命周期操作继续由 `non_realtime_mutex_` 串行化。
- 领取时的实时访问登记与 `discard_slot()` 的归零等待保持不变；身份比较不
  替代该线程约束。

## 新增测试

`test_goal_management_pure` 扩展 5 个用例：

| 场景 | 结果 |
|---|---|
| 正确凭据确认 | 成功回收 |
| 同一凭据立即重复确认 | 返回 `false` |
| A 槽位被 B 复用后，A 再确认/重排 | B 不受影响，B 的凭据可正常确认 |
| 同一目标重新领取后，旧领取凭据确认/重排 | 均返回 `false`，新领取可确认 |
| 生命周期 `reset()` 后同一槽位复用 | 旧凭据失效，领取序号严格递增 |
| 两个消费者竞争同一结果 | 只有一个领取成功 |
| 实时线程仍持有上下文 | 不提前回收，退出后才完成 |
| 预留撤销身份不符 / 结果已决定 | 拒绝，结果槽位仍需送达确认 |

既有账本、核心与 ROS 控制器用例同步改为携带凭据，语义不变。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 10 个程序、165 个用例全部通过 |
| ROS gtest | 538 用例（admittance 257 + moon 281），0 失败 |
| colcon 汇总 | 560 tests，0 errors/failures/skipped |
| `test_moon_jtac_controller` | 108/108 通过 |
| `test_moon_jtac_goal_pure` | 15/15 通过（新增 5） |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步基线比较 | 19 类场景、310 条逐条一致 |
| 隔离/依赖审计 | 纯账本无 ROS 令牌；隔离审计通过 |

## 说明

- 结果发送成功仍只表示进程内终态调用完成，不等同于网络端业务恰好处理一次。
- 领取序号在 64 位内单调递增；生命周期复位不会重新产生可混淆的旧凭据。
- 依赖证据见 `deps/pure_ledger_dependencies.txt`。

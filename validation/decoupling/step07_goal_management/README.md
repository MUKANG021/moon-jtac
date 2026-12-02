# 第 7 步：拆开目标管理、线程交接与结果发送

- 状态：**完成（纯目标管理接口 + ROS Action 适配）**。
- 起始提交：`0771bc7`（第 6 步提交）。
- 目标：把接收仲裁、目标准备、待执行发布、取消匹配、结果领取和送达确认
  集中到纯层；ROS 层只做请求/响应转换、`goal_handles_` 绑定和 Action 终态调用。

## 新增/修改

### 纯目标管理

- `moon_jtac_controller/goal_management.hpp/.cpp`：
  - `evaluate_goal_admission()`：控制器激活、停止退出、当前执行状态、
    预留/活动目标和无空闲槽位的接收仲裁；返回结构化
    `GoalRejectionReason`，ROS 层只映射响应。
  - `prepare_goal()`：启动时间编码/过期检查、起点快照可用性、轨迹校验、
    逐目标容差快照；输出不可变 `PreparedTrajectory`、起点时间和
    `TrajectoryToleranceSnapshot`。
  - `build_tolerances=false` 供 `handle_goal` 使用，保持原行为：接收阶段只做
    轨迹校验，逐目标容差仍在 `handle_accepted` 生成。
- `GoalContext` 增加 `pending_request_sequence`，记录已发布待执行请求序列号。
- `GoalLedger` 增加明确入口：
  - `publish_pending(slot, sequence)`：仅 Active/Pending 且未发布过时成功，
    防止重复发布覆盖 RT 读取的上下文。
  - `pending_request_matches(...)`：RT 侧按槽位、目标 ID、代次、阶段和序列号
    接受已发布快照。
  - `match_cancel(uuid, goal_id, generation)`：延迟取消只匹配当前活动目标。
  - `acknowledge_result(slot)`：只接受 `Delivering` 槽位，送达确认后才释放。

### ROS Action 适配

- `handle_goal`：
  - 调用 `evaluate_goal_admission()` 做业务拒绝；
  - 转换纯请求并调用 `prepare_goal()`；
  - 通过后分配目标 ID/代次并 `admit()` 预留槽位。
- `handle_accepted`：
  - 再次调用 `prepare_goal()`，保留启动周期二次复核；
  - 一次性填完不可变轨迹、起点、容差和版本后才 `publish_pending()`；
  - `goal_handles_[slot]` 在发布后绑定，终态发送完成前保持强引用。
- `handle_cancel`：
  - 只校验 ROS handle 绑定，再调用 `match_cancel()` 完成身份匹配。
- `deliver_goal_results_locked`：
  - 通过 `take_ready()` 领取、失败 `requeue()`、成功后
    `acknowledge_result()` 确认送达；
  - 结果在发送前一直保存在账本槽位；发送失败不释放槽位，也不被新目标覆盖。
- `goal_handles_` 仍只在 ROS 层；RT 不访问 handle，也不从“当前活动目标”推断结果归属。

## 必须保持的语义

- 准备成功不等于开始执行；只有目标进入 Running 后的控制周期才写运动命令。
- pending 目标接管前取消不产生轨迹运动。
- 旧目标的延迟取消只匹配自身 ID/代次/UUID，不影响新目标。
- 结果已决定但未发送时不再持有运动输出权，但槽位不可覆写。
- 结果发送失败保留 `ResultReady`，不提前释放 handle/上下文。
- 非实时释放等待 RT 访问计数归零；RT 访问只登记固定槽位，不分配。
- 接收规则不引入排队或抢占：已有预留/活动目标时直接拒绝。
- 诊断事件队列可丢采样；目标终态保存在账本，不依赖事件队列。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 9 个程序、143 个用例全部通过 |
| ROS gtest | 461（admittance 257 + moon 204），0 失败 |
| colcon 汇总 | 482 tests，0 errors/failures/skipped |
| `test_moon_jtac_goal_pure` | 10/10 通过 |
| 既有 ledger 用例 | `exactly_one_consumer_can_take_ready_result`、`release_waits_for_realtime_access_to_finish` 等通过 |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步保存基线比较 | 19 类场景、310 条确定性记录逐条一致 |

### 新增 `test_moon_jtac_goal_pure` 覆盖

- 六类接收拒绝原因和无条件接收。
- 准备成功；非法/过期启动时间、起点快照不可用、非法关节、非法容差。
- `publish_pending` 只允许一次；`pending_request_matches` 校验身份和序列号。
- 取消匹配正确身份；旧 ID/代次/UUID 被拒绝；结果已决定后不再匹配。
- 结果未领取不能确认；领取后才能确认；重复确认返回 false。
- 结果未发送不占运动输出权；新目标可入账；旧结果确认不清理新目标。
- 8 个槽位全部被结果占用时拒绝新目标；释放一个后可再次接收。
- RT 访问计数未归零时送达确认阻塞；归零后完成，且结果领取本身不被阻塞。

### 既有控制器覆盖

- 延迟取消、pending 取消、接管同时取消、结果待发送时开始新目标、
  deactivate 与结果发送串行化、槽位预留和并发拒绝等既有用例全部通过。

## 验收对照

- [x] `GoalContext`/`GoalLedger` 只使用纯类型；UUID 为定长数组，未引入目标管理 ROS 类型。
- [x] 准备、占槽、提交待执行、取消匹配、结束、领取结果、确认送达均有明确入口。
- [x] ROS 回调只转换请求、调用核心入口和管理 handle；业务拒绝在纯层。
- [x] 接收使用稳定接管快照；启动周期二次复核保留。
- [x] 发布待执行前填完不可变轨迹/起点/版本；发布后非实时侧不修改 RT 上下文。
- [x] `goal_handles_` 留在 ROS 层，按槽位绑定并在终态发送完成前持有强引用。
- [x] 结果领取/确认通过核心接口；发送失败保留结果，不提前释放或覆盖。
- [x] RT/非 RT 仍使用 `RealtimeBuffer`；纯核心按已发布快照和序列号接受。
- [x] 最终结果保存在账本；诊断事件队列只承担可丢采样。
- [x] 延迟取消、pending 取消、并发接收、结果未发送、RT 并发回收等基线保持。
- [x] 现有 ledger 用例迁移并通过。
- [x] 槽位满载、重复确认、结果发送与下一目标、deactivate/结果交错由纯测试和既有用例覆盖。
- [x] 未启用 ThreadSanitizer 慢速构建；RT 耗时验收仍使用正常构建。

## 说明

- Action 发送成功仍只代表进程内终态调用完成，不等同于网络端业务恰好处理一次。
- `goal_management.hpp/.cpp` 不包含 ROS 头；`goal_ledger` 仍为纯实现。
- 依赖证据见 `deps/pure_goal_dependencies.txt`。
- 最终验收使用删除 build/install 后的干净构建，避免增量构建复用旧对象。
- 验证期间既有 `publish_status_success` 状态订阅等待用例出现一次 1 ms 级时序
  抖动；单独复跑和随后完整验证均通过，未修改测试或降低覆盖。

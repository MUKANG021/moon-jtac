# 第十步前修复：核心自生成快照、实时性覆盖与双入口严格对照

- 状态：**完成（代码、测试与验证记录；尚未提交，等待验收）**。
- 起始提交：`46104c1`（FT 输入校验修复）。
- 范围：不改变控制算法与正常路径的输出选择，只修正核心输出所有权的
  完整性、实时性验收口径和双入口对照的严格性。

## 一、修复内容

### 1. 核心自生成反馈快照与候选拒绝事件

原先只有宿主注册 `CycleResultHook` 时才调用 `fill_feedback_snapshot()` 并发布；
纯核心夹具把事件回调设为空操作，因此目标可以结案，却不会生成周期反馈、
最终快照或候选拒绝事件。现在：

- 新增 `JtacCore::publish_cycle_feedback()`：核心负责数值快照生成、
  三缓冲入队、`final` 按槽位锁存以及事件队列推送。
- `CycleEventHook`/`CycleResultHook` 统一为 `CycleFeedbackHook`，只接收已填
  好的 `GoalFeedbackSnapshot &`，用于补齐 ROS 帧名/配置字符串/完整 update
  耗时统计或观察；不得再次发布或入队。
- ROS 的 `capture_feedback_snapshot()` 改为 `enrich_feedback_snapshot()`，
  不再重复填充/发布；纯核心入口不注册回调也能产生完整反馈。
- 周期号由核心按 `CycleClock::cycle_index` 记录；宿主仍可覆盖附加统计字段。

### 2. 实时性验收覆盖全部阶段

- `all_us` 改为 normal/停止/Fault 三类样本的并集；p99/max 断言作用于总体
  和停止/Fault 子集。
- 每一类都断言样本数大于零，空集合不能当作通过。
- 增加真实 Fault 场景：取消周期同时拒绝一次停止写入，随后继续执行 30 个
  故障保持周期，Fault 样本来自实际执行而非空集合。
- 报告给出每类样本数、分配次数、mean/p99/max、超周期数，并打印 9.15 同
  构建/同机器基线（p99 1.971 µs、max 2.018 µs）供同条件对照；门槛仍在
  测量前固定。
- 完整 ROS `update()` 耗时改为带目标的正常轨迹测量，并报告
  n/mean/p50/p99/max/overruns；不再用保持空转代表整周期。

### 3. 双入口对照严格化

- 显式断言停止进入偏移不超过一周期；对齐前公共前缀也逐周期比较。
- 对齐后要求**剩余周期数完全相同**，再比较状态、停止阶段、来源、写入
  标记、提交标记、停止完成/确认、正式命令以及每一次写入尝试的
  类型、内容和接受结果；未匹配尾部不能再被忽略。
- 新增真实导纳对照：两端都使用生产 `AdmittanceRuntimeAdapter`，FT 力为零，
  避免不同宿主运动学污染结构；比较完整结构，不比较数值命令。
- 新增正常写入失败 → 同周期停止回退对照：注入一次正常候选拒绝，验证同周期
  第二次尝试为停止命令且被接受，并逐命令比较。
- 增加对照器变异自检：人为增加停止周期、遗漏回退尝试或改变提交时点，
  `compare_dual_entry()` 必须返回错误。

## 二、验收对照

- [x] 不设置 event/result 回调，通过完整 `update()` 验证周期反馈、
      成功/取消/失败最终快照：
      `JtacCoreFeedbackTest.default_update_emits_periodic_and_final_snapshots`。
- [x] 不设置回调也能生成候选拒绝事件，并保留候选/拒绝原因/提交状态：
      `JtacCoreFeedbackTest.candidate_rejection_event_is_generated_without_hooks`。
- [x] 旧目标最终快照在新目标运行、结果领取后仍未确认回收时保持：
      `JtacCoreFeedbackTest.final_snapshot_retained_until_result_reclaim`。
- [x] 总体统计包含 normal/停止/Fault；三类都有真实样本；Fault 来自停止写入
      失败后的保持周期，见 `core_rt.txt`。
- [x] 双入口偏移、完整长度、逐周期状态/尝试序列和终态一致；真实导纳与
      写失败回退场景均通过。
- [x] 变异自检证明对照器能发现额外停止周期、遗漏回退尝试和提交时点变化。

## 三、验证结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/step09fix2_portable
JTAC_JOBS=8 bash tools/verify_replay.sh
python3 tools/compare_replay.py .artifacts/replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay \
  --require-all --baseline-only
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/step09fix2_ros
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 11 程序、240 用例通过；隔离审计通过 |
| ROS gtest | 584 用例（admittance 260 + moon 324），0 失败 |
| colcon test-result | 607 tests，0 errors/failures/skipped |
| 冻结回放 | 19 场景、310 条逐条一致 |
| 完整回放 | 22 场景、731 条 `run1` 一致 |
| 观察流 | 22 场景、724 条一致 |
| ASAN + UBSAN | 11/11 程序通过 |

## 四、实时性明细

Release 普通构建，固定预热 20 周期；门槛在测量前固定：p99 ≤ 2 ms、
max ≤ 20 ms、超周期按 10 ms 周期统计。地址/UB 构建只做分配与正确性验收。

| 类别 | 样本数 | 分配 | mean µs | p99 µs | max µs | 超周期 |
|---|---|---|---|---|---|---|
| normal | 151 | 0 | 2.562 | 4.345 | 11.254 | 0 |
| stopping | 176 | 0 | 0.322 | 0.579 | 1.237 | 0 |
| fault（含 30 个保持周期） | 31 | 0 | 0.266 | 0.443 | 1.086 | 0 |
| 全部 | 358 | 0 | 1.262 | 4.234 | 11.254 | 0 |

同条件基线（9.15，Release/同机器/同输入脚本）：p99 1.971 µs、max 2.018 µs。
本次样本集新增了每周期快照生成和尝试记录钩子；重复运行 max 约 4–11 µs，
仍远低于固定门槛。每个测量阶段的分配与超周期均为 0，明细在
`core_rt.txt`。

完整 ROS update（带目标正常轨迹，n=200）：mean 0.460 µs、p50 0.479 µs、
p99 0.566 µs、max 4.085 µs、超周期 0，见 `ros_update_rt.txt`。

## 五、双入口场景

1. 无导纳取消：对齐偏移 ≤ 1 周期，剩余长度相同，逐命令和逐尝试一致。
2. 真实导纳取消：两端生产 `AdmittanceRuntimeAdapter`，导纳 prepare/commit
   次数 > 0；FT 力为零，结构逐周期一致。
3. 正常写入失败回退：注入周期出现“正常候选拒绝 → 停止命令接受”两次尝试，
   两端命令内容与接受结果一致。
4. 对照器变异自检：额外停止周期、缺失回退尝试、提交时点变化均被拒绝。

## 六、产物

- 原始日志：`logs/`（portable、replay、冻结基线、ROS、ASAN/UBSAN、
  核心与 ROS 耗时报告）。
- ROS gtest XML：`ros/`。
- 依赖说明：`deps/fix_dependencies.txt`。

# 第 9 步拆分 9.5：纯数值反馈快照与 final 锁存

- 状态：**完成（数值采集与 final 锁存迁入核心，发布仍在 ROS 层）**。
- 起始提交：`72bc450`（9.4 最终检查与历史提交）。
- 本步不改变快照字段值、发布时点或冻结回放记录。

## 一、迁移内容

- 新增 `JtacCore::fill_feedback_snapshot()`：在核心栈上采集
  逐关节参考/实际/误差/命令/候选、目标身份、提交标记、检查/停止原因、
  参数版本、FT/变换状态和逐目标容差。
- 新增 `JtacCore::publish_feedback_snapshot()`：写入周期三缓冲与事件队列；
  `final` 同时调用核心 `latch_final_feedback()` 按槽位锁存。
- 新增核心 `admittance_candidate_` 纯缓冲：候选数值由核心保存，
  ROS `candidate_point_` 只作为观察/消息镜像。
- `MoonJtacController::capture_feedback_snapshot()` 保留原调用位置，
  现在只负责：
  - 填写纯输入 `FeedbackSnapshotInput`；
  - 调用核心采集；
  - 补齐配置身份和 frame 名称字符串；
  - 调用核心发布/锁存。
- 删除控制器侧 `latch_final_feedback()`，由核心唯一实现。

## 二、仍留在 ROS 层

- Action feedback 与诊断话题的消息构造和发布；
- 配置身份、frame 名称等字符串的定长复制；
- JSON、日志格式化；
- 发布限频和 final 队列的发送调度。

## 三、验收对照

- [x] 候选拒绝事件在停止候选覆盖缓冲之前保存：原调用点在启动停止后、
      停止候选推进前立即调用采集；事件立即入核心事件队列。原有
      `candidate_rejection` 用例继续验证事件中的候选值、最后成功命令与
      拒绝原因。
- [x] final 快照绑定正确目标：核心 `publish_feedback_snapshot()` 只在
      `snapshot.final` 时按 `snapshot.slot` 锁存；既有 final 反馈与生命周期
      用例通过。
- [x] 发送限频不影响必须保留的结果信息：事件队列与 final 槽位独立于周期
      发布限频；既有 `diagnostic_events_bypass_rate_limit` 和 final 反馈用例
      通过。
- [x] 停用后待发送目标的最终反馈不丢失：final 槽位仍由核心保留，发送完成
      后才由 ROS 发送通道清空；既有停用/清理交错用例通过。
- [x] 采集路径无新增分配：快照在核心栈上组装，只写定长缓冲/数组；控制器
      既有零分配用例（history/recovery/status 路径）全部通过。

## 四、验证结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/step09e_portable
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/step09e_ros
JTAC_JOBS=8 bash tools/verify_replay.sh \
  .artifacts/step09e_ros/build .artifacts/step09e_ros/install \
  .artifacts/step09e_replay
python3 tools/compare_replay.py .artifacts/step09e_replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay --require-all
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 10 程序、182 用例通过；隔离审计通过 |
| ROS gtest | 516 用例（admittance 260 + moon 256），0 失败 |
| colcon 汇总 | 538 tests，0 errors/failures/skipped |
| `test_moon_jtac_controller` | 120/120 通过 |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 五、边界

- 快照字段、事件入队时点和 final 锁存行为均保持不变；回放逐条一致。
- 没有新增实时分配或字符串构造；配置身份字符串仍由 ROS 层复制。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

# 第 9 步拆分 9.12：迁移输出来源选择与停止请求优先级

- 状态：**完成（决策段迁入核心）**。
- 起始提交：`7641bb8`（9.11 周期入口与待执行请求）。
- 本提交不改变后续候选组装、最终检查、命令写入与结果发送。

## 一、迁移内容

`JtacCore::select_cycle_output(dt, cancel_available, cancel, input_source,
trace, scratch, sampling_hook)` 承载原 `update()` 的决策段，严格保留原代码
顺序：

1. 取消处理（身份匹配、已在停止时保留首次原因）；
2. 参数版本检查（含轨迹槽位一致性）；
3. Running/末端等待分支判断；
4. 路径与跟随保护；
5. 正常/终点候选准备；
6. 输出来源确定（Trajectory / Fault / Stopping / Hold）。

`CycleScratch` 集中保存本周期局部变量：输出来源、是否需要停止、候选时间
与段号、末点到达、待结案结果/故障细节、提交标记等。它是固定大小 POD，
每周期由核心覆盖写入，不是第二套状态机。

ROS `update()` 在原位置调用决策，并在之后提供非捕获 `CycleSamplingHook`
把虚拟 `sample_reference()` 接到核心，保持既有测试注入采样失败的能力；
决策后把核心导纳候选镜像到 `candidate_point_`，写入路径仍读核心缓冲。

## 二、必须保持的顺序

```
取消处理
→ 参数版本检查
→ 轨迹/终点等待判断
→ 路径与跟随保护
→ 候选准备
→ 输出来源确定
```

代码顺序没有为整齐而调整；多条件同时成立时只保留第一个原因。

## 三、验收对照

- [x] 取消与版本变化同时触发：核心测试同时制造取消匹配与参数版本变化，
      断言结果为 `Cancel`、状态机组状态为 Stopping，参数变化未抢占。
- [x] 路径与跟随超限同时触发：核心测试让反馈同时偏离名义参考与最后写入
      命令，断言第一原因为 `PathToleranceViolation`，且两项检查均记录失败。
- [x] 取消与等待超时同时触发：核心测试对比“无取消→
      `GoalTimeToleranceViolation`”与“同周期取消→`Cancel`”，确认取消优先。
- [x] 采样失败注入仍然有效：既有 `sampling_failure_at_speed_stops_before_result`
      通过宿主采样钩子保持原行为；生产默认仍调用核心唯一采样器。
- [x] 回放 19 场景、310 条与冻结基线逐条一致；观察流 303 条一致。

## 四、验证结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/portable
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/ros
JTAC_JOBS=8 bash tools/verify_replay.sh
python3 tools/compare_replay.py .artifacts/replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay --require-all
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 11 程序、212 用例通过；隔离审计通过 |
| ROS gtest | 548 用例（admittance 260 + moon 288），0 失败 |
| colcon 汇总 | 623 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

验证期间 `AdmittanceControllerTest.receive_message_and_publish_updated_status`
连续两次出现既有 1 ms 状态消息等待抖动；完整复跑通过。该测试与
`admittance_controller` 包不属于本提交改动范围，未修改测试或放宽等待。

## 五、边界

- 未改变决策之后的候选组装、最终检查、写入成功提交或失败回退。
- 未改变取消、参数变化、路径/跟随、等待超时的原因枚举与优先级。
- `CycleScratch` 不跨周期保存，不替代状态机、账本或停止运行状态。
- 没有新增实时分配：scratch、钩子与候选镜像都使用既有预分配缓冲。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

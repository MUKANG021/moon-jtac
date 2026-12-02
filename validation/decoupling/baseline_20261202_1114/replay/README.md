# 单周期录制与回放基线

本目录是第 0 步要求中的“测试专用录制入口”及其回放语料。录制器只存在于测试代码中，
不进入生产 RT 日志路径，也不改变任何控制决策。

## 入口

| 项目 | 位置 |
|---|---|
| 录制器 | [`src/moon_jtac_controller/test/jtac_replay_recorder.hpp`](../../../../src/moon_jtac_controller/test/jtac_replay_recorder.hpp) |
| 场景与测试 seam | [`src/moon_jtac_controller/test/test_moon_jtac_controller.cpp`](../../../../src/moon_jtac_controller/test/test_moon_jtac_controller.cpp) |
| 跨进程比较 | [`tools/compare_replay.py`](../../../../tools/compare_replay.py) |
| 验收入口 | [`tools/verify_replay.sh`](../../../../tools/verify_replay.sh) |

启用方式：

```bash
bash tools/verify_ros.sh                    # 先构建两个包
bash tools/verify_replay.sh                 # 再执行回放验收
```

`verify_replay.sh` 在独立进程中运行两次 `--gtest_filter=BaselineReplay.*`，分别写入
`process1/`、`process2/`，然后用 `compare_replay.py --require-all` 比较。未设置
`JTAC_REPLAY_DIR` 时，测试仍会在同一进程内运行两次并比较，只是不落盘。

## 采集内容

每个控制周期在 `update()` 返回后采集，采集点不在实时控制路径内：

- `dt`、`update_time_ns`、预约启动时间 `scheduled_start_ns`；
- `q_before`、`v_before`、速度状态接口是否可用；
- `GoalFeedbackSnapshot`：实际/期望/候选/最终命令、偏移、导纳候选与提交状态、
  FT 原始/补偿值及有效性、FT 新鲜度值/序列、外部变换 required/valid、
  三类参数版本、停止状态与原因、配置摘要；
- `ExecutionTrace`：周期来源、tau、提交前后时间、写入尝试、检查结果、
  任务原因与停止失败原因；
- `write_joint_positions()` 的每次接口调用内容与结果（最多 4 次，固定缓冲，
  不在实时路径分配）；
- `update()` 返回码（0 OK，1 ERROR）、目标身份/序列、结果数量、停止运行状态。

逐周期字段按清单要求覆盖输入、返回、写入尝试序列和状态快照。

## 确定性与非确定字段

每行记录为 `{"det": {...}, "nd": {...}}`：

- `det` 是确定性状态、命令和事件，重复运行必须逐字节一致；
- `nd` 单独保存运行时长、会话 ID、构建版本、快照序号、耗时统计、FT age 等
  预期变化字段，不参与比较。

`compare_replay.py` 跳过 meta 行和 `nd`，只比较 `det`。测试内部还会对同一驱动的
两次运行做同样的比较。

## 场景清单

`BaselineReplay.*` 共 19 个用例，覆盖清单要求的全部场景类别。每条记录的
`det.record` 为 `cycle` 或 `request`；`derivative_field_combinations` 只记录请求
字段组合与接收结果，其余场景记录周期。

| # | 场景 | 用例 | 实例 | 记录数 |
|---:|---|---|---|---:|
| 1 | 正常轨迹 | `BaselineReplay.normal_trajectory` | single | 203 |
| 2 | 位置/速度/加速度字段组合 | `BaselineReplay.derivative_field_combinations` | single | 6（请求） |
| 3 | 延迟首点 | `BaselineReplay.delayed_first_point` | single | 8（1 请求 + 7 周期） |
| 4 | 未来启动 | `BaselineReplay.future_start` | single | 4 |
| 5 | 过期启动 | `BaselineReplay.expired_start` | single | 2 |
| 6 | 非零速度取消 | `BaselineReplay.nonzero_velocity_cancel` | single | 14 |
| 7 | 末端等待取消 | `BaselineReplay.endpoint_wait_cancel` | single | 2 |
| 8 | 候选越限 | `BaselineReplay.candidate_limit` | single | 1 |
| 9 | 制动不可行 | `BaselineReplay.brake_infeasible` | single | 27 |
| 10 | 正常写失败→同周期停止成功 | `BaselineReplay.write_failure_same_cycle_stop` | single | 2 |
| 11 | 停止写失败 | `BaselineReplay.stop_write_failure` | single | 1 |
| 12 | 反馈不可用 | `BaselineReplay.feedback_unavailable` | single | 1 |
| 13 | FT 冻结 | `BaselineReplay.ft_freeze` | single | 7 |
| 14 | 变换断流 | `BaselineReplay.transform_interruption` | single | 7 |
| 15 | 停止确认超时 | `BaselineReplay.stop_confirmation_timeout` | single | 5 |
| 16 | 参数版本失配 | `BaselineReplay.parameter_version_mismatch` | motion/admittance/stop | 3 |
| 17 | 延迟取消 | `BaselineReplay.delayed_cancel` | single | 3 |
| 18 | 结果消费者滞后 | `BaselineReplay.result_consumer_lag` | single | 3 |
| 19 | 双实例交错执行 | `BaselineReplay.dual_instance_interleaving` | left/right | 11 |

结构化清单见 [manifest.json](manifest.json)。

## 实际执行结果

```text
BaselineReplay.*：19/19 通过
跨进程比较：PASS，19 个场景、310 条确定性记录完全一致
```

全量 ROS 测试（含 19 个回放用例）：`moon_jtac_controller` 170 个用例全部通过；
多次全量运行中曾两次出现旧导纳包
`AdmittanceControllerTest.receive_message_and_publish_updated_status` 失败，
中间一次全量复跑和最终全量测试步骤均 409/409 通过。该用例在
`test_admittance_controller.hpp:665` 只等待 1 ms 消息；单独复跑 10 次全部通过。
失败日志、失败 XML、单独复跑记录、干净复跑汇总和最终通过日志分别保留在
`../logs/ros_tooling_full_run.log`、`../logs/flake_test_admittance_controller.gtest.xml`、
`../logs/flake_isolated_10x.log`、`../logs/clean_rerun_results.json`、
`../logs/ros_tooling_final_test.log`，没有删除用例或放宽等待时间。普通 CMake 仍为
53 个用例、0 失败。

## 文件说明

```text
replay/
├── README.md              本说明
├── manifest.json          19 个场景、测试名、实例与非确定字段清单
├── compare.log            跨进程确定性比较输出
├── summary.json           两个进程的场景与记录数
└── <scenario>/run1.jsonl  录制语料（第二个进程的结果可由脚本重建）
```

`run1.jsonl` 每行包含完整的 `det` 和 `nd`；`nd` 中的会话 ID、构建版本、墙钟/单调
时钟与耗时统计是在提交时预期变化的字段。

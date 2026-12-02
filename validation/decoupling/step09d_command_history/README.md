# 第 9 步拆分 9.4：最终命令检查与成功写入后的历史

- 状态：**完成（最终检查与提交迁入核心，出口仍由 ROS 实现）**。
- 起始提交：`816ab1e`（9.3 同步命令出口）。
- 本步不改变检查顺序、写入尝试次数或冻结回放记录。

## 一、迁移内容

顺序保持不变：

```text
候选历史计算
→ 正常跟踪制动可行性检查
→ 最终命令检查
→ CommandSink 写入
→ 成功后更新正式历史与已写命令
```

- 新增 `JtacCore::prepare_checked_command(dt, require_normal_tracking, detail)`：
  使用核心候选缓冲计算候选历史、制动可行性和最终命令检查；只检查，
  不调用命令出口。
- 新增 `JtacCore::commit_written_command()`：出口接受后唯一一次提交正式
  历史、`last_commanded_` 和 `last_written_positions_`。
- 新增 `JtacCore::command_view()`：把核心候选缓冲以只读视图交给命令出口。
- `MoonJtacController::write_checked_command()` 只负责把候选数值复制到核心
  缓冲、调用出口、更新诊断序号/摘要和 ROS 消息镜像。

## 二、数据所有权变化

| 数据 | 变化 |
|---|---|
| 候选命令 `command_positions_/velocities_/accelerations_` | 核心纯缓冲，最终检查与出口都读取它 |
| `last_commanded_` | 核心新增纯 `JointCommand`，控制检查/快照读取核心值；ROS 消息仅镜像 |
| `last_written_positions_` | 成功更新从 ROS 出口移到 `commit_written_command()` |
| `output_command_` | 保留为 ROS 消息组装镜像，不再参与检查/历史 |
| 命令历史 | 仍由核心持有；只在出口接受后提交一次 |
| 命令序号/诊断摘要 | 仍由 ROS 层在成功提交后更新，时点不变 |

## 三、last_commanded 与 command_history 不合并

两者继续分开保存：

- 提交后位置含义一致，都对应最后成功接受的命令；
- `command_history_.velocity/acceleration` 是位置序列的离散差分；
- `last_commanded_.velocity/acceleration` 是实际写入的原始命令值。

因此不能把两者直接合并为一份状态。测试同时断言提交后位置一致、且
`last_commanded_` 的速度数组仍独立存在。

## 四、验收对照

- [x] 最终检查拒绝时，命令出口未被调用：
      `candidate_limit` 场景观察 `sink_called=false`；
      脚本出口用例区分最终检查拒绝与出口拒绝。
- [x] 出口拒绝时，正式历史不变：全部拒绝用例断言 history sequence、
      位置和最后命令快照均未改变。
- [x] 成功时，正式历史只提交一次：拒绝→接受、拒绝→拒绝→接受用例断言
      history sequence 只前进一步。
- [x] 制动边界附近的接受/拒绝结果一致：`brake_infeasible` 回放与冻结基线
      逐条一致，原有制动可行性用例全部通过。
- [x] 多次写入时，历史对应最后一次成功接受的命令：拒绝→接受用例断言历史
      位置等于第二次出口调用命令；三次尝试用例断言等于第三次。
- [x] 候选速度、加速度计算方式不变：仍使用原
      `compute_candidate_command_history`，回放逐条一致。

## 五、验证结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/step09d_portable
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/step09d_ros
JTAC_JOBS=8 bash tools/verify_replay.sh \
  .artifacts/step09d_ros/build .artifacts/step09d_ros/install \
  .artifacts/step09d_replay
python3 tools/compare_replay.py .artifacts/step09d_replay/process1 \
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

## 六、边界

- 未改变命令写入尝试次数、停止回退、原因优先级或目标终态。
- 候选数值复制到核心缓冲不分配：缓冲均在配置/激活期预分配。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

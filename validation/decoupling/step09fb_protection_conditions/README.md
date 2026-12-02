# 第 9 步拆分 9.6b：迁移保护与完成判断

- 状态：**完成（四项判断迁入核心，原因优先级不变）**。
- 起始提交：`2e265fd`（9.6a 轨迹采样）。
- 本提交不改变 `update()` 中检查的调用顺序。

## 一、迁移内容

`JtacCore` 新增并接管：

- `check_path_tolerance()`：实际反馈与名义参考比较；
- `check_following_protection()`：实际反馈与最后一次已写命令比较；
- `standard_goal_satisfied()`：实际反馈与名义终点比较；
- `completion_conditions_satisfied()`：最后已写命令与名义终点比较，
  同时单独检查实际速度。

控制器同名方法保留为薄委托，原调用位置和测试 helper 不变。
检查结果仍写回 `ExecutionTrace` 的 `path_check/following_check/goal_check/
completion_check`、故障关节/分量/误差/阈值。

## 二、保持的语义

- 路径容差比较名义参考，不使用导纳后候选。
- 跟随保护比较最后成功写入命令，不使用本周期候选。
- 目标容差和项目收尾条件分开判断：位置到位不自动等于收尾条件满足。
- 速度不可用时，速度检查返回 `NotReady`/`ToleranceUnavailable`，
  不用零速度冒充有效测量。
- 多项条件同时失败时的原因优先级仍由原 `update()` 代码块顺序决定。

## 三、新增验收用例

`tolerance_checks_at_boundary_and_unavailable_velocity`：

- 目标位置容差略小于限值通过，略大于限值拒绝，断言关节索引与分量；
- 路径容差恰好/略超边界，断言故障关节与 `PathPosition`；
- 速度来源 `Unavailable` 时目标/收尾速度检查返回 `NotReady`，
  不是零误差通过；
- 路径默认只启用位置检查，速度不可用不影响位置结果。

既有 `tolerance_checks_separate_goal_completion_and_following` 继续覆盖：
目标 vs 收尾、目标速度独立、收尾命令/速度独立、跟随保护使用已写命令。

## 四、验证结果

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 10 程序、182 用例通过；隔离审计通过 |
| ROS gtest | 517 用例（admittance 260 + moon 257），0 失败 |
| colcon 汇总 | 539 tests，0 errors/failures/skipped |
| `test_moon_jtac_controller` | 121/121 通过 |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 五、边界

- 保护/完成判断的算法仍是同一份 `check_tolerances`/`joint_error`；
  没有复制第二套容差实现。
- 故障字段、关节索引和原因优先级不变；回放逐条一致。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

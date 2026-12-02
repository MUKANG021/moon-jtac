# 第 9 步拆分 9.6a：迁移轨迹采样入口

- 状态：**完成（采样入口与参考数值状态迁入核心，算法不变）**。
- 起始提交：`ef0f5ab`（9.5 反馈快照与 final 锁存）。
- 本提交只迁移采样，不改变保护/完成判断。

## 一、迁移内容

- 新增 `JtacCore::sample_reference(trajectory, time, segment_index,
  at_trajectory_end)`：
  - 调用唯一一份 `TrajectorySampler::sample_into()`；
  - 写入核心参考 position/velocity/acceleration 缓冲；
  - 设置 `reference_acceleration_source_`；
  - 统一计算 `reference_acceleration_valid_ = sampled && 全部有限`。
- 控制器 `sample_reference()` 保留为测试注入 seam，只委托核心。
- `update()` 不再重复计算参考有效性；仍由原位置读取核心状态写 trace。
- 测试注入采样失败时显式清除核心参考有效性，避免沿用上一周期。

## 二、验收对照

- [x] 首次采样为零：既有首周期用例断言 `sampled_time=0`、tau 提交为 0、
      命令为轨迹首点。
- [x] 段边界：既有轨迹段索引/提交用例和 `test_trajectory_pure` 通过。
- [x] 末点：既有末端等待/到达末点用例通过；到达末点仍只进入末端等待。
- [x] 加速度来源：既有首周期用例断言 `Polynomial` 和参考加速度值。
- [x] 非有限输出：有效性计算从控制器移入核心，仍要求 `sampled` 且三个
      数组全部有限；采样失败/非有限时不进入候选执行。
- [x] 采样算法不变：仍调用同一个 `TrajectorySampler`，回放逐条一致。

## 三、验证结果

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 10 程序、182 用例通过；隔离审计通过 |
| ROS gtest | 516 用例（admittance 260 + moon 256），0 失败 |
| colcon 汇总 | 538 tests，0 errors/failures/skipped |
| `test_moon_jtac_controller` | 120/120 通过 |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

## 四、边界

- 未改变采样时间、段边界、末点冻结或加速度来源。
- 采样路径无新增分配；参考缓冲在配置期预分配。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 原始日志见 `logs/`，gtest XML 见 `ros/`，用例清单见 `test_index.tsv`，
  汇总见 `ros_results.json`。

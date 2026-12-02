# 第 8 步补充（四）：FT 输入实际数值检查

- 状态：**完成**。
- 起始提交：`6a1a558`（统一校验最终配置并限制关节容量）。
- 目标：宿主复用输入结构导致 `values_finite` 标志陈旧时，核心不能仅凭标志
  接受 NaN/Inf 的 FT 元数据。

## 修改

- `JtacCore::ingest_ft_freshness()` 在接口存在性检查之后、原有 valid/age/
  sequence 规则之前，对 `sample.valid`、`sample.age`、`sample.sequence`
  实际值做有限性检查。
- `values_finite=false` 仍作为宿主明确声明无效的依据；`values_finite=true`
  时核心仍拒绝任一非有限实际值，故障原因保持 `FtInputInvalid` /
  `CheckStatus::NotReady`。
- 原有判断顺序与阈值不变：`valid < 0.5` 拒绝、`age < 0` 未知、`age >
  max_age` 过期、`sequence < 0` 未知；未增加序列递增假设。

## 新增测试

扩展现有 FT 输入用例：

- `valid`、`age`、`sequence` 分别为 NaN、+Inf、-Inf，且 `values_finite=true`，
  全部拒绝。
- 三个值合法但 `values_finite=false`，继续拒绝。
- `age=0` 和 `age=max_age` 接受，`age > max_age` 拒绝。
- 缺失接口、未知年龄、未知序列仍按原原因拒绝。
- 每次拒绝后 `ft_freshness_valid_ == false`。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 10 个程序、174 用例全部通过 |
| ROS gtest | 547 用例（admittance 257 + moon 290），0 失败 |
| colcon 汇总 | 569 tests，0 errors/failures/skipped |
| `test_moon_jtac_controller` | 108/108 通过 |
| `test_moon_jtac_core_pure` | 23/23 通过（新增 1） |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步基线比较 | 19 类场景、310 条逐条一致 |
| 隔离审计 | 通过 |

## 说明

- 本次不修改 valid 的 `<0.5` 语义，也不新增序列递增检查；这些属于独立的
  行为变更。
- `read_ft_freshness()` 仍负责从硬件接口取值并标记来源；实际数值合法性由核心
  判定。
- 依赖证据见 `deps/pure_core_dependencies.txt`。

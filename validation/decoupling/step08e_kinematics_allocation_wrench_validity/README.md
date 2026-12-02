# 第 8 步补充（五）：运动学失败零分配与补偿力有效性

- 状态：**完成**。
- 起始提交：`6a1a558`（统一校验最终配置并限制关节容量）。
- 目标：
  1. 实时路径的运动学契约失败不再构造 `std::string`。
  2. 补偿力是否有效只取决于本周期滤波是否成功提交，不再被后续候选失败掩盖。

## 运动学契约错误

- `KinematicsContractError` 只保留 `stage` 与 `frame`，移除 `std::string reason`。
- 新增 `kinematics_contract_error_text(KinematicsContractStage) noexcept`：
  用 `switch` 返回字符串字面量，供非实时日志/测试使用。
- 所有失败分支只写枚举与帧标识；`InvalidTransform → InvalidInput` 等既有故障
  映射保持不变。
- 测试 `<< error.reason` 改为静态文本映射。

### 零分配测试

在 `test_admittance_runtime` 中加入限定区间的 `operator new` 计数：
- 预热后开启计数，只调用运动学契约或 `prepare()`，关闭计数后再断言。
- 运动学契约覆盖：正常、模型未就绪、关节输入非有限、正运动学查询失败、
  变换非有限/旋转不正交。
- `prepare()` 覆盖：正常、模型未就绪、关节输入非法、正运动学查询失败、
  变换非法、原始力非有限。
- 测试替身与测试数据均在计数区外构造。

## 补偿力有效性

- `AdmittanceRuleInput::prepare()` 先检查本周期 `filter_success_cycle() ==
  current_cycle()`，成功则复制补偿力并置 `compensated_valid=true`；
  之后再按原原因返回候选失败。
- 每次 `prepare()` 开始时仍清空 `wrench_sample_`，不会沿用上一周期标记。
- 候选失败仍返回原故障、积分候选仍不能提交、命令历史仍只在写入成功后更新；
  滤波已提交的状态和记忆继续保留。
- 测试经过生产 `AdmittanceRuleInput`（真实 KDL 插件、FT 接口与节点参数），
  不直接测试纯运行模块。

### 适配层测试

| 场景 | 补偿力有效 | 滤波推进 | 后续 |
|---|---|---|---|
| 正常路径，首周期 20 N | 是（10 N） | 是 | 候选返回 None |
| 下一周期输入归零 | 是（5 N） | 是 | 记忆来自上一次成功处理 |
| 滤波成功，输出映射尺寸失败 | 是（10 N） | 是 | 返回 `InvalidInput` |
| 滤波成功，位置偏移限值拒绝 | 是（10 N） | 是 | 返回 `AdmittanceLimit` |
| 原始力非有限 | 否 | 否 | 返回 `InvalidInput` |
| 外部变换在滤波前不可用 | 否 | 否 | 返回 `KinematicsFailure` |

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 10 个程序、176 用例全部通过 |
| ROS gtest | 553 用例（admittance 259 + moon 294），0 失败 |
| colcon 汇总 | 575 tests，0 errors/failures/skipped |
| `test_admittance_runtime` | 11/11（新增 2 个零分配用例） |
| `test_moon_jtac_controller` | 112/112（新增 4 个适配层用例） |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步基线比较 | 19 类场景、310 条逐条一致 |
| 隔离审计 | 通过 |

## 说明

- 验证期间既有 `AdmittanceControllerTest.receive_message_and_publish_updated_status`
  出现一次已知 1 ms 时序抖动；完整复跑通过，未修改测试或降低覆盖。
- 零分配测试只对被测调用区间计数，不复用 GTest/日志/测试数据构造的分配。
- 依赖证据见 `deps/pure_runtime_dependencies.txt`。

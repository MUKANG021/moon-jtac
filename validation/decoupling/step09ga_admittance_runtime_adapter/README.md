# 第 9 步拆分 9.7a：纯导纳运行接入

- 状态：**完成（新增无 ROS 的 AdmittanceInput 实现）**。
- 起始提交：`3535b7c`（9.6b 保护与完成判断）。
- 本提交只做接入适配，不迁移候选准备。

## 一、新增实现

`admittance_runtime_adapter.hpp/.cpp`：

- `AdmittanceRuntimeAdapter` 实现纯 `AdmittanceInput`；
- 内部只持有一个 `admittance_controller::AdmittanceRuntime`；
- 运动学由宿主实现 `KinematicsModel` 并通过引用注入；
- 参数、滤波、积分、限值检查和候选生成全部调用同一 `AdmittanceRuntime`；
- 只做输入尺寸/有限性适配、原始/补偿力诊断和故障细节转发；
- 外部基座变换由宿主以纯快照传入，适配器不访问 TF 或 ROS。

没有复制滤波、积分或限值算法。

## 二、测试

新增 `test_admittance_runtime_adapter`：

- 使用真实 `AdmittanceRuntime` 和测试运动学完成 prepare/commit；
- 候选修正非零，证明实际进入运行层；
- `discard_candidate()` 后不能提交上一周期候选；
- 位置修正限值极小导致候选失败时，滤波已成功提交的补偿力仍然有效；
- 原始/补偿 frame 与故障细节正确转发。

## 三、验证结果

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 11 程序、184 用例通过；隔离审计通过 |
| ROS gtest | 519 用例（admittance 260 + moon 259），0 失败 |
| colcon 汇总 | 542 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

> `AdmittanceControllerTest.publish_status_success` 首次运行出现既有
> 1 ms 消息等待时序抖动；完整复跑通过，未修改测试或放宽等待。

## 四、边界

- 未改变 ROS 生产适配器或控制周期；本提交只新增纯接入实现和测试。
- 新增源文件加入纯 `moon_jtac_core`/portable 目标，无 ROS 依赖。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。

# 第 9 步拆分 9.7b：迁移正常候选准备

- 状态：**完成（正常候选准备迁入核心，ROS 只读接口）**。
- 起始提交：`aafe58e`（9.7a 纯导纳运行接入）。
- 本提交不改变终点候选和最终命令流程。

## 一、迁移内容

`JtacCore::prepare_normal_candidate(dt, input_source, trace, detail)`：

- 检查核心参考/命令缓冲尺寸，复制名义参考并计算参考摘要；
- 导纳关闭：候选直接等于名义参考，不调用导纳运行层；
- 导纳开启：
  - 按原位置通过纯 `CycleInputSource` 读取 FT 元数据；
  - 核心执行 `ingest_ft_freshness` 验证；
  - 通过后才读取原始六维力；
  - 填充纯 `AdmittanceCycleInput` 并调用注入的 `AdmittanceInput::prepare`；
  - 候选数值写入核心 `admittance_candidate_`，命令缓冲只在本周期使用；
  - 采集原始/补偿力、变换状态、故障细节和力退出检查。
- 核心新增纯 `command_hash(JointCommandView)`，参考摘要与原算法一致。
- 控制器 `prepare_normal_candidate()` 改为薄委托；ROS 消息
  `candidate_point_` 仅镜像已生成候选。

## 二、ROS 边界

- ROS 层只负责：读取 FT valid/age/sequence 接口、读取原始六维力、
  AdmittanceInput 的 ROS 实现、消息镜像。
- 核心不访问 ROS 传感器、TF 或消息类型。
- 滤波、积分、限值仍全部在 `AdmittanceRuntime`；没有复制算法。

## 三、验收对照

- [x] 导纳关闭时，候选等于原名义轨迹候选：既有回放与导纳关闭用例通过。
- [x] 导纳开启时使用真实纯运行模块：新增核心测试注入
      `AdmittanceRuntimeAdapter` + 测试宿主运动学，走真实 `AdmittanceRuntime`，
      断言候选修正非零、滤波补偿力有效。
- [x] 滤波成功、候选失败时补偿力仍有效：适配器测试覆盖限值失败但
      `compensated_valid=true`；核心路径同样保留该诊断。
- [x] 写入前不提交导纳积分：prepare 只生成候选，`commit_candidate()` 仍在
      最终命令写入成功后调用；既有规则用例通过。
- [x] 回放逐条一致：19 场景、310 条。

## 四、验证结果

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 11 程序、185 用例通过；隔离审计通过 |
| ROS gtest | 520 用例（admittance 260 + moon 260），0 失败 |
| colcon 汇总 | 543 tests，0 errors/failures/skipped |
| 回放 `run1` 对冻结基线 | 19 场景、310 条逐条一致 |
| 观察流跨进程 | 19 场景、303 条一致 |

> `AdmittanceControllerTest.publish_status_success` 出现过既有 1 ms 消息等待
> 时序抖动；完整复跑通过，未修改测试或放宽等待。

## 五、边界

- 未改变检查顺序、候选提交时点或导纳算法。
- 冻结基线 `baseline_20261202_1114/` 未覆盖、未修改。

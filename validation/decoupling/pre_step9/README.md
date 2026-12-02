# 进入第 9 步前的验收汇总

- 分支：`codex/jtac-core-decoupling`。
- 范围：第 8 步核心壳完成后发现的七项问题。
- 本汇总对应提交：`b0b87bc`（最后一项修复）。

## 七项修复

| # | 问题 | 提交 | 验收记录 |
|---|---|---|---|
| 1 | 停用/清理清空未送达结果 | `5f5b591` | `step08a_result_retention/` |
| 2 | 结果确认只用槽位号 | `c2c5876` | `step08b_result_receipt/` |
| 3 | 核心配置入口校验不完整 | `6a1a558` | `step08c_configuration_validation/` |
| 4 | FT 输入只信任 `values_finite` | `96aeac4` | `step08d_ft_finite_input/` |
| 5 | 运动学错误在实时路径分配 | `c4a09b7` | `step08e_kinematics_allocation_wrench_validity/` |
| 6 | 候选失败掩盖已提交的滤波结果 | `c4a09b7` | 同上 |
| 7 | 配置与运行层修正限值规则不一致 | `b0b87bc` | `step08f_correction_limit_rule/` |

每项记录均包含：修改内容、回归用例、执行命令、测试范围与实际结果。

## 执行命令与结果

```bash
bash tools/verify_portable.sh
bash tools/verify_ros.sh
bash tools/verify_replay.sh
python3 tools/compare_replay.py .artifacts/replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay --require-all
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 10 个程序、178 用例全部通过；隔离审计通过 |
| ROS gtest | 556 用例（admittance 260 + moon 296），0 失败 |
| colcon 汇总 | 578 tests，0 errors/failures/skipped |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步冻结基线 | 19 类场景、310 条逐条一致 |
| 控制器零分配用例 | 通过（含参数刷新路径） |

## 第 9 步前条件核对

- [x] 七项问题均有修复提交和可识别的回归用例。
- [x] 正常路径、命令写入/提交顺序、同周期停止回退保持：
      既有控制器用例全部通过，回放记录与第 0 步基线逐条一致。
- [x] 结果身份、重复确认、发送失败、生命周期交错：
      `step08a`/`step08b` 的纯账本与 ROS 生命周期用例通过。
- [x] 纯核心独立拒绝非法配置与非有限输入：
      `step08c` 配置验证、`step08d` FT 实际值用例通过。
- [x] 运动学错误路径的限定分配检查通过：`step08e` 两个零分配用例，
      以及控制器既有的 history/recovery/status 零分配用例。
- [x] 新验收记录包含提交号、执行命令、测试范围与实际结果。

## 基线处理

- 第 0 步冻结回放基线 `baseline_20261202_1114/` 未覆盖、未修改。
- 新增故障场景的预期结果保存在各自 `step08*/` 验收目录中，不写入冻结基线。
- 验证期间既有 `AdmittanceControllerTest.receive_message_and_publish_updated_status`
  出现过已知 1 ms 时序抖动；完整复跑通过，未修改测试或降低覆盖。

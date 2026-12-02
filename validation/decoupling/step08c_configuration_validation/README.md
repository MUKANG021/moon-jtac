# 第 8 步补充（三）：配置入口统一校验

- 状态：**完成**。
- 起始提交：`c2c5876`（结果确认改用领取凭据）。
- 目标：直接构造 `JtacConfiguration` 的调用者不得绕过校验；关节容量、数值
  有限性和失败后状态必须与参数构建器一致。

## 修改

### 统一验证入口

- 新增 `validate_jtac_configuration(const JtacConfiguration &,
  ConfigurationError &)`，作为最终配置的唯一合法性入口。
- `build_jtac_configuration()` 在提交前调用；`JtacCore::configure()` 对直接
  构造的配置调用同一入口。构建器保留输入长度/类型转换和逐字段诊断，最终
  合法性由验证器决定。
- 校验范围：
  - 关节结构：非空、名称非空、无重复、数量不超过 16。
  - 数组：长度为空或等于关节数，数值有限；速度/加速度/容差类非负。
  - 位置边界：上下界成对存在且下界不大于上界。
  - 时间与周期：有限非负，周期上下界关系；轨迹点数和时长上限为正。
  - 接管/轨迹容差：有限非负，保留 0 表示关闭的现有语义。
  - FT：最大年龄有限正数，力/力矩阈值有限非负，力退出开关一致。
  - 停止：配置状态与减速度一致，减速度/容差/时间合法，上下界成对有序。
  - 导纳：按来源验证，限值数组与逐关节覆盖使用统一规则。

### 导纳来源

- `JtacConfiguration` 新增 `AdmittanceConfigurationSource{Inline, Injected}`，
  构建器按输入固化。
- `Inline` 验证完整导纳数值、逐关节限值和运动学字段。
- `Injected` 只验证 JTAC 顶层配置；数值/运动学由注入对象负责，核心在
  `configure()` 中检查对象存在且 `configure()` 成功。

### 容量与快速失败

- 新增 `kMaxJtacJoints = 16`；固定容量快照的 `kMaxFeedbackJoints` 直接引用
  同一常量，不再维护第二个数值。
- `publish_takeover_state()` 在关节数超容量时发布显式无效快照，不向固定容量
  数组复制；`make_start_state()` 在超容量时拒绝读取。
- 配置失败统一经 `reset_configuration_after_failure()`：回到未配置状态，清空
  配置、关节名、导纳使能/版本、帧名和全部数值缓冲，不留下“旧名称、空缓冲”。
- `ingest_joint_feedback()` 在未配置或缓冲尺寸不符时返回 `false`，不复制；
  `ingest_ft_freshness()` 在未配置时返回无效输入。
- 活动期配置被拒绝、未送达结果阻止配置时保持现有有效状态不变。

## 新增测试

- 纯配置：16 关节通过、17 关节拒绝；直接验证拒绝 NaN 容差/周期/FT 年龄、
  重复关节名、数组长度错误、位置上下界反转或不成对、停止配置不一致、
  stop 上下界不成对。
- 纯配置：Inline 模式验证完整导纳并可拒绝非法质量；Injected 模式不要求
  本结构携带导纳字段。
- 纯核心：16 关节配置并激活成功；17 关节直接配置被拒绝；NaN/Inf 配置、
  重复名称、数组长度错误、上下界反转/不成对、停止不一致均拒绝。
- 纯核心：失败后未配置、无残留缓冲，输入入口返回失败；活动期配置拒绝保留
  现有状态；失败后仍可重新配置和激活。
- 纯核心：Inline 与 Injected 导纳模式；注入对象缺失或配置失败分别返回
  `AdmittanceUnavailable` / `AdmittanceConfigureFailed`。
- AddressSanitizer 构建运行纯配置与纯核心用例，确认容量边界复制无越界。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 10 个程序、173 用例全部通过 |
| ROS gtest | 546 用例（admittance 257 + moon 289），0 失败 |
| colcon 汇总 | 568 tests，0 errors/failures/skipped |
| `test_moon_jtac_controller` | 108/108 通过 |
| `test_moon_jtac_configuration_pure` | 12/12 通过 |
| `test_moon_jtac_core_pure` | 22/22 通过 |
| AddressSanitizer | 配置 12 + 核心 22 用例，无 sanitizer 报告 |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步基线比较 | 19 类场景、310 条逐条一致 |
| 隔离审计 | 通过；纯配置/容量常量不含 ROS 令牌 |

## 说明

- 验证期间既有 `AdmittanceControllerTest.receive_message_and_publish_updated_status`
  再次出现一次已知 1 ms 时序抖动；随后完整复跑通过，未修改测试或降低覆盖。
  该用例必须通过 `tools/verify_ros.sh` 的参数环境运行。
- 直接调用 `configure()` 的宿主必须传入经过 `build_jtac_configuration()` 或
  `validate_jtac_configuration()` 的配置；核心会在入口再次校验。
- 依赖证据见 `deps/pure_configuration_dependencies.txt`。

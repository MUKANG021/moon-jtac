# 第十步前修复：FT 输入有效性与序列号范围

- 状态：**完成（代码、测试与验证记录；尚未提交，等待验收）**。
- 起始提交：`09cb0da`（第 9 步最终放行）。
- 范围：只修复 `JtacCore::prepare_normal_candidate()` 的 FT 输入校验，
  不改变正常/停止/故障路径的既有顺序。

## 一、问题与修复

### 1. 序列号在范围校验前转换为整数（P1）

原实现先执行 `static_cast<uint64_t>(metadata.sequence)`，随后才在
`ingest_ft_freshness()` 检查实际有限性。`sequence = 1e30`（有限但超出
`uint64_t`）或宿主保留陈旧 `values_finite=true` 的 `+Inf`，都会在转换处
触发未定义行为。修复：

- 新增 `ft_sequence_representable()`：先检查 `std::isfinite`、`>= 0`、
  严格 `< 2^64`，通过后才执行转换。
- 上界使用 `2^64` 而不是 `double(UINT64_MAX)`：后者舍入为 `2^64`，
  作为含等号上界仍会让 `static_cast<uint64_t>(2^64)` 产生 UB。
- 不可表示或非有限的值不做转换，按“数值不可用”交给
  `ingest_ft_freshness()` 的既有 `FtInputInvalid`/`NotReady` 分支拒绝。
- `2^64 - 2048`（最大可表示 double）仍可正常转换；测试断言其转换结果。

### 2. 原始六维力未使用 `WrenchView::raw_valid`（P1）

原实现只检查 `read_wrench()` 是否成功，随后把 `wrench.raw` 直接送入导纳
准备。非 ROS 宿主可以成功返回视图但以 `raw_valid=false` 表示无效、陈旧或
占位数据；若数值恰好有限，现有数值检查仍会通过，无效力数据就会参与滤波/
积分。修复：

- 需要 FT 的路径同时要求：**读取成功、`raw_valid=true`、六个分量实际有限**。
- `raw_valid=false`：按 `InvalidInput`/`InputError` 拒绝，`component=-1`；
  分量非有限：记录实际 `component/value` 后同样拒绝。
- 校验位于 `admittance_input_->prepare()` 之前，拒绝时不调用 prepare/commit，
  轨迹时间不推进；调用方按既有规则在同一周期写入停止命令并按停止闭环结案。
- 空 `ft_sensor_name()` 的测试注入实现没有硬件 FT，不读取六维力，保留这
  一明确例外。

## 二、验收对照

- [x] 超范围有限值（`1e30`）、`+Inf`/`-Inf`（宿主 `values_finite` 仍为
      true）、`NaN`、恰好 `2^64` 均被明确拒绝；最大可表示值正常准备：
      `JtacCoreAdmittanceTest.ft_sequence_is_validated_before_uint64_conversion`。
- [x] 被拒绝时 `admittance_candidate_prepared_=false`，计数包装的
      prepare/commit 均为 0，命令缓冲不变：滤波/积分未因该候选推进。
- [x] 完整周期入口同样拒绝超范围序列号：首周期不提交轨迹/导纳候选，
      同周期写入停止，终态 Aborted/FtInputInvalid：
      `JtacCoreFullLoopTest.out_of_range_ft_sequence_rejects_candidate_and_stops`。
- [x] 读取成功、`raw_valid=false`、六维值有限：候选被拒绝并按既有规则在
      同一周期写入停止；导纳 prepare/commit 均为 0，终态
      Aborted/InvalidInput：
      `JtacCoreFullLoopTest.invalid_raw_wrench_rejects_candidate_and_stops`。
- [x] `raw_valid=true` 但分量非有限：拒绝并记录分量；有效视图仍正常准备：
      `JtacCoreAdmittanceTest.raw_wrench_validity_is_enforced_before_admittance`。
- [x] 冻结回放与追加边界场景结果不变；无新增生产依赖或分配。

## 三、验证结果

```bash
JTAC_JOBS=8 bash tools/verify_portable.sh .artifacts/step09fix_ftinput_portable
JTAC_JOBS=8 bash tools/verify_replay.sh
python3 tools/compare_replay.py .artifacts/replay/process1 \
  validation/decoupling/baseline_20261202_1114/replay \
  --require-all --baseline-only
JTAC_JOBS=8 bash tools/verify_ros.sh .artifacts/step09fix_ftinput_ros
# 独立 ASAN/UBSAN Debug 构建（不以性能门槛验收）
cmake -S standalone -B .artifacts/step09fix_ftinput_asan -DCMAKE_BUILD_TYPE=Debug \
  -DBUILD_TESTING=ON \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
cmake --build .artifacts/step09fix_ftinput_asan -j8
ctest --test-dir .artifacts/step09fix_ftinput_asan
```

| 项目 | 实际结果 |
|---|---|
| 普通 CMake | 11 程序、237 用例通过；隔离审计通过 |
| ROS gtest | 578 用例（admittance 260 + moon 318），0 失败 |
| colcon test-result | 601 tests，0 errors/failures/skipped |
| 冻结回放 | 19 场景、310 条逐条一致 |
| 完整回放 | 22 场景、731 条 `run1` 一致 |
| 观察流 | 22 场景、724 条一致 |
| ASAN + UBSAN | 11/11 程序通过 |

## 四、已知测试抖动

修复过程中一次中途 `verify_ros.sh` 运行里，
`AdmittanceControllerTest.receive_message_and_publish_updated_status` 出现
一次 `received_msg` 等待超时（`test_admittance_controller.hpp:667`）；
随后单独重跑 admittance_controller 的 12 个 ctest 程序、以及最终完整
`verify_ros.sh` 重跑均为 0 失败（最终结果见 `logs/verify_ros.log`）。该
测试与本次改动不在同一包或代码路径，未修改测试或阈值。

## 五、产物

- 原始日志：`logs/`（portable、replay、冻结基线比较、ROS、ASAN/UBSAN）。
- ROS gtest XML：`ros/`。
- 依赖说明：`deps/fix_dependencies.txt`。

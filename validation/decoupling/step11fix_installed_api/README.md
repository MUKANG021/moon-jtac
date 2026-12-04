# 第 11 步补丁：纯安装前缀的公开接口与可链接实现保持一致

- 状态：**已修复并验收**。纯安装前缀不再暴露只有 ROS 插件才实现的函数。
- 基准提交：`a657d1c`（第 11 步独立构建、安装导出和宿主示例）。

## 一、缺陷

纯安装清单包含 `moon_jtac_controller/result_mapping.hpp`，其中声明：

```cpp
ActionResult map_action_result(
  GoalOutcome outcome, admittance_controller::StopReason original_reason,
  admittance_controller::StopReason stop_failure_reason);
```

实现位于 `src/result_mapping.cpp`，包含 `control_msgs/action/
follow_joint_trajectory.hpp`，只编入 ROS 插件，不在四个纯静态库中。因此非
ROS 消费者可以包含该头并成功编译，但调用时链接失败。

安装前缀中的链接复现：

```text
/usr/bin/ld: probe.cpp:(.text+0x32): undefined reference to
  `moon_jtac_controller::map_action_result(moon_jtac_controller::GoalOutcome,
  admittance_controller::StopReason, admittance_controller::StopReason)'
collect2: error: ld returned 1 exit status
```

`logs/prefix_link_probe.log`。原有 `core_consumer` 只验证配置和核心构造，
没有调用该接口，所以此前未暴露。

## 二、修改

按“Action 错误码映射留在 ROS 层”的既有职责划分处理：

1. 从 `standalone/CMakeLists.txt` 的 `MOON_PURE_HEADERS` 移除
   `result_mapping.hpp`。ROS 包仍通过 `install(DIRECTORY include/ ...)` 安装
   并提供该头，ROS 插件、ROS 测试和 Action 结果映射行为不变。
2. 新增 `tools/check_installed_api.py`：从所有安装头中提取命名空间作用域的
   自由函数声明，逐一检查四个安装静态库的已定义符号；缺失即失败。
3. `tools/verify_install.sh` 增加：
   - ROS 适配头（含 `result_mapping.hpp`）不得出现在纯前缀；
   - 运行上述声明/定义审计；
   - 审计自检：向安装副本注入一个只有声明、没有定义的头，审计必须失败，
     防止审计变成永远通过。
4. 更新 `docs/core_contract.md` 第 15 节和
   `validation/decoupling/step11_install_export/README.md` 的安装约定。

本次没有选择“把映射拆成不依赖 ROS 的实现”：当前错误码映射只服务 ROS
Action 结果，纯宿主没有调用方；若以后需要，应先拆出独立实现、加入纯库，并
增加调用该映射的安装消费者测试，而不是只把头放进安装前缀。

## 三、验收

审计在修复前的安装前缀上先失败，修复后通过：

```text
# 修复前：.artifacts/step11_installcheck/prefix
declared but not defined in installed libraries: moon_jtac_controller/result_mapping.hpp:67: map_action_result
checked 44 free-function declarations in 34 installed headers against 4 archives

# 修复后：.artifacts/step11fix_install/prefix
checked 43 free-function declarations in 33 installed headers against 4 archives
```

完整安装验收：`bash tools/verify_install.sh .artifacts/step11fix_install`

| 项目 | 实际结果 |
|---|---|
| 独立入口 ctest | 12/12 通过 |
| 纯安装头 | 33 个；`result_mapping.hpp` 及其他 ROS 适配头均不存在 |
| 公开接口审计 | 43 个自由函数声明全部在安装库中有定义 |
| 审计自检 | 注入未实现声明后审计按预期失败 |
| 移动安装目录消费者 | `core_consumer`、`admittance_consumer` 构建并运行成功 |
| 仅导纳消费者 | 仍只链接 `libjtac_portable_admittance.a` |
| 安装树依赖审计 | 无源码绝对路径、ROS include、ROS 运行依赖或 GTest |
| ROS 回归 | `bash tools/verify_ros.sh`：608 tests，0 errors/failures/skipped |

ROS 侧未改动：ROS 安装树仍包含 `result_mapping.hpp`，
`libmoon_jtac_controller.so` 仍导出 `map_action_result`，ROS 插件、测试和
Action 结果映射行为不变（`logs/ros_mapping_retained.log`）。

## 四、边界

- 该修复不改变任何控制行为、命令写入/提交顺序或协议字段。
- 纯前缀现在只提供“声明与定义都在纯库中”的接口；这是安装契约，不是对
  ROS 映射接口的删除。
- 真正的无 ROS 容器验收随后已在
  [step11_rosfree_container](../step11_rosfree_container/) 完成；该验收包含
  本次审计，不改变本补丁的控制行为边界。

## 五、产物

- `logs/prefix_link_probe.log`：修复前安装前缀的未定义引用。
- `logs/audit_prefix_before_fix.log`：审计在修复前前缀上定位到
  `map_action_result`。
- `logs/audit_prefix_after_fix.log`：修复后审计通过。
- `logs/verify_install.log`、`logs/ctest_summary.log`：完整安装验收与测试结果。
- `logs/verify_ros.log`、`logs/verify_ros_summary.log`：ROS 回归结果。
- `logs/ros_mapping_retained.log`：ROS 安装树仍提供映射头和导出符号。

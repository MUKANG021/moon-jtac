# 第 12 步合并前：legacy 插件冲突与旧包逐项处置

- 状态：**两项合并前检查已关闭**；第 12 步合包已按本记录实施，结果见
  [step12_merge](../step12_merge/)。本记录保留当时的冲突分析、验收方法和
  旧包文件处置表。
- 提交：`2e65d468098a39c481ad6dda1c8cfd0ab714fce9`
  （`codex/jtac-core-decoupling`）。

## 一、同名 legacy 插件冲突

### 1. 已核实的事实

- 仓库插件 XML 与系统
  `/opt/ros/humble/share/admittance_controller/admittance_controller.xml`
  内容相同：class name `admittance_controller/AdmittanceController`、C++ type
  `admittance_controller::AdmittanceController`、base
  `controller_interface::ChainableControllerInterface`，library path 都是
  `admittance_controller`（`logs/system_plugin_facts.log`）。
- 系统包已安装 `libadmittance_controller.so`，并在 ament 索引中注册
  `controller_interface__pluginlib__plugin/admittance_controller`。
- pluginlib 通过 `ament_index_cpp::get_resources()` 获取所有 provider；返回
  类型是按包名排序的 `std::map`。`determineAvailableClasses()` 对同名 class
  使用 `classes_available.insert(...)`，**先处理的声明获胜**
  （`logs/pluginlib_mechanism.log`）。
- 当前 `tools/verify_ros.sh` 只检查同名包前缀。这个检查在双包结构下掩盖了
  系统包：工作区有同名 `admittance_controller` 包，系统包被 overlay 隐藏。
  合包后工作区不再提供该包名，系统的 `admittance_controller` 与新的
  `moon_jtac_controller` 会同时声明同一个 class；包名排序使系统声明先被
  处理，从而继续加载系统库。
- 用合成前缀复现了该顺序：同时提供系统 XML 和声明
  `library path="jtac_legacy_admittance_ros"` 的 `moon_jtac_controller` XML
  时，pluginlib 解析结果仍是系统 manifest、系统包和
  `/opt/ros/humble/lib/libadmittance_controller.so`
  （`logs/two_providers_order.log`）。

### 2. 决定

- 默认保留原插件 class name、C++ type 和 base class，兼容既有配置。
- 合包后的 legacy 目标使用独立库名 `jtac_legacy_admittance_ros`，插件 XML
  的 `<library path>` 指向该库，XML 由 `moon_jtac_controller` 导出。
- **部署环境不得同时提供另一个 `admittance_controller/AdmittanceController`
  声明**。不能依靠 overlay 顺序或插件加载成功选择实现；系统旧
  `admittance_controller` 包必须从验收/部署 underlay 移除或不可发现。
- 本机系统旧插件的实际提供者是 `ros-humble-admittance-controller`
  （`logs/system_package_provider.log`）。验收和部署环境不得安装该包，
  `/opt/ros/humble/share/admittance_controller` 与对应 ament 索引项都应
  不存在。不要用空同名包 shadow 作为最终证明：它只隐藏系统包，没有解决
  两个真实 provider 的部署冲突。
- 如果外部环境无法移除旧包，则不能继续使用原插件 ID；必须显式迁移到新的
  lookup name。两种 provider 共存时无法安全地保留原 ID。
- 合包验收必须同时证明：
  1. 环境里只有 `moon_jtac_controller` 声明该 class；
  2. pluginlib 的 manifest 指向
     `.../share/moon_jtac_controller/jtac_legacy_admittance.xml`；
  3. 解析出的库文件是 `libjtac_legacy_admittance_ros.so`；
  4. 实例真正映射的是该 `.so`，而不是
     `/opt/ros/humble/lib/libadmittance_controller.so`。
  不以“加载成功”“包前缀正确”或搜索顺序作为来源正确的依据。

### 3. 验收工具

新增 `tools/plugin_origin_probe/`：用 pluginlib 实际解析指定 class，打印
所有候选 XML、胜出 manifest、声明包、解析库路径，加载实例后用 `dladdr`
和 `/proc/self/maps` 检查真正映射的共享库。

新增 `tools/check_plugin_origin.sh`：先扫描
`controller_interface__pluginlib__plugin` 索引，要求该 class 的声明包只有
预期包；再构建并运行探针，核对 package/manifest/library 和实际映射库；
`--forbid-package` 可显式要求旧包不可发现。

第 12 步的验收命令（合包后）：

```bash
source /opt/ros/humble/setup.bash
source .artifacts/ros/install/local_setup.bash
tools/check_plugin_origin.sh \
  --class admittance_controller/AdmittanceController \
  --expect-package moon_jtac_controller \
  --expect-library libjtac_legacy_admittance_ros.so \
  --expect-manifest /share/moon_jtac_controller/jtac_legacy_admittance.xml \
  --forbid-package admittance_controller
```

当前双包结构下已用同一工具验证机制（此时预期包仍是工作区的
`admittance_controller`）：

- 正例：`logs/origin_positive_check.log`、`logs/origin_positive_probe.log`，
  manifest 指向工作区、库为工作区 `libadmittance_controller.so`，实际映射库
  一致，`origin_check=PASS`。
- 反例 1（只有系统包，按合包预期检查）：
  `logs/origin_negative_system.log`，provider 扫描拒绝系统
  `admittance_controller`。
- 反例 2（工作区存在，但要求旧包不可发现）：
  `logs/origin_negative_forbid.log`，`forbidden package is still
  discoverable`。
- provider 顺序复现：`logs/two_providers_order.log`。

这些正反例证明：工具检查的是声明来源和实际加载库，不是“加载成功”。

## 二、旧包逐项处置清单

`legacy_file_disposition.tsv` 覆盖 `src/admittance_controller` 的全部
受版本控制文件，字段为：

| 字段 | 内容 |
|---|---|
| `original_path` | 原文件路径 |
| `disposition` | `迁入`、`废弃` 或 `历史保留` |
| `new_path_or_target` | 新路径、构建目标或合并目标 |
| `compatibility` | 插件 ID、参数前缀、头路径、资源查找等要求 |
| `acceptance` | 对应测试或检查项 |

统计（`logs/disposition_check.log`）：

```text
迁入: 50
废弃: 2
历史保留: 2
table rows: 54; tracked files: 54
disposition check passed
```

- `废弃`：`CMakeLists.txt`、`package.xml`，内容分别并入统一包构建和包清单。
- `历史保留`：`CHANGELOG.rst`、`doc/userdoc.rst`，迁到
  `docs/legacy/admittance_controller/`，不安装、不参与构建。
- 其余 50 个文件迁入统一包：纯算法/执行/轨迹与测试保持单源，legacy ROS
  控制器、KDL 适配、参数生成、插件 XML、测试硬件和测试资源进入 ROS 兼容
  部分；`admittance_controller.xml` 改写为
  `jtac_legacy_admittance.xml`，库名改为 `jtac_legacy_admittance_ros`。
- 参数生成文件保留参数前缀 `admittance_controller`，但使用独立 CMake target
  和生成头布局；测试参数资源同时保留该前缀。
- 旧包没有独立的共享状态库；`jtac_test_hardware` /
  `jtac_test_hardware_state` 已经属于 `moon_jtac_controller`，不在本表范围。
- 所有迁入文件保留原有版权头和许可证；`package.xml` 的维护者/许可证信息
  在合并时保留，不重新授权。
- 第 12 步必须在同一提交中更新 standalone 和 ROS 两套 CMake 的源码路径；
  `src/` 仍只保留一份算法实现，不复制到统一包。

校验命令：

```bash
python3 tools/check_legacy_disposition.py
python3 tools/check_legacy_disposition.py --require-targets  # 合包后
# 删除旧包后仍可按冻结清单复核：
python3 tools/check_legacy_disposition.py \
  --tracked-list validation/decoupling/step12_premerge/legacy_tracked_files.txt
```

校验器要求每个受控文件恰好出现一次、处置值合法、目标字段非空；缺失文件
直接失败。已做变异检查：删除一行后检查器报缺失文件并返回非零
（`logs/disposition_mutation.log`）。第 12 步删除旧包前必须先通过该检查。
`tools/verify_ros.sh` 已接入该检查（使用冻结清单），本次 ROS 回归
608 tests 通过并执行了处置检查（`logs/verify_ros.log`）。

首轮 ROS 回归复现了既有的
`AdmittanceControllerTest.receive_message_and_publish_updated_status`
1 ms 状态消息等待抖动；同一提交重跑 608 tests 全通过，未修改该测试或阈值。

## 三、边界

- 本记录写成时合包尚未实施；当时 `jtac_legacy_admittance_ros` 目标不存在。
  合包和该目标已在第 12 步实施，探针的合包预期值在
  [step12_merge](../step12_merge/) 中执行并通过。
- 原 `admittance_controller` 包当时仍是 ROS 构建的一部分；第 12 步已删除。
- 探针和检查脚本只用于 ROS 验收，不进入纯安装导出。
- `--require-targets` 在迁移路径创建后已通过（见 `step12_merge`）。

## 四、产物

- `legacy_file_disposition.tsv`：54 个旧包文件的逐项处置表。
- `legacy_tracked_files.txt`：冻结的旧包受控文件清单，删除旧包后仍可复核。
- `logs/system_plugin_facts.log`：系统/仓库 XML、索引、库路径。
- `logs/system_package_provider.log`：系统旧插件的 dpkg 提供者。
- `logs/pluginlib_mechanism.log`：pluginlib 发现顺序与同名声明合并行为。
- `logs/two_providers_order.log`：两个 provider 共存时的实际胜出者。
- `logs/origin_positive_*.log`、`logs/origin_negative_*.log`：来源探针正反例。
- `logs/disposition_check.log`、`logs/disposition_mutation.log`：处置表校验。
- `logs/verify_ros.log`、`logs/verify_ros_summary.log`：接入处置门槛后的
  ROS 608 tests 回归结果。

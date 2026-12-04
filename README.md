# JTAC 独立控制器仓库

本仓库包含完整 JTAC 纯核心、ROS 封装和可选旧串联导纳插件。算法源码只有一份，统一在 `src/moon_jtac_controller`；构建、安装和运行不依赖原 `robot_hardware` 工作区。

**当前完成第十三步：统一包合并、源码分组、无 ROS 构建/安装及接入文档均已验收。** 第十四步负责最终发布、整机集成资料和回退演练。

## 使用入口

- [构建、安装、验证与 legacy 开关](docs/BUILDING.md)
- [非 ROS 接入：复用边界、所需配置、时钟、命令出口与线程约束](docs/PORTING.md)
- [配置字段与单位映射](docs/configuration_mapping.md)
- [源码目录、链接目标与安装布局](docs/SOURCE_LAYOUT.md)
- [单独导纳模块及旧交付包的续接方式](docs/SINGLE_MODULE_MIGRATION.md)
- [依赖](docs/DEPENDENCIES.md)、[验收边界](docs/ACCEPTANCE_SCOPE.md)、[核心契约](docs/core_contract.md)

```text
src/moon_jtac_controller/   唯一控制器包：纯实现、ROS 封装、参数、测试、示例
standalone/                兼容的纯构建入口，共用统一包 CMake 模块
tools/                     构建/安装、回放、插件来源、依赖和迁移检查
docs/                      当前接入文档、来源清单与历史资料
validation/                本地验收证据（Git 忽略，不随仓库分发）
.artifacts/                本地生成的构建/安装/测试产物，Git 忽略
```

## 快速验证

具备 [依赖](docs/DEPENDENCIES.md) 后，从仓库根目录执行：

```bash
# 完整纯核心与示例，无需 ROS
bash tools/verify_portable.sh
# 安装、移动前缀、独立消费者及纯接口检查
bash tools/verify_install.sh
# ROS 2 Humble，含 legacy 兼容插件
bash tools/verify_ros.sh .artifacts/ros-on
# 关闭 legacy，使用独立构建/安装目录
JTAC_VERIFY_LEGACY=OFF bash tools/verify_ros.sh .artifacts/ros-off
# 22 场景跨进程回放
bash tools/verify_replay.sh .artifacts/ros-on/build \
  .artifacts/ros-on/install .artifacts/replay
```

无 ROS 生产构建采用统一包入口：

```bash
cmake -S src/moon_jtac_controller -B .artifacts/production \
  -DJTAC_BUILD_ROS=OFF -DJTAC_BUILD_LEGACY_PLUGIN=OFF \
  -DJTAC_BUILD_TESTS=OFF -DJTAC_BUILD_EXAMPLES=OFF \
  -DCMAKE_BUILD_TYPE=Release
cmake --build .artifacts/production -j2
cmake --install .artifacts/production --prefix "$PWD/.artifacts/prefix"
```

消费者通过 `find_package(MoonJtac CONFIG REQUIRED)` 链接 `MoonJtac::core`；只需导纳数值模块时链接 `MoonJtac::admittance`。纯安装只导出纯接口，`result_mapping.hpp` 等 ROS 专用头由 ROS 构建提供。

ROS 默认打开 legacy，保留旧插件 ID `admittance_controller/AdmittanceController`，实际库为 `libjtac_legacy_admittance_ros.so`。系统中不应有另一个 `admittance_controller` 包提供同名插件；[来源检查命令](docs/BUILDING.md)同时核对声明与实际加载库。原包名查找和旧导出目标须改用统一包，公共 include 路径及参数前缀保持兼容。

## 当前实际验收

> **验收证据仅本地保留。** 自 2026-12-04 起 `validation/` 已加入 `.gitignore` 并从 Git 跟踪中移除；仓库克隆不包含该目录，下方验收记录链接仅能在保留本地证据的机器上打开。

2026-12-04，本次 [第十三步记录](validation/decoupling/step13_layout/README.md)：

| 组合 | gtest 用例 | CTest 程序 | 结果 |
|---|---:|---:|---|
| 无 ROS，Ubuntu 22.04 容器，Release | 240 | 12（11 个单测程序 + 示例） | 全通过 |
| ROS Humble，legacy ON | 585 | 23 | 全通过；colcon 汇总 608 |
| ROS Humble，legacy OFF | 409 | 20 | 全通过；colcon 汇总 429 |

纯安装的 33 个头与 43 个非内联自由函数声明审计通过，两个安装消费者通过。22 场景在目录整理前后保持 731 条主记录、724 条观察记录的确定性内容一致。36 个迁移文件与第十二步逐字节一致，原有 47 个头和 40 个测试/夹具文件未修改。数量之间有覆盖关系，不相加为独立用例总量。

本次在真实无 ROS 容器内完成纯构建；ROS 回归使用独立容器及假硬件。真实机器人、MoveIt、部署配置/模式脚本、反馈新鲜度和停止距离由系统集成侧验收。

## 开发与历史

按 [执行清单](src/moon_jtac_controller/docs/jtac_ros_decoupling_execution_checklist.md)继续推进，保留 prepare/check/write/commit 顺序、同周期回退与目标身份。行为修改与目录迁移分开提交；旧测试覆盖保持可追溯。

原始引入来源见 [SOURCE_IMPORT.json](docs/SOURCE_IMPORT.json)，第十二步合包见 [合包记录](validation/decoupling/step12_merge/README.md)。[原整机交接文档](docs/legacy/jtac_original_handover.md)保留旧路径和历史数字，当前命令以本 README 及链接的接入文档为准。

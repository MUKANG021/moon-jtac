# JTAC 独立开发仓库

这个仓库包含 JTAC 当前必需的控制器、导纳/执行模块及其测试。源码是独立副本，不使用原 `robot_hardware` 的工作树、软链接、安装目录或 Git 对象库。

**当前阶段：仓库独立，完整无 ROS 核心与安装导出已可用；ROS 插件仍是现有 colcon 入口，统一根包合并按第 12 步推进。** 完整控制器可在 ROS 2 Humble 下独立构建和验收；纯 `JtacCore` 可在普通 CMake 中构建、测试、安装并由独立消费者 `find_package(MoonJtac)` 使用。完整 JTAC 无 ROS 接入按 [执行清单](src/moon_jtac_controller/docs/jtac_ros_decoupling_execution_checklist.md) 继续推进；第 1 步冻结的核心接口、数据所有权和线程边界见 [核心契约](docs/core_contract.md)。

## 仓库内容

```text
src/moon_jtac_controller/    JTAC 插件、轨迹、目标管理、停止流程与集成测试
src/admittance_controller/  当前必需的导纳及公共执行实现、兼容插件与测试
standalone/                现有纯模块的无 ROS 构建入口，共用 src 中源码
tools/                     清洁环境构建/测试及来源依赖检查
docs/                      迁入来源、开发边界和依赖说明
validation/                本仓库实际验收记录
.artifacts/                自动生成的构建、安装和测试日志，Git 忽略
```

保留两个包是当前可构建基线。随后先解除依赖，再按清单整合为单个 `moon_jtac_controller` 包，避免在建立新仓库时同时改变控制行为。

## ROS 下独立构建和验收

准备 Ubuntu 22.04 / ROS 2 Humble 及 [依赖说明](docs/DEPENDENCIES.md) 中的开发/测试依赖，然后运行：

```bash
bash tools/verify_ros.sh
```

脚本清除继承的工作区环境，只加载 `/opt/ros/humble`，从本仓库构建两个包，然后加载本次安装运行测试。默认使用本机通信与 ROS 域 203；可选择空闲域：

```bash
ROS_DOMAIN_ID=204 JTAC_JOBS=2 bash tools/verify_ros.sh
```

日志及构建产物在 `.artifacts/ros/`。首次验收或清洁重验可指定尚不存在的新目录：

```bash
bash tools/verify_ros.sh /tmp/jtac-ros-clean-check
```

测试使用包内简化机器人、假硬件、真实 controller_manager/Action 和 KDL，不需要整机模型、厂商 SDK、MoveIt 配置包或真实机械臂。

## 现有纯模块的无 ROS 验收

依赖 C++17、CMake、Eigen 和 GoogleTest：

```bash
bash tools/verify_portable.sh
```

该入口构建纯导纳、力处理、执行/停止、轨迹、目标账本和完整 `JtacCore`，并从 `src/` 编译唯一一份源码，不复制算法。入口提供：

- `JTAC_BUILD_TESTS` / `JTAC_BUILD_EXAMPLES`（默认 ON）；
- `JTAC_BUILD_ROS=OFF` 与 `JTAC_BUILD_LEGACY_PLUGIN=OFF`；在统一根包合并（第 12 步）前，显式打开会报错，ROS 构建仍用 `tools/verify_ros.sh`，不会在本入口悄悄查找 ament/ROS；
- 安装导出 `MoonJtac::admittance`、`MoonJtac::execution`、`MoonJtac::trajectory`、`MoonJtac::core` 和 `MoonJtacConfig.cmake`（仅依赖 Eigen）；
- 纯安装前缀只包含声明与定义都在纯库中的接口；`result_mapping.hpp` 的实现在依赖 `control_msgs` 的 ROS 源中，仅由 ROS 包安装提供；
- 非 ROS 完整示例 `pure_jtac_demo`（正常、非零速度取消、故障停止、结果轮询）和安装消费者工程。

安装/移动安装目录/独立消费者验收：

```bash
bash tools/verify_install.sh
```

日志与安装树在 `.artifacts/install/`。真正无 ROS 的干净环境验收已在官方 Ubuntu 22.04 基础镜像容器中完成：容器无 `/opt/ros`、无 ROS/ament 包，仅安装编译器、CMake、Eigen、GoogleTest 和基础系统工具；纯构建、240 个 gtest、完整示例、安装、更换前缀后的消费者和最小生产库构建均通过。记录见 [无 ROS 容器验收](validation/decoupling/step11_rosfree_container/README.md)。

## 录制/回放验收

第 0 步的测试专用单周期录制与确定性回放入口：

```bash
bash tools/verify_ros.sh        # 先构建两个包
bash tools/verify_replay.sh     # 两个独立进程各跑 19 类场景并比较确定性记录
```

`verify_replay.sh` 默认使用 `.artifacts/ros/build` 和 `.artifacts/ros/install`，也可传入
自定义构建/安装/输出目录。录制器只在测试目标中编译，不在生产实时路径写日志；每行
记录把确定性的 `det` 与包含会话 ID、时钟和耗时统计的 `nd` 分开。19 类场景和当前
结果见 [回放基线](validation/decoupling/baseline_20261202_1114/replay/README.md)。

## 后续开发规则

- 在本仓库创建 `codex/` 前缀分支，修改和验收以这里为准。
- 原工程仅作为整机系统适配方；它的整机/MoveIt E2E 不作为本仓库的编译前置。
- 项目内禁止链接或引用原工程源码/安装目录；平台依赖由配置、反馈、时钟、运动学和命令接口注入。
- 当前原始算法文件保持原样；新增的是仓库组织、构建/验证入口和文档。迁入来源与原始文件哈希见 [SOURCE_IMPORT.json](docs/SOURCE_IMPORT.json)。
- 包内旧 README 保留原整机交接背景，其中的旧绝对路径和历史测试数字不是本仓库运行说明。当前入口以本 README 和 `validation/` 为准。

本地 Git 仓库独立管理，无远程地址；尚未上传到代码托管平台。

## 已完成的基线验收

见 [2026-12-02 验收记录](validation/baseline_20261202/README.md)：ROS 构建下 390 个 gtest 用例通过，普通 CMake 构建下 53 个用例通过；后者是前者的纯模块子集。验收范围见 [验收边界](docs/ACCEPTANCE_SCOPE.md)。

加入第 0 步录制/回放工具后，当前源码的 ROS gtest 总数为 409（新增 19 个 `BaselineReplay` 用例）；回放验收 19/19 通过、310 条确定性记录跨进程一致，最终全量验收 409/409 通过。旧导纳包的 1 ms 消息等待抖动曾两次出现，单独复跑 10/10 通过，作为既有测试问题单独登记，未修改该测试。

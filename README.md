# JTAC 独立开发仓库

这个仓库包含 JTAC 当前必需的控制器、导纳/执行模块及其测试。源码是独立副本，不使用原 `robot_hardware` 的工作树、软链接、安装目录或 Git 对象库。

**当前阶段：仓库独立，完整 JTAC 尚未完成 ROS 解耦。** 完整控制器可在 ROS 2 Humble 下独立构建和验收；已无 ROS 依赖的导纳、停止和执行状态机有单独的普通 CMake 验证入口。完整 JTAC 无 ROS 接入按 [执行清单](src/moon_jtac_controller/docs/jtac_ros_decoupling_execution_checklist.md) 继续推进。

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

该入口只构建现有纯导纳、力处理、停止生成、执行状态机和制动可行性源码。四组原测试覆盖导纳核心、公式一致性、停止和状态机；它不声称完整 JTAC 或命令历史模块已脱离 ROS。

`standalone/` 引用本仓库 `src/` 的唯一源码，不复制导纳算法。这个过渡入口后续由统一包的 `JTAC_BUILD_ROS=OFF` 入口替代。

## 后续开发规则

- 在本仓库创建 `codex/` 前缀分支，修改和验收以这里为准。
- 原工程仅作为整机系统适配方；它的整机/MoveIt E2E 不作为本仓库的编译前置。
- 项目内禁止链接或引用原工程源码/安装目录；平台依赖由配置、反馈、时钟、运动学和命令接口注入。
- 当前原始算法文件保持原样；新增的是仓库组织、构建/验证入口和文档。迁入来源与原始文件哈希见 [SOURCE_IMPORT.json](docs/SOURCE_IMPORT.json)。
- 包内旧 README 保留原整机交接背景，其中的旧绝对路径和历史测试数字不是本仓库运行说明。当前入口以本 README 和 `validation/` 为准。

本地 Git 仓库独立管理，无远程地址；尚未上传到代码托管平台。

## 已完成的基线验收

见 [2026-12-02 验收记录](validation/baseline_20261202/README.md)：ROS 构建下 390 个 gtest 用例通过，普通 CMake 构建下 53 个用例通过；后者是前者的纯模块子集。验收范围见 [验收边界](docs/ACCEPTANCE_SCOPE.md)。

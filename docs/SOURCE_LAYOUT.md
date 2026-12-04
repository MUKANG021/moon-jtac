# 第十三步源码与安装布局

统一包位于 `src/moon_jtac_controller`。公共头保持既有路径，生产源码按职责分组；本次没有 namespace 或接口改名。

```text
src/moon_jtac_controller/
  CMakeLists.txt          ROS / 普通 CMake 分支入口
  cmake/
    SourceLists.cmake     两种构建共用的纯实现清单
    PureBuild.cmake       纯库、测试、示例、安装导出
    RosBuild.cmake        ROS 依赖、插件、参数生成、ament 安装
    RosTests.cmake        ROS 构建的全部回归目标
    MoonJtacConfig.cmake.in
  include/
    moon_jtac_controller/ JTAC 公共接口及 ROS 头；types/ 为纯类型
    admittance_controller/ 兼容 include 路径；纯导纳与 ROS 适配头
  src/
    types/               配置记录、配置构建、时钟
    trajectory/          校验、容差、采样、目标准备
    admittance/          数值核心、力处理、导纳运行时
    execution/           状态机、停止、命令历史、制动、运动学契约
    core/                JtacCore、导纳适配、目标账本与快照
    ros/                 JTAC 封装、输入/消息/配置转换、共享 KDL 适配
      legacy/            旧串联控制器
  config/                两份参数生成 YAML
  test/                  共用测试及夹具（路径保持稳定）
  examples/              pure_jtac_demo、installed_consumer
  docs/                  迁移计划与历史设计资料
```

纯构建只使用统一包入口 `cmake -S src/moon_jtac_controller -DJTAC_BUILD_ROS=OFF`；旧 `standalone/` 兼容入口已移除。

[逐文件迁移表](source_layout.tsv)记录第十二步到第十三步的路径对应。旧包处置表维持第十二步的历史路径，`check_legacy_disposition.py --require-targets` 通过这份迁移表检查当前目标。测试文件仍共用同一目录，避免改动夹具相对路径、参数文件资源查找与回放基线。

## 源码分组与链接目标

目录是维护边界，目标是链接边界。保留既有目标组合，避免目录整理同时改变链接兼容性。

| 纯安装目标 | 实现内容 | ROS 构建对应目标 |
|---|---|---|
| `MoonJtac::admittance` | 导纳数值、力处理 | `moon_jtac_admittance` |
| `MoonJtac::execution` | 停止、状态机、命令历史、运动学契约、制动、导纳运行时 | `moon_jtac_execution` |
| `MoonJtac::trajectory` | 轨迹算法、配置/快照/账本、导纳输入适配 | `moon_jtac_trajectory`、`moon_jtac_core_types`、`moon_jtac_core` 的适配部分 |
| `MoonJtac::core` | 完整周期与生命周期，传递链接上述库 | `moon_jtac_core` |

`RosKdlKinematicsModel` 位于 `src/ros/`，JTAC 与 legacy 共用；关闭 legacy 后仍构建。旧串联插件单独位于 `src/ros/legacy/`，由 `JTAC_BUILD_LEGACY_PLUGIN` 控制。

## 公共接口和安装

纯库只安装明确列出的 33 个纯头，保留 `moon_jtac_controller/...` 与 `admittance_controller/...` 路径。库和导出位于安装前缀的 `lib/`、`lib/cmake/MoonJtac/`（平台 libdir 由 CMake 决定）。`result_mapping.hpp` 等 ROS 实现接口只进入 ROS 安装。

ROS 继续采用 ament 包级 include 根 `include/moon_jtac_controller/`，其内保留两套公共 include 路径；消费者从导出目标获取 include 根，不手写该层目录。两种安装使用不同前缀，具体命令见 [构建文档](BUILDING.md)。

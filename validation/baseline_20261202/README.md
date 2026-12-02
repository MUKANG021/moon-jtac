# 独立仓库基线验收：2026-12-02

`/home/swh/lanyue/jtac` 已完成独立构建和测试，可在本仓库继续修改、回归和拆分控制器核心。完整 JTAC 当前仍依赖 ROS；普通 CMake 入口覆盖已独立的数值及执行基础模块。

## 源码基线

- 测试提交：`86ab91adbcc7cde30bdcf7588719566aa69bcb3f`。
- 原工程来源提交：`910ffb700679a416fccb9a02562ee66f06ca6199`。
- 迁入文件清单及原始 SHA-256：[`SOURCE_IMPORT.json`](../../docs/SOURCE_IMPORT.json)。来源工作树状态也保存在该文件中。
- 84 个迁入文件中，仅 JTAC README 和执行清单作了新仓库路径、使用范围说明调整；生产源码、原包构建文件和测试均与导入快照一致。
- 本次验收后的提交只增加开发约定、验收边界和验收记录，以及根 README 的记录链接。

## 实际执行结果

在仓库根目录执行：

```bash
bash tools/verify_ros.sh
bash tools/verify_portable.sh
```

两个命令均退出 0。脚本清除继承的工作区环境；ROS 构建只加载系统 `/opt/ros/humble`，测试时再加载本次构建的安装目录。

| 构建入口 | 范围 | CTest 程序数 | gtest 用例数 | 结果 |
|---|---|---:|---:|---|
| ROS | admittance_controller | 9 | 239 | 全部通过 |
| ROS | moon_jtac_controller | 4 | 151 | 全部通过 |
| 普通 CMake | 导纳核心、公式一致性、停止生成、执行状态机 | 4 | 53 | 全部通过 |

ROS 合计 390 个 gtest 用例，无失败、错误或禁用用例。普通 CMake 的 53 个用例与 ROS 测试重叠。colcon 输出的 403 包含 13 个 CTest 包装项，不能计为 403 个独立 gtest 用例。

ROS 测试包括包内简化 URDF、假硬件、controller_manager、Action 与 KDL 集成。实际机械臂、厂商驱动、MoveIt 整机联调属于[系统集成验收范围](../../docs/ACCEPTANCE_SCOPE.md)。

## 独立性检查

- ROS 构建/安装生成文件检查 266 个，普通 CMake 检查 93 个，均未发现原工作区路径依赖。
- 普通 CMake 依赖检查未发现 `/opt/ros/` 或所检查的 ROS 头文件路径；抽查导纳核心测试的动态链接仅包含标准运行库。
- ROS 包索引确认两个被测包均来自本仓库本次安装目录。
- `src/` 无软链接；Git 使用独立 `.git`，无对象库 alternates，无远程仓库地址。
- 验收运行于已安装 ROS 的机器；纯模块使用清洁环境和无 ROS 构建入口。完整核心在未安装 ROS 的环境验收，属于后续解耦步骤。

## 证据位置

- [结构化结果与依赖版本](results.json)。
- [普通 CMake 的 CTest 原始日志](portable_ctest.log)。
- `ros/admittance_controller/` 与 `ros/moon_jtac_controller/`：13 份原始 gtest XML。
- 本机完整构建、安装与日志：`.artifacts/ros/`、`.artifacts/portable/`，其中 `run.log` 为各脚本运行日志。这些生成文件由 Git 忽略，可用上述命令重新生成。

后续结构修改以本记录作为回归基线，逐步执行[解耦执行清单](../../src/moon_jtac_controller/docs/jtac_ros_decoupling_execution_checklist.md)。原交接材料记录的硬件反馈缺陷仍按验收边界单独跟踪。

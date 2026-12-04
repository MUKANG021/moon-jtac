# 第十三步：第十二步审查与目录/文档整理验收

日期：2026-12-04。审查基线为 `9001047`（用户完成第十二步的提交）。第十三步在该提交上的工作区完成，未自动提交 Git。当前结论：**第十二步合包可进入目录整理；第十三步完成，可进入第十四步发布验收。**

## 第十二步只读审查

核对 `cbed5bc → 9001047` 源码迁移、CMake/包清单、插件 XML、旧包处置与测试映射，并检查既有合包日志。旧导纳生产实现和公共头均按原内容迁入；manager 测试仅改为查找统一包资源。旧插件 ID、C++ 类型和参数前缀保持一致，共享 KDL 适配不受 legacy 开关控制。原旧包不再参与构建或资源查找。

修改第十三步文件前，使用第十二步已验收的 ROS 二进制重新录制两进程回放：22 场景、731 条主记录及 724 条观察记录跨进程一致。复查没有发现阻断目录整理的控制器问题。

验收脚本发现一项问题：`check_plugin_origin.sh --workspace-setup ...` 在 `set -u` 下 source colcon 环境会因 `COLCON_CURRENT_PREFIX` 未定义失败；官方 ROS 容器还可能仅设置 `ROS_DISTRO` 而未加载 underlay，使原判断漏加载 Python/ament 环境。这项环境入口问题在第十三步修复：加载 setup 时临时关闭 nounset，以 `AMENT_PREFIX_PATH` 判断 underlay 是否已加载。修复前日志和修复后插件实际加载验证均保留。控制器实现未改动。

## 第十三步内容

- 36 个文件按 types/trajectory/admittance/execution/core/ros/config/examples 等归组；公共头不改名，原测试及夹具保持原位置与内容。
- `SourceLists.cmake` 为两种构建维护同一份纯实现清单；ROS 构建/测试和纯构建分别归入 CMake 模块。
- 统一包支持 `JTAC_BUILD_ROS=OFF`，在所有 ROS 查找前分支；`standalone/` 是薄兼容入口。原链接目标组合、插件标识和参数生成内容保持不变。
- 更新根/包 README、构建、目录、非 ROS 接入、配置映射与验收边界文档；原整机 README 原样归档。
- 旧导纳独立交付目录增加 `CONTINUATION.md`，原 `SHA256SUMS` 全部通过，7 个原始源码/测试来源校验通过。
- 旧包处置表作为历史证据保持不变，检查器通过 [路径表](../../../docs/source_layout.tsv)验证当前迁移目标。

## 实际执行结果

| 验收 | 结果 | 证据 |
|---|---|---|
| 迁移内容 | 36 个迁移文件逐字节一致；47 个原头、40 个原测试/夹具未修改 | `source_move_hashes.json`、`logs/source_integrity.log` |
| 无 ROS 统一入口、安装、消费者 | 240 gtest；12/12 CTest；33 头/43 声明；两个消费者运行通过 | `logs/pure_install.log`、`logs/test_counts.json` |
| 纯安装头独立编译 | 33/33，在无 ROS 容器中逐头编译，仅提供安装前缀及 Eigen include | `logs/installed_headers.log` |
| 纯源码/传递依赖隔离 | 普通 CMake、导出及依赖文件检查通过 | `logs/portable.log` |
| ROS legacy ON | 585 gtest，23/23 CTest；colcon 608，0 错误/失败/跳过 | `logs/ros_on.log` |
| ROS legacy OFF | 409 gtest，20/20 CTest；colcon 429，0 错误/失败/跳过 | `logs/ros_off.log` |
| 关闭 legacy 的安装树 | 无 legacy 库/XML，JTAC 及共享适配存在 | `logs/install_layout.log` |
| 插件来源与实际库 | 唯一 provider；dladdr 与进程映射均指向统一包 legacy 库 | `logs/plugin_origin.log` |
| 前后回放差分 | 22 场景、731 主记录、724 观察记录全部一致 | `logs/replay_vs_step12.log`、`logs/replay_observe_vs_step12.log` |
| 整理后的跨进程回放 | 同上两种记录均一致 | `logs/replay_after.log` |
| 兼容入口 | 单独构建运行完整示例通过 | `logs/build_options.log` |
| 最小纯构建 | 测试/示例 OFF 且禁用 GTest 查找，四个纯库；无可执行文件 | `logs/build_options.log`、`logs/install_layout.log` |
| 非法开关组合 | ROS OFF + legacy ON 配置按预期失败 | `logs/build_options.log` |
| 当前文档路径、Markdown 链接与空白检查 | 当前入口文档检查通过；历史归档原文保留 | `logs/docs_links.log`、`logs/diff_check.log` |

gtest 与 CTest 包装会被 colcon 同时计数，因此 608/429 不是独立算法用例数。此轮 ROS 回归均首轮通过，未改动第十二步记录的 1 ms 消息等待抖动用例。

## 环境、复现与追溯

ROS：Ubuntu 22.04 / Humble 容器 `jtac-ros-merged`；纯构建：无 ROS/ament 的 Ubuntu 22.04 容器 `jtac-rosfree`。源码只读挂载至 `/src`，构建/安装位于 `/work`，未借用宿主 ROS 或原工程。环境信息见 `logs/environment.log`。

使用 [BUILDING.md](../../../docs/BUILDING.md) 的脚本即可在准备好依赖的环境重跑。本次 ROS 构建使用 `/work/step13_ros_on` 与 `/work/step13_ros_off`，纯安装使用 `/work/step13_install`；路径只用于本次输出，不是运行依赖。本次回放的运行时版本字段为 `unknown`，使用基准提交、源码哈希与日志关联实际输入。第十四步进一步定位：构建日志有正确 Git 版本，但宏加在 ROS 外壳目标上，配置记录源码所在的核心目标没有获得该宏；已在 `25006d8` 单独修复，并验证安装库实际返回完整提交号。

回放比较仅包含 `det` 字段；会话、时刻、耗时等 `nd` 字段独立保留，不作为行为一致标准。`replay_corpus.tar.gz` 保存前后各一个进程的 `run1.jsonl` 和 `observe1.jsonl`，可解包后执行：

```bash
python3 tools/compare_replay.py <解包目录>/before <解包目录>/after --require-all
python3 tools/compare_replay.py <解包目录>/before <解包目录>/after \
  --require-all --record-file observe1.jsonl
```

`source_move_hashes.json` 对照已提交的第十二步内容；`working_tree_manifest.json` 记录本次源码/构建/工具/当前文档内容。第十三步不新增控制功能；整机 MoveIt、外部模式脚本、目标 SDK/实机、性能冻结与版本回退演练仍属于第十四步/系统集成验收。

# JTAC 解耦版交付说明

控制器源码冻结于 `1a2cace14e001203c8b95b11b5a7fd11f6e3ed68`，回退基线为第十二步 `900104760da6693d966c564113a7d5a8454e810d`。本次发布保持纯控制算法和公共接口语义，补齐构建版本追溯、最终验收和交付资料；ROS 停止服务的终态发送与卸载顺序作为独立缺陷修复纳入发布。

## 交付内容

交付目录由本仓库 `.artifacts/step14_delivery_verified/` 保存：

| 文件 | 用途 |
|---|---|
| `jtac-source-1a2cace14e00.tar.gz` | 指定提交导出的完整源码、SOURCE_VERSION、逐文件 SHA-256 清单 |
| `jtac-pure-install-1a2cace14e00-linux-x86_64.tar.gz` | 无 ROS 的安装树，四个纯静态库、33 个纯头及 CMake 导出 |
| `INSTALL_MANIFEST.json` | 安装文件哈希、工具链、构建方式与依赖 |
| `docs/` | 当前交接、配置、构建、接口边界和回退说明 |
| `validation/` | 第十四步命令、测试映射、日志、性能及回放证据 |
| `rollback/jtac-source-900104760da6.tar.gz` | 可重建的回退基线源码 |
| `SHA256SUMS` | 交付文件校验值 |

预编译纯库使用 Ubuntu 22.04、x86_64、GCC 11.4.0、Release。接收工程需要 C++17 和 Eigen ≥ 3.3；不同架构或 ABI 环境从源码重建。ROS 封装随源码提供，按 [BUILDING.md](BUILDING.md) 构建。测试硬件插件不进入纯安装包。

## 接收与验证

在交付目录执行：

```bash
sha256sum -c SHA256SUMS
mkdir -p source_tree install_tree
tar -xzf jtac-source-1a2cace14e00.tar.gz -C source_tree
tar -xzf jtac-pure-install-1a2cace14e00-linux-x86_64.tar.gz -C install_tree
cmake -S source_tree/jtac/src/moon_jtac_controller/examples/installed_consumer \
  -B consumer_build -DCMAKE_PREFIX_PATH="$PWD/install_tree/MoonJtac"
cmake --build consumer_build -j2
./consumer_build/core_consumer
./consumer_build/admittance_consumer
python3 source_tree/jtac/tools/check_release_version.py \
  install_tree/MoonJtac 1a2cace14e001203c8b95b11b5a7fd11f6e3ed68
```

源码归档的 `RELEASE_MANIFEST.json` 与安装包的 `INSTALL_MANIFEST.json` 分别记录内容身份。源码中的 `SOURCE_VERSION` 解决没有 `.git` 时的构建版本追溯；运行时版本由配置记录核心库编译提供，安装消费者已核对其返回值。交付中的更新文档和验收资料在源码冻结后整理，文档提交与控制器源码提交分别记录。

## 接入与兼容

非 ROS 接入按 [PORTING.md](PORTING.md) 提供配置、时钟、反馈、运动学、目标/结果交接和命令出口。参数与单位见 [配置映射](configuration_mapping.md)。仅使用导纳数值时链接 `MoonJtac::admittance`，完整控制器使用 `MoonJtac::core`。

公共 include、C++ namespace、legacy 插件 ID 和参数前缀保持兼容。旧 ROS 包 `admittance_controller` 已删除；部署工程的包依赖、旧 CMake 导出目标与 share 查找需迁至 `moon_jtac_controller`。外部配置包的适配补丁和输入内容哈希保存在第十四步记录中；该补丁只作用于验收副本，原整机工程未修改。

ROS 停止服务不经过 Action Cancel 协议：服务触发受控停止且 Action 尚未进入取消状态时，终态为 `ABORTED`，错误码为既有 `PROJECT_DEACTIVATED (-1014)`；客户端主动取消仍返回 `CANCELED / 0`。结果尚未成功交给 ROS Action 层时，`exit_status.phase` 保持 `stopping`，排空结果后才发布 `stopped`。这表示本地协议提交完成，不等同于远端应用确认收取。

外部模式脚本还需应用 `validation/decoupling/step14_release/external_snapshot_fix.patch`，修正旧 JTC 参数快照的查询前缀，并在缺少类型字段时拒绝切换；该补丁不属于 JTAC 核心。另应用 `external_lock_diagnostic.patch`，使重复启动的文件锁拒绝信息符合现有验收约定。

## 回退流程

1. 保留当前/基线的源码、安装前缀、配置及哈希。当前运动中的实例先请求停止并持续推进周期，确认设备停止且结果处理完成，再停止宿主进程。
2. 从 `rollback/` 归档展开基线，在独立目录用该归档自带的 `cmake -S <基线>/standalone ...` 构建、测试、安装（当前仓库已移除该兼容入口，此命令只适用于历史基线归档）。ROS 基线用独立 colcon build/install/log 目录重建。
3. 选择基线安装前缀和该版本匹配配置，启动全新进程。完成离线/假硬件确认后再按部署方流程接入设备。停止中的实例不热切换库，不混用两套 include/库/参数生成文件。
4. 如需回到新版，结束基线进程，重新选择新版前缀和配置，启动新实例。

本次已执行纯宿主的“当前版→基线版→当前版”演练，三个阶段分别运行完整正常/取消/故障示例和独立消费者；两版参数 YAML 与示例配置逐字节对应。日志见第十四步记录。实机/完整 ROS 部署回退按上述流程另做系统验收。

## 验收与已知边界

实际测试、回放、性能和外部假硬件结果见 [第十四步记录](../validation/decoupling/step14_release/README.md)。软件单测与假硬件不能证明目标机器人的停止距离、驱动接收语义或硬件新鲜度；这些项目由接收方使用真实设备验证。

- 原有“硬件 read 失败后仍可读到旧反馈”的风险由驱动提供新鲜度证据处理；本次结构迁移未将其宣称为已修复。
- Debug 下 AddressSanitizer/UndefinedBehaviorSanitizer 已运行；LeakSanitizer 在当前容器进程检查权限下不可用，保留失败日志，不将其记为泄漏检查通过。
- 同平台软件性能保留中位数、p99 和最坏样本；当前夹具没有 10 ms 超周期样本，结果不等同于目标硬实时调度保证。
- 旧导纳 1 ms 消息等待测试曾在历史验收中抖动；本轮全量结果单独记录，没有删除用例或放宽阈值。

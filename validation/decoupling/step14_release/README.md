# 第十四步：发布验收与交付记录

## 版本与变更边界

- 回退基线：第十二步 `900104760da6693d966c564113a7d5a8454e810d`。
- 第十三步目录整理：`3aa70f1`；源码导出工具：`b244886`；运行时版本宏修复：`25006d8`。
- 首轮发布候选 `25006d8` 完成纯/ROS 构建矩阵、回放、性能与纯宿主回退；外部模式验收发现停止服务终态缺陷，随后单独修复 ROS 封装并重新验收。
- ROS 停止服务独立修复 `b1383ef`，随后补充预留/活动目标与结果的退出门槛；最终源码：`1a2cace14e001203c8b95b11b5a7fd11f6e3ed68`。最终源码提交与交付文件见 [RELEASE.md](../../../docs/RELEASE.md)。文档/证据提交晚于源码冻结，源码归档的 `SOURCE_VERSION` 标识实际代码。

## 缺陷处置

停止服务直接提交核心取消请求，不经过 ROS Action Cancel 协议。旧封装对仍处于 EXECUTING 的目标调用 `canceled()`，触发非法状态转换；同时过早发布 stopped，外部入口卸载后客户端无法收到终态。证据见 `logs/mode_integration_sequential.log` 及保存的外部完整日志。

修复限定在 ROS 封装：宿主停止且 Action 尚未取消时返回 ABORTED / PROJECT_DEACTIVATED (-1014)，核心仍按 Cancel 进行受控停止。客户端 Action Cancel 保持 CANCELED / 0。RT 只记录停止确认，非实时侧先检查活动/预留目标，再检查待发送结果；没有目标与结果后才发布 stopped；发送失败保持 stopping 并重试。新增真实 manager/Action/停止服务/卸载回归，并扩展缺失 handle 时的等待测试。轨迹、导纳、停止算法及纯接口未改动。

## 环境与复现

容器及依赖证据见 `container_environment.json`、`logs/build_environment.log`、`logs/external_environment.log`。无 ROS 容器为 Ubuntu 22.04，未安装 ROS/ament；ROS 验收使用 Humble。所有核心/封装来自独立仓库，不读取旧工作区安装树。

```bash
# 在无 ROS 容器内，从冻结源码运行
JTAC_JOBS=3 bash tools/verify_install.sh <pure-output>
# ROS 容器中使用两个独立输出目录
JTAC_JOBS=3 ROS_DOMAIN_ID=207 bash tools/verify_ros.sh <ros-on>
JTAC_JOBS=3 JTAC_VERIFY_LEGACY=OFF ROS_DOMAIN_ID=208 bash tools/verify_ros.sh <ros-off>
bash tools/verify_replay.sh <ros-on>/build <ros-on>/install <replay-output>
python3 tools/check_release_version.py <pure-prefix> <source-commit>
```

Debug 使用 `-fsanitize=address,undefined -fno-omit-frame-pointer`，运行时 `ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=halt_on_error=1`。AddressSanitizer/UndefinedBehaviorSanitizer 通过；开启 LeakSanitizer 的运行因容器进程检查权限失败，原日志 `logs/pure_debug_sanitizers.log` 保留，不计为泄漏检查通过。

## 测试映射与回放

`test_case_mapping.tsv` 按 target 与完整用例名逐项对应第十二步基线，`test_results.json` 单独记录 gtest/CTest 数量。colcon 的汇总同时包含两类计数，不当作独立用例总数。

首轮冻结版本与第十三步前基线的 22 场景、731 条主记录及 724 条观测记录完全一致；对应日志为 `final_replay.log`、`replay_vs_baseline.log` 和 `replay_observe_vs_baseline.log`，原始记录压缩为 `replay_corpus.tar.gz`。停止服务修复后的复验单独记录，差异必须分类，不能以覆盖旧日志掩盖变化。

## 外部假硬件验收

仅将外部 `moon_moveit_config` 与 `moon_description_v2` 复制到独立验收目录。原始内容哈希见 `external_input_manifest.json`；副本的包依赖迁移见 `external_package_migration.patch`。原整机工作区未修改。测试确认使用 mock hardware；未连接真实机器人。

配置/模型安装前缀与 JTAC 安装前缀分开，先加载系统 ROS，再加载本次 JTAC 与配置包的 `local_setup.bash`。执行副本内 `test/run_jtac_mode_integration.py --domain-id 215`，随后执行 `test/run_jtac_moveit_integration.py --side left --domain-id 213` 和 `--side right --domain-id 214`。模式测试与左臂测试必须串行：部署脚本使用同一左臂文件锁，ROS domain 隔离不隔离该锁。

首轮左/右 MoveIt 功能断言通过；模式串行测试暴露上述终态缺陷。首轮同时运行模式与左臂的失败属于文件锁冲突，保留 `logs/mode_integration.log`。外部 MoveIt 退出阶段曾出现 move_group SIGSEGV 和 supervisor 停止超时，不能将功能通过等同于整张图无异常退出。

外部复验通过运动中退出后，又发现模式脚本查询参数前缀带尾部点号，旧 JTC 参数快照为空，退出没有恢复原类型。`external_snapshot_fix.patch` 将前缀改为控制器名，并要求快照中的 type 与当前控制器类型一致；不一致即在卸载旧 JTC 前拒绝切换。补丁仅应用于验收副本，部署工程需采用该补丁。失败日志 `logs/stop_fix_mode.log` 保留。

重复启动实际被单臂文件锁拒绝，但原错误文字缺少验收脚本要求的“拒绝启动 JTAC”。`external_lock_diagnostic.patch` 仅补齐诊断文字，原测试断言保持不变。第一次快照修复后的失败保留于 `logs/verified_mode.log`。

首次新增卸载回归曾因测试线程直接调用 manager 卸载、没有推进 RT 控制器列表切换而阻塞；测试夹具已改为异步卸载并继续周期，`stop_fix_ros_on.log` 保留这次中断，`stop_fix_ros_on_verified.log` 为修正后的 23/23 程序、586 用例通过结果。

## 同平台性能

`reproduce_performance.py` 固定到一个可用 CPU，基线/当前版本交替运行 15 轮，均为 Release。核心测量使用 6 关节真实导纳、正常/取消/采样失败/恢复/Fault Hold 场景，每轮 358 个样本；ROS 完整 update 使用其原有夹具，每轮 200 个样本。两个夹具负载不同，只分别比较前后版本。

`performance_summary.json` 中 mean/p99/max 为各轮统计量的中位数，worst 为所有轮的最坏样本。首轮候选 `25006d8`：

| 口径（微秒） | 基线 mean | 当前 mean | 基线 p99 | 当前 p99 | 基线最坏 | 当前最坏 |
|---|---:|---:|---:|---:|---:|---:|
| 核心完整周期 | 0.856656 | 0.872911 | 2.139 | 2.261 | 46.966 | 8.993 |
| ROS 完整 update | 0.458435 | 0.486405 | 0.657 | 0.654 | 22.576 | 154.812 |

核心新增 C++ 分配为 0，ROS 对应更新夹具的零分配断言通过，未观察到 10 ms 超周期。保留最坏样本，不推断波动原因，不将软件夹具结果扩展为硬实时保证。

## 回退与部署边界

纯宿主已使用独立安装前缀/新进程完成“新版→9001047→新版”，每阶段运行正常、取消、故障示例与安装消费者，核对参数 YAML 和示例配置一致；见 `logs/rollback.log`、`logs/baseline_restore_build.log`。完整 ROS/实机回退由部署侧按 [RELEASE.md](../../../docs/RELEASE.md) 执行。

接收侧仍需验证真实驱动命令接收语义、部分写入/未知状态、新鲜度来源、传感器标定、停止距离和实时调度。已知硬件 read 失败后旧反馈可读的问题需要驱动证据，不能用宿主循环序号代替硬件更新证明。


## 最终冻结版证据索引

最终源码 `1a2cace14e001203c8b95b11b5a7fd11f6e3ed68` 从 Git 归档导出；构建输入逐文件核对清单。`step14_release_verified/source` 构建目录曾用于 b1383ef，最终由新归档的完整内容刷新并核验文件集合；原候选归档保留，版本身份以 SOURCE_VERSION 和运行时核验为准。

| 证据 | 文件 |
|---|---|
| 无 ROS Release、纯头、安装消费者 | `logs/release_pure.log` |
| ROS legacy 开启/关闭 | `logs/release_ros_on.log`（首轮命中既有 1 ms 状态消息抖动）、`logs/release_ros_on_retry.log` 与 `logs/release_ros_on_retry_summary.log`（1a2cace，609 tests，0 失败）、`logs/release_ros_off.log` |
| Debug ASan/UBSan | `logs/final_debug_asan_ubsan.log`（25006d8；最终版纯代码/测试/构建模块与其一致，仅版本字符串变化） |
| 最终源码/安装归档消费者 | `logs/release_delivered_consumer.log` |
| 最终回放与基线差分 | `logs/release_replay.log`、`logs/replay_vs_baseline.log`、`logs/replay_observe_vs_baseline.log` |
| 最终模式与左右 MoveIt | `logs/release_mode.log`、`logs/release_moveit_left.log`、`logs/release_moveit_right.log`（1a2cace 安装；环境见 `logs/release_external_environment.log`） |
| 最终性能 | `logs/performance_core.log`、`logs/performance_ros.log`、`performance_summary.json`（候选 `25006d8`；最终 `1a2cace` 只改非实时退出门槛，未改测量周期） |
| 原始外部完整日志及配置快照 | `external_e2e_logs.tar.gz` |
| 最终插件来源/依赖隔离 | `logs/release_plugin_origin.log`、`logs/release_isolation.log` |
| 最终纯宿主回退复验 | `logs/release_rollback.log` |

外部配置部署方在 `moon_moveit_config` 包根目录按顺序执行 `patch -p1 < external_snapshot_fix.patch`、`patch -p1 < external_lock_diagnostic.patch`；包依赖迁移按 `external_package_migration.patch` 的路径实施。补丁不随纯库链接，不构成核心构建依赖。


`d993bb6` 候选未通过最终矩阵：错误地以 `context(slot)` 是否为空判断占用，而该 API 对空槽也返回存储地址，导致退出始终等待。最终 `1a2cace` 改为有序读取 `has_active_goal()` 后读取 `has_pending_results()`；账本只允许一个 Reserved/Active 目标，RT 转为 ResultReady 的交错仍由后一次读取捕获，非实时回收受同一锁保护。失败记录为 `logs/rejected_d993_release_ros_on.log`、`logs/rejected_d993_release_ros_off.log`；最终全量日志单独保存。早期定向测试未先安装新插件，不能作为该候选的验收依据；`logs/exit_gate_verified.log` 已先安装修正插件后验证全部停止用例与真实服务回归，最终矩阵从归档重新构建和安装。后续补充空槽存储与空账本停止退出回归，并重新验证安装后的插件，见 [step14_exit_gate](../step14_exit_gate/README.md)。

最终矩阵使用 `1a2cace` 安装重新执行：全量 ROS legacy ON 首轮仍命中既有 `receive_message_and_publish_updated_status` 1 ms 抖动，同配置重跑为 **609 tests，0 失败**（`logs/release_ros_on_retry.log`、`logs/release_ros_on_retry_summary.log`）；模式集成 23 项、左/右 MoveIt 各 11 项全部 PASS（`logs/release_mode.log`、`logs/release_moveit_left.log`、`logs/release_moveit_right.log`），使用同一 `1a2cace` 安装前缀和外部假硬件配置。

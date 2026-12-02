# 基线已知问题与不可执行项

本文件只登记状态，不在第 0 步修复，也不把“重构前也如此”当作产品正确性的证明。

## K01 硬件 read 失败后旧反馈可能被当作有效反馈（既有缺陷）

- 来源：`src/moon_jtac_controller/README.md` 第 0 节、`docs/ACCEPTANCE_SCOPE.md`。
- 源码现状（基线提交 `346f3ee`）：
  - `MoonJtacController::read_joint_positions()`（`src/moon_jtac_controller.cpp:2491`）只检查数组长度和 `std::isfinite`，不检查状态接口的序列、时间戳、有效性或来源。
  - `update()`（同文件 `:5016`）只在数值非有限时进入 `FeedbackStale`；有限旧值会继续参与轨迹/导纳/停止判断。
  - 测试硬件已提供 `FeedbackMode::ReadError`（`test/jtac_test_hardware_state.hpp:30`），`read()` 直接返回 ERROR 且不更新状态接口（`test/jtac_sim_hardware.cpp:228-232`）。
  - 现有 `hardware_read_error_never_reports_successful_stop`（`test/test_manager_integration.cpp:586`）在该模式下推进 20 个周期，但只断言最终 deactivate 结果为 `PROJECT_DEACTIVATED`/`stop not confirmed`，没有断言每个周期是否把旧值判为有效。
- 复现可用性：测试硬件与故障注入入口可用；针对“有限旧值被当作有效反馈”的逐周期断言尚未建立。现有测试不能证明该缺陷已关闭。
- 当前状态：**仍存在**。按执行清单要求，修复与结构重构分开，本次不解耦提交不修复。
- 后续要求：新核心接口必须显式表达有效性、新鲜度和来源；ROS 适配器不能用有限值伪造硬件新鲜度。

## K02 实机依赖与测试不可执行

- 本 checkout 不包含 `rokae_inex_hardware`、iNexus SDK、真实机械臂、驱动和传感器标定。
- 因此以下内容不在本仓库执行：真实硬件启停、真实停止距离、驱动反馈新鲜度、工具补偿复核、腰臂同步、整机周期预算。
- 假硬件结果不能当作实机结论。

## K03 MoveIt/整机 E2E 不可执行

- 本仓库不包含 `moon_moveit_config`、`moon_description_v2` 或整机 launch。
- 包 README 记载的历史 JTAC 启停 E2E 23 项、MoveIt 左右各 11 项，本轮没有重跑，不能引用为本次结果。
- 按 `docs/ACCEPTANCE_SCOPE.md`，这类验证属于外部系统集成验收，由部署工程引用本仓库产物完成。

## K04 配置包 Python 测试不在本仓库

- 包 README 记载历史“配置包 239 项 Python 测试、13 个 pytest 入口”；本仓库只有 `tools/audit_isolation.py`，没有这些测试文件。
- 本轮不能复跑 239 项，也不把它们计入本次 gtest 基线。

## K05 根 README 的远程地址说明与当前仓库状态不一致

- 根 `README.md` 写“本地 Git 仓库独立管理，无远程地址；尚未上传到代码托管平台”。
- 实际 `git remote -v` 显示 `origin https://github.com/MUKANG021/moon-jtac.git`。
- 历史 `validation/baseline_20261202/results.json` 也记录 `remote_configured: false`。
- 这是文档/记录一致性问题，不影响构建；本次基线以实际 `git remote -v` 为准，后续单独修正文档。

## K06 执行清单引用的配置包安装消费者测试不存在

- 附录 C 提到 `test_installed_entries.py`（配置包独立进程消费安装结果）。
- 本仓库没有该文件；对应的安装消费者验证只能在包含配置包的部署工程或第 11 步新建示例中完成。

## K07 工作树存在未跟踪的 `.vscode/`

- `git status --porcelain` 仅显示 `?? .vscode/`；没有已跟踪文件的修改。
- 不属于源码基线，未删除，未纳入提交。

## K08 环境包名注意项

- `dpkg-query` 显示 `libgmock-dev` 未安装，但 `libgtest-dev 1.11.0-3` 自带 `/usr/src/googletest/googlemock`，本次 ROS 构建使用 ament 的 gmock 目标；以实际构建结果为准。
- `admittance_controller` 包版本为 `2.54.0`，对照用的系统 `joint_trajectory_controller` 为 `2.54.1`；测试名 `cubic_and_quintic_match_installed_jtc_2_54_1` 反映该对照版本。

## K09 旧导纳测试在全量运行中偶发消息等待超时（既有测试时序缺陷）

- 用例：`AdmittanceControllerTest.receive_message_and_publish_updated_status`。
- 位置：`src/admittance_controller/test/test_admittance_controller.hpp:665`。
- 现象：`subscribe_and_get_messages` 创建订阅后只等待 1 ms（`std::chrono::milliseconds{1}`），
  全量测试进程中 `received_msg` 偶发未就绪，断言失败。
- 复现记录（2026-12-02）：
  - 两次全量运行出现失败：`logs/ros_tooling_full_run.log`、
    `logs/flake_test_admittance_controller.gtest.xml`；
  - 同一用例单独复跑 10 次：10/10 通过，见 `logs/flake_isolated_10x.log`；
  - 中间一次全量复跑和最终全量测试步骤均 409/409 通过，见
    `logs/clean_rerun_results.json`、`logs/ros_tooling_final_test.log`。
- 处理：本次未删除该用例，未扩大 1 ms 等待窗口，也未修改旧导纳包代码。
  该失败与本次只改测试录制器的改动无调用关系，登记为既有测试时序缺陷；
  修复应作为独立测试基础设施提交。
- 影响：最终全量测试步骤 409/409 通过；此前两次全量运行出现过该抖动。
  `moon_jtac_controller` 的 170 个用例（含 19 个回放用例）全部通过，
  普通 CMake 53 个用例全部通过。

## 第 0 步工具项状态：已完成

测试专用单周期录制入口与 19 类回放样本已建立，详见
[`replay/README.md`](replay/README.md)：

- 录制器：`src/moon_jtac_controller/test/jtac_replay_recorder.hpp`；
- 场景：`BaselineReplay.*` 共 19 个用例，覆盖清单全部场景类别；
- 跨进程确定性：19 个场景、310 条确定性记录完全一致；
- 录制只存在于测试目标，未进入生产 RT 日志路径，未修改生产接口。


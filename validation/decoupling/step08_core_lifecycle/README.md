# 第 8 步：提取 JtacCore 的配置、激活与输入管理

- 状态：**完成（纯核心生命周期/输入壳 + ROS 生命周期适配）**。
- 起始提交：`aaa2e1a`（第 7 步提交）。
- 目标：把纯配置、轨迹组件、状态机、目标账本、导纳运行对象、停止上下文和
  预分配数值缓冲集中到无 ROS 的 `JtacCore`；ROS 生命周期只负责调度、接口认领、
  Action/消息适配和发布。主控制流水线仍由 ROS `update()` 驱动，但只读写核心
  拥有的状态。

## 新增/修改

### 纯核心

- `jtac_core.hpp/.cpp`：
  - 持有 `JtacConfiguration`、`TrajectoryValidator`、`TrajectorySampler`、
    `ExecutionStateMachine`、`GoalLedger`、注入的 `AdmittanceInput`、停止参数
    /`StopGenerator`/`StopRuntime`、三个参数版本和全部预分配数值、接管与反馈
    快照缓冲。
  - `configure/activate/deactivate/cleanup/error` 自行检查 `Unconfigured →
    Configured → Active`；配置/激活失败不进入半有效状态，重新配置从明确的
    未配置状态开始。
  - `configure` 只接受纯 `JtacConfiguration`；导纳数值/运动学字段由注入运行对象
    校验，避免核心复制第二份 ROS 参数解析。
  - 停止参数由 `apply_stop_parameters` 做唯一解析；失败时保留旧快照。
- 输入契约：
  - `JointFeedbackSample` 保留 position/velocity 可用性、有限性、序列/接收时间
    和 `FreshnessEvidence`；`FtFreshnessSample` 保留 valid/age/sequence 接口证据。
  - `ingest_joint_feedback` 在核心做尺寸/有限性校验，推进差分速度估计和
    实际速度来源（硬件优先 → 差分回退 → 不可用）。
  - `ingest_ft_freshness` 在核心校验 valid/age/sequence；缺失接口返回
    `FtInputInvalid`，不根据力数值猜测新鲜度。
  - 当前关节状态接口没有硬件序列/接收时间证据，封装标记 `Unknown` 且不构造
    虚假序列号；FT 三接口存在时才标记 `Hardware`。
- 迁入核心的纯决策：`make_start_state`、`start_snapshot_matches`、
  `establish_hold_baseline`、`check_force_exit`、`control_period_valid`、
  `takeover_state_stationary`、`publish/read_takeover_state`。

### ROS 生命周期适配

- `on_init`：ROS 参数先转纯输入，由同一份纯配置解析器校验；只创建参数监听器、
  Action/服务、话题和 FT 接口对象。
- `on_configure`：重新读取参数 → `load_jtac_configuration` → `core_.configure`；
  纯验证、缓冲分配、状态机/账本/导纳/停止配置都在核心内完成。
- `on_activate`：认领位置/速度/FT 接口，读取一帧纯反馈 → `core_.activate`；
  核心建立 Hold、命令历史和激活接管快照。
- `on_deactivate/on_cleanup/on_error`：先结案并发送已决定结果，再调用核心
  `deactivate/cleanup/error`；封装只清理 handle、接口引用、ROS 消息和发布状态。
- `read_joint_feedback` / `read_ft_freshness` 只负责取值和来源标记；
  `write_joint_positions` 仍是 ROS 命令出口。

## 必须保持的语义

- 激活时不能假设机械臂静止：速度接口不可用或非有限时保持“未验证”，
  目标接收会拒绝，直到后续周期有有效速度来源。
- 差分速度首周期不可用，不以补零冒充已测速度；硬件速度始终优先。
- 保持基准取最后实际写入命令，并同步导纳 `reset_for_hold`。
- 启动前复核状态、三个参数版本、实际速度与起点容差；旧行为不变。
- 配置/激活失败不留下可接受目标的半成品；重复停用/清理按既有契约成功。
- 两个核心实例的历史、积分、停止、目标和诊断相互隔离。

## 待迁移（第 9 步）

- 主 `update()` 流水线仍在 ROS：轨迹采样决策、路径/跟随/目标/收尾检查、
  多周期停止执行、最终命令检查与写入、`finish_goal`/快照数值采集。
- 这些代码只读写 `core_` 拥有的状态，不再保留第二份积分、滤波、目标或停止
  状态；第 9 步把流水线本身迁入核心并引入纯命令出口。
- ROS 消息缓冲（`JointTrajectoryPoint`、`Wrench`）仍由封装持有，因为它们是
  消息适配对象，不是纯数值状态。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 10 个程序、155 个用例全部通过 |
| ROS gtest | 473（admittance 257 + moon 216），0 失败 |
| colcon 汇总 | 495 tests，0 errors/failures/skipped |
| `test_moon_jtac_core_pure` | 12/12 通过 |
| 既有控制器用例 | 105/105 通过（含生命周期、导纳、停止、目标与双实例） |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步保存基线比较 | 19 类场景、310 条确定性记录逐条一致 |
| 纯依赖审计 | 编译/链接无 ROS 路径或库；隔离审计通过 |

### 新增 `test_moon_jtac_core_pure` 覆盖

- configure→activate→Hold→deactivate→cleanup；重复停用/清理。
- 配置失败、激活失败、重复激活、活动期 configure 均不留下半有效状态。
- 硬件速度优先、首周期差分不可用、第二周期差分回退、非有限位置不推进历史。
- 接管快照与保持基准；位置偏离拒绝启动。
- 启动复核：版本不一致、速度不可用、位置偏离、状态非 Hold。
- FT 三接口缺失、非有限、valid 非 1、未知/过旧 age、未知 sequence。
- 停止参数整组原子替换，失败保留旧快照。
- 注入导纳运行对象的配置/版本/保持重置；两实例状态隔离。
- 100 个周期输入循环不改变预分配缓冲容量。

### 既有控制器覆盖

- 无目标保持、轨迹启动/提交、取消与多周期停止、停止失败、容差检查、
  导纳候选提交/丢弃、参数版本、延迟取消、双实例隔离和生命周期恢复全部通过。
- BaselineReplay 19 类场景逐周期记录与冻结基线一致。

## 验收对照

- [x] 新增 `jtac_core.hpp/.cpp`，纯配置、轨迹组件、状态机、目标管理器、
  导纳运行对象、停止上下文和数值缓冲归核心所有。
- [x] 生命周期操作从 ROS 回调提取；核心自行检查当前状态是否允许。
- [x] 配置期分配 q/v/a、参考、候选、停止、容差误差、命令历史和反馈快照缓冲；
  周期输入不 resize。
- [x] 关节/FT 读取拆成封装取值+来源标记与核心校验；核心决定能否执行。
- [x] 速度估计、实际速度来源选择、保持基准、接管快照复核迁入核心，
  保持硬件优先/差分回退规则。
- [x] 输入结构保留可用性、有限性、序列/接收时间与新鲜度证据；无证据标记未知。
- [x] 封装保留接口认领、句柄绑定、ROS 对象、参数监听器和消息缓冲。
- [x] 无 ROS 单元测试覆盖 configure→activate→Hold→deactivate→cleanup。
- [x] 配置/激活失败不留下半有效实例；重复激活/停用按既有契约处理。
- [x] 命令、首次命令基准、速度不可用时的接管判断与原实现一致。
- [x] 两个核心实例交错运行相互隔离。
- [x] ROS 插件生命周期测试通过；接口认领数量与类型检查保留。
- [x] 旧缺陷登记未改写：关节状态接口仍无可靠 stale 序列证据，输入明确标记 Unknown。

## 说明

- 本步没有把“接口能表达 stale”写成“ROS 驱动已经提供可靠 stale 信号”。
- `jtac_core.hpp/.cpp` 不包含 ROS 头；`pure_types_compile_check` 在无 ROS
  头路径下编译该头。依赖证据见 `deps/pure_core_dependencies.txt`。
- 最终验收使用独立的干净构建目录 `.artifacts/step08_ros`，避免增量构建复用旧对象。

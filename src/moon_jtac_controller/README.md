> 此文件保留原整机工程交接背景和历史验收记录。新独立仓库的当前构建/测试入口见仓库根目录 README；本文原工程绝对路径不参与本仓库构建。

# Moon JTAC 控制器交接文档

> 适用分支：`JTAC/swh`。本文按当前工作树的实际实现整理，覆盖启动、参数、测试、
> 日志和已知限制。每个实例管理一条手臂，第一版采用固定配置和位置命令接口。
> 已从 `motion/JTAC/bridge/xuxun@fc8f1a522469` 迁入可复用的全身实机参数。
> 部署档已补齐日志支持的候选值与暂估值，待核定；见第 7.1 节。本次未进行真机测试。

## 0. 先读结论

- `moon_jtac_controller` 是独立控制器，不是 ChainableController，不导出串联
  reference 接口。它直接认领本臂 `position` 命令接口，并暴露标准
  `control_msgs/action/FollowJointTrajectory`。
- 正式入口是 `moon_moveit_config/launch/jtac.launch.py`。它连接已经运行的硬件底座，
  只加载本臂 JTAC 和 FT 广播器，不创建第二个 `controller_manager`，不启动
  `joint_state_broadcaster`，不发布第二份基座变换。
- 第一版采用**固定配置**：每次加载确定运动、导纳、停止和力退出参数，运行中修改
  会被拒绝；必须停止、卸载、改配置、重新加载。不要在运行中调用
  `push_switch.py`、参数管理器或 `ros2 param set` 修改固定参数。
- 第一版**不提供** free/push 在线切换、参数延期应用、运行中平滑更新。
  `admittance_set_manager.py` / `push_switch.py` 只作为旧串联模式的历史实现保留，
  默认入口不启动。
- 此前只读审查重新构建并通过控制器 **151 gtest**、配置包 **239 Python 测试**。
  此前验收记录为 JTAC 启停 E2E **23 项 PASS**、MoveIt E2E 左/右各 **11 项 PASS**；
  本轮未重跑这三组 E2E。现有测试通过不代表下面的反馈失效问题已关闭。
- 已迁入源分支的工具标定、FT 比例/零偏、运动边界、停止减速度、力退出阈值及
  可映射的容差。源分支实机验证由用户确认；目标控制器的功能差异与暂估参数仍须核定。
- 关节反馈失效问题按用户要求忽略，本次不修复、不作为迁移缺口；不记为已修复。
- 实机仍有未验证项：目标控制器下的工具补偿复核、腰臂同步、真实停止距离和驱动
  响应；本 checkout 缺少 iNexus SDK，不能把假硬件结果当作实机结论。

---

## 1. 30 秒快速使用

### 1.1 构建

```bash
cd /home/swh/lanyue/moondynamics/robot_hardware
source /opt/ros/humble/setup.bash

# 仅假硬件/软件验证：跳过需要厂商 SDK 的实机驱动包
colcon build --packages-up-to moon_jtac_controller moon_moveit_config \
  --packages-skip rokae_inex_hardware \
  --cmake-args -DBUILD_TESTING=ON

source install/setup.bash
```

实机需要额外构建 `rokae_inex_hardware` 并恢复 iNexus SDK；本 checkout 当前没有该 SDK。

### 1.2 自包含假硬件（最快验证）

```bash
ros2 launch moon_moveit_config jtac_test.launch.py side:=left
```

该入口启动假硬件底座、单臂 `left_arm_controller`（JTAC 类型）、FT 零力注入、
MoveIt 和 RViz，只用于测试，不是正式模式层。右臂用 `side:=right`。

### 1.3 正式分层模式（推荐理解资源归属）

假硬件底座：

```bash
ros2 launch moon_moveit_config demo.launch.py \
  use_rviz:=false use_moveit:=false start_mode:=false use_joint_logger:=false
```

假硬件需要显式注入有效零力：

```bash
ros2 run controller_manager spawner left_ft_sensor_command_forwarder
ros2 run moon_moveit_config publish_zero_ft.py --side left
```

JTAC 模式层：

```bash
ros2 launch moon_moveit_config jtac.launch.py \
  side:=left \
  use_fake_hardware:=true \
  robot_description_topic:=/robot_description \
  controller_manager:=/controller_manager \
  use_joint_logger:=true \
  joint_log_dir:=$HOME/.ros/moon_joint_logs
```

实机操作顺序（**仅供第 7.1 节阻塞项关闭后使用，当前不要据此启动运动验证**）：

```bash
# 终端 1：硬件底座常驻
ros2 launch moon_moveit_config real.launch.py use_moveit:=false use_rviz:=false

# 终端 2：JTAC 模式层
ros2 launch moon_moveit_config jtac.launch.py side:=left use_joint_logger:=true \
  joint_log_dir:=$HOME/.ros/moon_joint_logs
```

实机默认使用 `config/jtac_mode_deployment.yaml`。该文件默认 `calibrated: false`，
未完成参数/限值/工具/停止标定时会拒绝启动，这是有意设计。

### 1.4 发送目标

以下固定零起点示例**只用于已处于该起点的假硬件**。实机目标必须从新鲜的当前关节
状态构造，使用已核定的小位移、低速度和充足时长；不要把全零向量当作实机回零指令。
位置单位 rad，速度 rad/s，时间 s；右臂使用 `RA-J1..RA-J7` 和右臂 Action。

```bash
ros2 action send_goal /left_arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [LA-J1, LA-J2, LA-J3, LA-J4, LA-J5, LA-J6, LA-J7],
    points: [{positions: [0,0,0,0,0,0,0], velocities: [0,0,0,0,0,0,0],
              time_from_start: {sec: 0}},
             {positions: [0.05,0,0,0,0,0,0], velocities: [0,0,0,0,0,0,0],
              time_from_start: {sec: 2}}]}}"
```

第一版要求：
- 每个点必须有 `positions`，长度等于关节数；
- `velocities` 要么全部提供，要么全部省略；
- 末点速度必须接近零（默认 `endpoint_velocity_tolerance=1e-3`）；
- 不使用 `effort`；
- 正加速度容差会被拒绝（没有加速度反馈）。

### 1.5 停止并退出

```bash
ros2 run moon_moveit_config stop_jtac_mode.py --side left --timeout 30
```

流程：
1. 入口只向本臂控制器请求停止；
2. 控制器拒绝新目标，取消活动目标，进入多周期减速；
3. 等待 `~/exit_status` 的 `phase=stopped` 且 `stop_confirmed=true`；
4. 入口才 deactivate/unload 本臂 JTAC 和 FT 广播器；
5. 底座、JSB、另一臂和无关控制器保持不变。

Ctrl+C/SIGINT 也走异常退出路径：入口尝试平滑停止，超时后明确报告“停止未确认”，
仍按异常停用路径卸载。`--unload-on-kill` 只是兜底，不是停止证明。
因此正常实机退出使用上述停止客户端；Fault/超时后先核实驱动和机械臂状态，不用
Ctrl+C 的进程退出或 Action 结果替代实际停止确认。当前保留的反馈失效问题未修复，
`stop_confirmed` 自身也不能作为反馈掉线场景下的可靠准入证据。

### 1.6 看诊断和日志

```bash
ros2 topic echo /left_arm_controller/configuration_status --qos-durability transient_local
ros2 topic echo /left_arm_controller/jtac_status --qos-durability transient_local
ros2 topic echo /left_arm_controller/parameter_update_status --qos-durability transient_local
ros2 topic echo /left_arm_controller/exit_status --qos-durability transient_local
```

启用 `use_joint_logger:=true` 后，日志写入 `joint_log_dir` 下的运行目录；JTAC 模式
使用 `jtac_cycles.csv`、`jtac_events.csv`、`jtac_parameters.csv`、
`jtac_configurations.csv`、`jtac_joints.csv`、`raw/jtac_raw.jsonl` 和
`metadata.json`。详细字段见第 6 节。

---

## 2. 项目结构

### 2.1 两个包的分工

| 包 | 职责 |
|---|---|
| `moon_jtac_controller` | 控制器本体、轨迹验证/插补/采样、目标账本、停止、诊断、容差、测试 |
| `moon_moveit_config` | 启动入口、参数展开、模型提取、MoveIt/ros2_control 配置、手动客户端、日志器、端到端测试 |

### 2.2 `moon_jtac_controller`

```
moon_jtac_controller/
├── include/moon_jtac_controller/
│   ├── moon_jtac_controller.hpp        # 控制器主类、生命周期、实时流水线
│   ├── goal_context.hpp                # 单目标身份/进度/结果/有效容差
│   ├── goal_ledger.hpp                 # 固定槽位账本、结果所有权、RT 访问登记
│   ├── prepared_trajectory.hpp         # 验证后的不可变轨迹与段系数
│   ├── trajectory_validator.hpp        # 字段/关节/时间/限值/段内极值检查
│   ├── trajectory_sampler.hpp          # 按 tau 从多项式输出 q/v/a
│   ├── trajectory_tolerances.hpp       # 四类容差的默认值合并和纯数值比较
│   ├── admittance_input.hpp            # 名义参考 -> 导纳候选接口
│   ├── external_transform_buffer.hpp   # 非实时订阅 -> RT 变换交接
│   ├── execution_trace.hpp             # 定长逐周期 trace 与无锁队列
│   ├── feedback_snapshot.hpp           # 反馈/诊断快照、事件队列、JSON
│   ├── configuration_record.hpp        # 配置身份、摘要、运行记录
│   ├── parameter_snapshot.hpp          # 参数分类和更新策略
│   ├── result_mapping.hpp              # 终态/错误码映射
│   ├── triple_buffer.hpp               # 三缓冲快照交接
│   └── trajectory_polynomial.hpp       # 三次/五次多项式
├── src/
│   ├── moon_jtac_controller.cpp        # 主实现
│   ├── moon_jtac_controller_parameters.yaml  # 控制器参数声明/默认值/校验
│   ├── admittance_input.cpp            # 包装真实 AdmittanceRule + KDL
│   ├── configuration_record.cpp
│   ├── external_transform_buffer.cpp
│   ├── feedback_snapshot.cpp
│   ├── goal_ledger.cpp
│   ├── parameter_snapshot.cpp
│   ├── result_mapping.cpp
│   ├── trajectory_sampler.cpp
│   ├── trajectory_tolerances.cpp
│   └── trajectory_validator.cpp
├── test/
│   ├── test_trajectory_layers.cpp      # 轨迹/采样/容差/账本/缓冲纯数值测试
│   ├── test_moon_jtac_controller.cpp   # 控制器生命周期/停止/诊断/性能测试
│   ├── test_manager_integration.cpp    # 真实 controller_manager 基本集成
│   ├── test_manager_integration_admittance.cpp  # 真实导纳/KDL/FT/变换集成
│   ├── jtac_sim_hardware.cpp/.xml      # 一阶跟随测试硬件插件
│   └── jtac_test_hardware_state.*      # 测试进程与硬件插件共享故障注入状态
├── CMakeLists.txt
├── package.xml
├── moon_jtac_controller.xml            # pluginlib 声明
└── README.md                           # 本文
```

### 2.3 `moon_moveit_config` 中与 JTAC 相关的部分

```
moon_moveit_config/
├── launch/
│   ├── jtac.launch.py                  # 正式 JTAC 模式层（连接已运行底座）
│   ├── jtac_test.launch.py             # 自包含假硬件 + 单臂 JTAC + MoveIt
│   ├── control.launch.py               # 唯一 controller_manager/JSB/基座变换
│   ├── demo.launch.py                  # 仿真总入口；start_mode:=false 只起底座
│   ├── real.launch.py                  # 实机硬件底座
│   ├── position.launch.py              # 旧位置模式对照
│   └── admittance.launch.py            # 旧串联导纳对照；模式管理器默认关闭
├── config/
│   ├── jtac_mode.yaml                  # 测试/演示 JTAC 配置（两侧手臂）
│   ├── jtac_mode_deployment.yaml       # 实机部署模板（默认未核定）
│   ├── ros2_controllers.yaml           # 导纳参数源、旧控制器类型、FT/夹爪
│   ├── joint_limits.yaml               # MoveIt 限值来源之一
│   ├── jtac_left_controllers.yaml      # 自包含测试的单臂控制器清单
│   ├── jtac_right_controllers.yaml
│   └── jtac_moveit_controllers_left/right.yaml
├── moon_moveit_config/
│   ├── jtac_setup.py                   # 配置展开/模型提取/冲突检查/参数快照
│   └── jtac_mode.py                    # 启动、校验、spawner 生命周期、停止退出
├── scripts/
│   ├── start_jtac_mode.py              # jtac_mode.main 的薄包装
│   ├── stop_jtac_mode.py               # 停止退出客户端
│   ├── joint_run_logger.py             # position/chain/jtac 日志器
│   ├── left_arm_joint_step.py          # 手动关节目标客户端
│   ├── waist_arm_joint_step.py         # 腰臂组合手动客户端
│   ├── cartesian_motion.py             # 笛卡尔手动客户端（MoveIt IK）
│   ├── publish_zero_ft.py              # 假硬件零力注入
│   └── ft_calibrate.py                 # FT/工具/CoG 标定辅助
├── test/
│   ├── test_jtac_setup.py              # 配置展开/模型/冲突/回滚选择器
│   ├── test_jtac_config.py             # YAML 类型/名称/Action 一致性
│   ├── test_launch_wiring.py           # launch 节点/参数/模式管理器开关
│   ├── test_joint_run_logger.py        # 日志字段/元数据/故障/双臂/耗时
│   ├── test_jtac_client.py             # MoveIt 客户端字段/错误码兼容
│   ├── test_installed_entries.py       # 安装前缀入口/模块/配置清单
│   ├── test_left_arm_joint_step.py     # 左臂手动客户端与接口检查
│   ├── test_waist_arm_joint_step.py    # 腰臂手动客户端
│   ├── test_cartesian_motion.py        # 笛卡尔客户端/反馈/Wrench 新鲜度
│   ├── test_ft_calibrate.py            # FT 标定数学/姿态/解析
│   ├── test_admittance_model.py        # 单臂模型重根
│   ├── test_admittance_modes.py        # 旧 free/push 管理器（历史）
│   ├── test_spawn_admittance_chain.py  # 旧串联 spawn 命令（历史）
│   ├── run_jtac_mode_integration.py    # JTAC 启停层 E2E
│   └── run_jtac_moveit_integration.py  # JTAC + MoveIt E2E
└── docs/admittance/joint_logging.md    # 日志字段/关联键说明
```

### 2.4 运行时资源归属

```
硬件底座（control.launch.py / real.launch.py / demo 的底座部分）
  controller_manager、硬件、joint_state_broadcaster、RSP/TF、
  外部基座变换发布器
        ↓ 只连接，不重建
JTAC 模式层（jtac.launch.py）
  单臂模型准备、<side>_arm_controller（MoonJtacController 类型）、
  <side>_ft_sensor_broadcaster、可选 joint_run_logger
        ↓ 标准 FollowJointTrajectory
应用层
  MoveIt / 手动客户端 / 任务程序
```

- 同名控制器：底座声明旧类型 `joint_trajectory_controller/JointTrajectoryController`；
  JTAC 模式层加载同名 `MoonJtacController`。类型不同，不能同时加载/激活。
- 只有显式 `replace_inactive_legacy:=true` 才允许替换“已停用、未认领接口、关节已
  静止”的旧 JTC；active 或未知类型一律拒绝。
- 模式层退出只清理本次加载的 JTAC 和 FT 广播器；底座/JSB/另一臂不受影响。

### 2.5 依赖与环境

| 层 | 依赖及用途 |
|---|---|
| 构建 | ROS 2 Humble、C++17、CMake/ament_cmake、colcon；`generate_parameter_library` 生成参数声明/校验代码 |
| 控制器 | `controller_interface`、`hardware_interface`、`pluginlib`、`rclcpp`/`rclcpp_lifecycle`/`rclcpp_action`、`realtime_tools` |
| 公共算法 | 本仓库 `admittance_controller` 的 `admittance_execution` 与 `AdmittanceRule`；复用轨迹状态机、停止、命令检查、导纳核心、力处理和运动学适配器 |
| 运动学 | `kinematics_interface`、`kinematics_interface_kdl`、URDF/KDL、Eigen、`tf2_eigen`；模型由整机 Xacro 提取本臂链 |
| 接口消息 | `control_msgs`、`trajectory_msgs`、`geometry_msgs`、`std_msgs`、`std_srvs`、`lifecycle_msgs`；启动还使用 `controller_manager_msgs` |
| 启动和工具 | Python 3、`rclpy`、`ament_index_python`、`launch`/`launch_ros`、PyYAML、NumPy、`xacro`、`robot_state_publisher`、`tf2_ros` |
| 假硬件 | `mock_components`、`forward_command_controller`、FT broadcaster、joint state broadcaster；管理器集成测试另用本包 `JtacSimHardware` |
| 规划/显示 | MoveIt 2、OMPL、MoveIt simple controller manager、RViz；JTAC 正式模式层不负责启动这些节点 |
| 实机 | `rokae_inex_hardware`、iNexus SDK、libacl、对应通信/设备配置；底座还涉及夹爪、`hi15_driver` 和 `moon_description_v2` |
| 测试 | gtest/gmock、pytest、真实 `controller_manager`；完整依赖以两个包的 `package.xml`/`CMakeLists.txt` 为准 |

SDK 预期位置为 `rokae_ros2/rokae_inex_hardware/inex-client-sdk/`，包含 `include/`
和 `lib/<架构>/libinex_client.so`。当前 checkout 不含该目录，未完成当前源码的实机
插件构建/加载验证；不能以机器上历史安装的驱动代替当前版本证据。

本控制器不是力矩控制器，也不运行解析 IK；KDL 为导纳提供运动学和雅可比映射。
每臂每次只接收一个目标，忙时拒绝新目标；替换目标必须取消、确认停止，再发送。

---

## 3. 参数与配置

### 3.1 配置文件地图

| 文件 | 管什么 | 谁修改 |
|---|---|---|
| `config/jtac_mode.yaml` | 测试/演示的 JTAC 本体参数、停止、容差、力退出、FT 年龄、每臂声明 | 测试/调参人员 |
| `config/jtac_mode_deployment.yaml` | 实机部署参数模板；必须显式 `calibrated: true` | 实机负责人，标定后 |
| `config/ros2_controllers.yaml` | `<side>_admittance_controller` 的关节、KDL、FT、坐标系、重力补偿、质量/阻尼/刚度；旧 JTC/FT/夹爪声明 | 导纳/实机参数维护者 |
| `config/joint_limits.yaml` | MoveIt 限值；启动时参与限值来源检查和制动可行性参考 | MoveIt/实机负责人 |
| `config/jtac_left_controllers.yaml` 等 | 自包含测试的单臂控制器清单 | 测试入口维护者 |
| `src/moon_jtac_controller_parameters.yaml` | 控制器参数默认值、只读属性、基础校验 | 改控制器代码时；普通调参不要改 |
| `launch/jtac.launch.py` | 启动参数（side、超时、快照目录、日志开关、替换旧 JTC） | 启动/部署人员 |
| `scripts/joint_run_logger.py` | 日志模式、arms、目录、写盘策略 | 日志使用者 |

优先级：
1. 顶层 JTAC 参数（`stop.*`、`ft_freshness`、`force_exit`、`fixed_configuration`、
   `feedback_rate_hz`、`diagnostic_rate_hz`、`trace_logging_enabled`、
   `enable_admittance`）来自 `jtac_mode*.yaml`，不允许在嵌套
   `admittance_controller.*` 中重复定义，否则启动报错。
2. 导纳数值参数来自 `ros2_controllers.yaml` 的 `<side>_admittance_controller`。
3. `robot_description` 由启动入口从整机模型提取单臂链后注入；顶层 `alpha`
   从导纳配置的 `kinematics.alpha` 复制（Humble KDL 需要顶层）。
4. 假硬件只覆盖 `gravity_compensation.CoG`；左右臂仍各自使用自己的 FT/CoG 配置。
5. 源码 YAML 修改不会影响已加载实例，也不会自动覆盖普通安装目录中的副本。
   先重新安装配置包，再停止/重载，核对实际快照；完整流程见 3.5。

参数表的“默认”指控制器声明默认值，不等于本次部署值。正式入口会覆盖其中一部分。
7 维数组严格按 `joints` 顺序；6 维笛卡尔数组按 `[x,y,z,rx,ry,rz]`；力和力矩数组
分别为 `[Fx,Fy,Fz]`、`[Tx,Ty,Tz]`。本项目手臂关节单位为 rad、rad/s、rad/s²，
时间为 s，距离/CoG 为 m，力为 N，力矩为 N·m。不要用角度值填写弧度参数。

### 3.2 `jtac_mode.yaml` 字段

| 字段 | 含义 |
|---|---|
| `configuration_name` | 运行标识，只用于记录；不能用名称推断参数值 |
| `profile` / `calibrated` / `driver_limits_verified` | 配置档和部署门槛；实机必须显式核定 |
| `driver_limits_source` | 驱动限值、版本/配置及核对记录来源；部署时不可空 |
| `controller_type` | JTAC 插件类型，固定 `moon_jtac_controller/MoonJtacController` |
| `arms.<side>.controller` | 同名控制器实例名，例如 `left_arm_controller` |
| `arms.<side>.ft_broadcaster` | 本臂 FT 广播器名 |
| `arms.<side>.admittance_controller` | 导纳参数来源键，例如 `left_admittance_controller` |
| `arms.<side>.tool` | 工具名称/质量/CoG/标定说明，仅记录；重力补偿仍用导纳 CoG |
| `arms.<side>.tool.name` / `calibration` | 工具身份及标定记录编号/日期，须与实物一致 |
| `arms.<side>.tool.mass_kg` / `cog_m` | 记录用质量 kg、3 元 CoG m；不自动换算或覆盖重力补偿 |
| `arms.<side>.jtac.*` | JTAC 本体参数，展开后写入控制器参数 |
| `arms.<side>.jtac.stop` | 软件停止参数，数组顺序与关节一致 |
| `arms.<side>.jtac.stop_timing` | 启动时验证停止时间门槛；不是控制器运行参数 |
| `arms.<side>.jtac.tolerances` | 四类默认容差 |
| `arms.<side>.jtac.position_min/max/max_velocity/max_acceleration` | 逐关节限值；空数组表示不启用 |
| `fake_hardware.gravity_compensation_override` | 假硬件 CoG 覆盖；实机不使用 |
| `fake_hardware.force_injection` | 假硬件零力注入说明/话题模板 |

`stop_timing.response_latency_s` 为用于启动检查的驱动/控制响应延迟预算，
`stop_timing.confirmation_margin_s` 为额外确认时间余量，单位均为 s。
它们不改变伺服周期，也不会自动增加运行期停止距离；距离余量另由
`stop.stop_position_margin` 明确给出。

`jtac.*` 到控制器参数的映射：

| `jtac_mode.yaml` | 控制器参数 |
|---|---|
| `jtac.enable_admittance` | `enable_admittance` |
| `jtac.fixed_configuration` | `fixed_configuration` |
| `jtac.feedback_rate_hz` | `feedback_rate_hz` |
| `jtac.diagnostic_rate_hz` | `diagnostic_rate_hz` |
| `jtac.trace_logging_enabled` | `trace_logging_enabled` |
| `jtac.ft_freshness.max_age_s` | `ft_freshness_max_age` |
| `jtac.force_exit.*` | `force_exit.*` |
| `jtac.stop.*` | `stop.*` |
| `jtac.tolerances.path.default_position` | `default_path_position_tolerance` |
| `jtac.tolerances.path.per_joint` | `default_path_position_tolerance_per_joint` |
| `jtac.tolerances.goal.default_position` | `default_goal_position_tolerance` |
| `jtac.tolerances.goal.position_per_joint` | `default_goal_position_tolerance_per_joint` |
| `jtac.tolerances.goal.default_velocity` | `default_goal_velocity_tolerance` |
| `jtac.tolerances.goal.velocity_per_joint` | `default_goal_velocity_tolerance_per_joint` |
| `jtac.tolerances.following.position` | `following_position_tolerance` |
| `jtac.tolerances.following.per_joint` | `following_position_tolerance_per_joint` |
| `jtac.tolerances.completion.position` | `completion_position_tolerance` |
| `jtac.tolerances.completion.position_per_joint` | `completion_position_tolerance_per_joint` |
| `jtac.tolerances.completion.velocity` | `completion_velocity_tolerance` |
| `jtac.tolerances.completion.velocity_per_joint` | `completion_velocity_tolerance_per_joint` |
| `jtac.tolerances.completion.endpoint_velocity` | `endpoint_velocity_tolerance` |
| `jtac.tolerances.completion.goal_completion_timeout` | `goal_completion_timeout` |
| `jtac.tolerances.start.position` | `start_position_tolerance` |
| `jtac.tolerances.start.velocity` | `start_velocity_tolerance` |
| `jtac.tolerances.start.lateness` | `goal_start_lateness_tolerance` |
| `jtac.position_min/max` | `position_min` / `position_max` |
| `jtac.max_velocity` | `max_velocity` |
| `jtac.max_acceleration` | `max_acceleration` |

### 3.3 控制器参数表

“运行中修改”列针对 `fixed_configuration=true` 的正式模式。

#### 3.3.1 身份、结构和策略（Immutable）

| 参数 | 默认 | 含义 | 运行中修改 |
|---|---|---|---|
| `joints` | 必填 | 控制器关节顺序；JTAC 按此顺序计算 | 拒绝 |
| `command_interfaces` | `["position"]` | 第一版只支持位置命令 | 拒绝 |
| `state_interfaces` | `["position","velocity"]` | 需要位置和速度反馈 | 拒绝 |
| `action_name` | `~/follow_joint_trajectory` | 标准 Action 名；默认节点相对名 | 拒绝 |
| `enable_admittance` | `false` | 是否经真实 AdmittanceRule 生成候选 | 拒绝 |
| `robot_description` | `""` | 单臂 URDF；启导纳时由入口注入 | 拒绝 |
| `alpha` | `0.0005` | KDL 阻尼项，顶层参数 | 拒绝 |
| `fixed_configuration` | `true` | 固定配置策略 | 拒绝 |
| `configuration_name` | `""` | 运行标识 | 拒绝 |
| `configuration_source` | `""` | 配置来源标识 | 拒绝 |
| `configuration_source_digest` | `""` | 展开参数文件摘要 | 拒绝 |
| `configuration_record_dir` | `""` | 运行记录输出目录；空表示不落盘 | 拒绝 |
| `ft_freshness_max_age` | `0.5` s | FT `age` 上限 | 拒绝 |
| `force_exit.*` | 关闭/空 | 补偿后 base 系力/力矩阈值 | 拒绝 |

#### 3.3.2 运动、轨迹和限值（Motion）

| 参数 | 默认 | 含义 | 运行中修改 |
|---|---|---|---|
| `position_min` / `position_max` | `[]` | 逐关节位置边界；空表示不启用 | 拒绝 |
| `max_velocity` | `[]` | 逐关节速度上限；空表示不启用 | 拒绝 |
| `max_acceleration` | `[]` | 逐关节加速度上限；空表示不启用 | 拒绝 |
| `max_trajectory_points` | `10000` | 单目标最大点数 | 拒绝 |
| `max_trajectory_duration` | `60.0` s | 单目标最大时长 | 拒绝 |
| `start_position_tolerance` | `0.1` | 接管时保持快照与实际位置允许偏差 | 拒绝 |
| `start_velocity_tolerance` | `0.1` | 接管时实际速度与准备快照允许偏差 | 拒绝 |
| `goal_start_lateness_tolerance` | `0.1` s | 目标 stamp 过期容差；超过拒绝，不截断 | 拒绝 |
| `endpoint_velocity_tolerance` | `0.001` | 接收时允许的末点速度绝对值 | 拒绝 |
| `default_path_position_tolerance` | `0.1` | Action 路径位置默认容差 | 拒绝 |
| `default_goal_position_tolerance` | `0.01` | Action 目标位置默认容差 | 拒绝 |
| `default_goal_velocity_tolerance` | `0.01` | Action 目标速度默认容差 | 拒绝 |
| `following_position_tolerance` | `0.1` | 项目级跟随保护；Action `-1` 不能关闭 | 拒绝 |
| `completion_position_tolerance` | `0.02` | 收尾时最后命令相对终点的位置条件 | 拒绝 |
| `completion_velocity_tolerance` | `0.01` | 收尾时实际速度相对零的条件 | 拒绝 |
| `goal_completion_timeout` | `1.0` s | 控制器级到位/停止结果等待时限；0 关闭 | 拒绝 |
| `control_period.min` / `control_period.max` | `0` / `0` | 允许的控制周期范围，单位 s；0 关闭对应边界 | 拒绝 |

上述所有 `*_per_joint` 数组默认空；非空时长度必须等于关节数。逐关节项为 0 或
缺省时回退全局默认值。

这里的顶层 `position_min/max`、`max_velocity`、`max_acceleration` 用于 JTAC
轨迹验证及最终命令检查。为空时，**不会因为 URDF/MoveIt 中有数值而自动补齐这些
JTAC 限值**；启动报告引用 URDF/MoveIt 做来源和停止时间检查不等于限值已经启用。
实机部署门槛要求这四组数组显式填写。降低 MoveIt 的规划速度比例也不等于降低
导纳叠加后最终命令的速度上限。

#### 3.3.3 软件停止（Stop）

| 参数 | 默认 | 含义 | 运行中修改 |
|---|---|---|---|
| `stop.stop_deceleration` | `[]` | 逐关节停止减速度；空表示不具备软件停止能力 | 拒绝 |
| `stop.stopped_velocity_tolerance` | `[]` | 停止确认的速度阈值；空使用 `1e-3` | 拒绝 |
| `stop.stop_position_tolerance` | `[]` | 相对停止终点的位置阈值；空使用 `1e-3` | 拒绝 |
| `stop.stop_following_error` | `[]` | 停止期间实际相对停止命令的跟随误差；空使用 `0.1` | 拒绝 |
| `stop.stop_position_margin` | `[]` | 停止终点预测的额外制动距离；空使用 0 | 拒绝 |
| `stop.stop_settle_duration` | `0.1` s | 反馈条件需连续满足的时间 | 拒绝 |
| `stop.stop_timeout` | `1.0` s | 从停止请求到反馈确认的总时限 | 拒绝 |

`stop_deceleration` 为空时，取消、超限、计算失败无法做软件停止，只能进入 Fault。
`stop_timeout` 必须大于 `stop_settle_duration` 加至少一个控制周期，否则正常候选会
被制动可行性预检持续判为不可行。停止时间门槛在启动时由 `jtac_setup.py` 检查：
`最坏停止时间 + settle + response_latency + confirmation_margin <= stop_timeout`。

#### 3.3.4 诊断（Diagnostic）

| 参数 | 默认 | 含义 | 运行中修改 |
|---|---|---|---|
| `trace_logging_enabled` | `true` | 是否输出执行 trace 文本日志；不控制 JSON/CSV 发布 | 允许 |
| `feedback_rate_hz` | `50` | 周期 Action feedback 上限；0 关闭周期反馈 | 允许 |
| `diagnostic_rate_hz` | `50` | `~/jtac_status` 周期采样上限；0 只关闭采样 | 允许 |
| `use_sim_time` | ROS 决定 | 影响 ROS 时钟与目标启动时间判定；积分仍用传入 period | 允许，但真机保持 false，运行中不要切换时间源 |

诊断参数更新不改变运动/导纳/停止版本，不重建导纳，不改变配置摘要。终态、候选拒绝、
停止失败事件不受 `diagnostic_rate_hz` 限制。

#### 3.3.5 导纳、FT 和力退出

| 参数 | 默认 | 含义 | 修改位置 |
|---|---|---|---|
| `enable_admittance` | `false` | 是否启用导纳候选 | `jtac_mode*.yaml` |
| `admittance_controller.base_transform_topic` | 配置值 | 外部基座变换话题 `world <- base_link` | `ros2_controllers.yaml` |
| `admittance_controller.base_transform_timeout_s` | `0.5` | 本机接收时刻起的断流超时 | `ros2_controllers.yaml` |
| `admittance_controller.kinematics.*` | 配置值 | KDL 插件、tip、base、alpha 等 | `ros2_controllers.yaml` |
| `admittance_controller.ft_sensor.*` | 配置值 | FT 名称、frame、作用点 | `ros2_controllers.yaml` |
| `admittance_controller.control.frame.id` | 配置值 | 导纳控制坐标系 | `ros2_controllers.yaml` |
| `admittance_controller.fixed_world_frame.frame.id` | 配置值 | 世界/重力固定坐标系 | `ros2_controllers.yaml` |
| `admittance_controller.gravity_compensation.*` | 配置值 | 工具重力/CoG 补偿 | `ros2_controllers.yaml` |
| `admittance_controller.admittance.mass/damping_ratio/stiffness/selected_axes` | 配置值 | 导纳动力学参数；没有直接设置 `damping` 的参数 | `ros2_controllers.yaml` |
| `ft_freshness_max_age` | `0.5` s | FT `valid/age/sequence` 的 age 上限 | `jtac_mode*.yaml` |
| `force_exit.enabled` | `false` | 是否启用独立力/力矩退出 | `jtac_mode*.yaml` |
| `force_exit.max_force` | `[]` | Fx/Fy/Fz 阈值，0 关闭该轴 | `jtac_mode*.yaml` |
| `force_exit.max_torque` | `[]` | Tx/Ty/Tz 阈值，0 关闭该轴 | `jtac_mode*.yaml` |

导纳启用时还必须具备：
- `<ft_sensor.name>/force.x`、`force.y`、`force.z`、`torque.x`、`torque.y`、
  `torque.z` 六个 state 接口；
- `<ft_sensor.name>/valid`、`/age`、`/sequence` 三个有效性接口；
- 外部基座变换话题，方向必须是 `fixed_world_frame.frame.id <- kinematics.base`；
- 与控制器关节顺序一致的 `admittance_controller.joints`。

FT 数值有限但 `valid != 1`、`age < 0`、`age > ft_freshness_max_age` 或
`sequence < 0` 时按输入失效处理，不会因为“数值没变”继续使用旧测量。

这里依赖驱动正确维护 `valid/age/sequence`；不能由注入端无限重复 `valid=1, age=0`
冒充新数据。硬件 FT 年龄取自本机单调时钟；关节反馈的已知限制见第 7.3 节。

#### 3.3.6 导纳参数逐项说明

下表路径相对 `ros2_controllers.yaml:<side>_admittance_controller.ros__parameters`；
加载到 JTAC 节点时统一加前缀 `admittance_controller.`。此处所有控制参数均需卸载后
重新加载，不使用旧模式的在线参数组管理器。

| 参数 | 当前来源/默认 | 含义与调整要求 |
|---|---|---|
| `joints` | 本侧 7 关节 | 顺序必须与 JTAC、模型活动链和逐关节数组一致 |
| `command_interfaces` / `state_interfaces` | position / position+velocity | 与外层 JTAC 一致；不借此扩展命令接口 |
| `kinematics.plugin_package` | `kinematics_interface` | 运动学插件查找包 |
| `kinematics.plugin_name` | `kinematics_interface_kdl/KinematicsInterfaceKDL` | 实际加载的 KDL 插件 |
| `kinematics.base` | `Waist_Link2` | 单臂运动学链根，也是补偿后力阈值比较的坐标系 |
| `kinematics.tip` | `left_tcp` / `right_tcp` | 运动学末端，必须在提取后的模型中 |
| `kinematics.alpha` | 配置 `0.0005` | 雅可比伪逆阻尼；入口同步到顶层 `alpha`，修改后需重新验证奇异位形附近行为 |
| `ft_sensor.name` | `left_ft_sensor` / `right_ft_sensor` | 硬件 state interface 前缀，必须与 URDF sensor 一致 |
| `ft_sensor.frame.id` | 本侧 `*_ft_sensor_link` | 原始六维力的坐标系及作用点；不单独配置一个“作用点数值” |
| `ft_sensor.filter_coefficient` | 配置 `0.1`，库默认 `0.05` | 指数滤波系数 c∈[0,1]，`y=c*x+(1-c)*y_prev`；小值增加滤波延迟，0 会冻结滤波输出，实机不得作为正常工作值 |
| `control.frame.id` | 本侧 TCP | 选择轴和笛卡尔导纳使用的控制坐标系 |
| `fixed_world_frame.frame.id` | `base_link` | 重力沿该坐标系负 Z 方向；外部变换的 parent |
| `gravity_compensation.frame.id` | 本侧传感器系 | CoG 所在坐标系，模型中必须可解析 |
| `gravity_compensation.CoG.pos` | 各臂标定的 3 元数组 | 工具质心位置 m；换工具/负载后重新标定 |
| `gravity_compensation.CoG.force` | 各臂标定重量 | 重量 N，约为质量 kg×9.81；不是质量值，也不从 `tool.mass_kg` 自动读取 |
| `admittance.selected_axes` | 当前六轴 true | 6 个 bool，决定哪些控制坐标轴参与导纳 |
| `admittance.mass` | 各臂 6 元配置 | 平移虚拟质量 kg、转动虚拟惯量 kg·m²；必须为正，减小会增大同一力下的加速度 |
| `admittance.stiffness` | 各臂 6 元配置 | 平移 N/m、转动 N·m/rad；非负，增大提高回归参考的作用 |
| `admittance.damping_ratio` | 各臂 6 元配置 | 无量纲阻尼比 ζ；实现由 `D=2*ζ*sqrt(M*K)` 计算阻尼，需结合周期评估离散稳定性 |
| `admittance.joint_damping` | 库默认 `5.0` | 关节导纳速度偏移上的附加衰减系数；进入加速度项，量纲 1/s |
| `base_transform_topic` | `/admittance/base_transform` | `base_link <- Waist_Link2` 外部变换；正式入口要求可用 |
| `base_transform_timeout_s` | `0.5` | 最后有效消息本机接收时间起的超时，非 header 年龄；与启动 `transform_max_age` 协调 |

质量/刚度/阻尼的具体值以各臂实际展开快照为准。特别是 `K=0` 时按当前换算公式
`D` 也为 0，即使 ζ 非零也不会得到该轴的直接笛卡尔阻尼。不要把“仅增大阻尼比”
理解为任意配置下都更稳定。FT 零偏和单位换算在硬件 Xacro，见 3.10。

#### 3.3.7 导纳候选约束与旧串联字段的边界

以下路径也相对导纳源配置；默认标量 0、数组 `[]`、开关 true。

| 参数 | 含义 |
|---|---|
| `admittance.max_joint_position_offset` | 全关节位置导纳偏移上限 rad；0 关闭标量限值 |
| `admittance.max_joint_position_offset_array` | 7 元逐关节位置偏移上限；非空时覆盖标量 |
| `admittance.enable_joint_position_offset_limit` | 是否执行位置偏移接受检查 |
| `admittance.max_joint_velocity_offset` | 全关节速度偏移上限 rad/s |
| `admittance.max_joint_velocity_offset_array` | 7 元逐关节速度偏移上限；非空覆盖标量 |
| `admittance.enable_joint_velocity_offset_limit` | 是否执行速度偏移接受检查 |
| `admittance.max_joint_acceleration_offset` | 全关节加速度偏移上限 rad/s² |
| `admittance.max_joint_acceleration_offset_array` | 7 元逐关节加速度偏移上限；非空覆盖标量 |
| `admittance.enable_joint_acceleration_offset_limit` | 是否执行加速度偏移接受检查 |

这些非空数组必须长度为 7、每项为有限正数。超阈值拒绝整个候选并走停止流程，
不会裁剪积分或实施抗积分饱和。当前已迁入位置偏移 `[0.3]×7 rad` 和速度偏移
`[1.0]×7 rad/s` 并启用。加速度偏移仍使用默认标量 0，未启用；它与顶层最终命令
加速度上限不同。源分支在边界处钳制，目标分支在边界外拒绝候选，需验证行为差异。

公共导纳参数声明还包含下列旧串联控制器字段，但它们**没有接入 JTAC 外层最终命令
检查器**，不能用来代替 JTAC 顶层限值：

| 旧字段（`admittance.` 下） | 旧用途及 JTAC 对应方式 |
|---|---|
| `max_joint_position_step`、`max_joint_position_step_array`、`enable_joint_position_step_limit` | 逐周期位置变化约束；JTAC 不读取这些字段，不存在同名的正式模式调参入口 |
| `max_joint_velocity_step`、`max_joint_velocity_step_array`、`enable_joint_velocity_step_limit` | 逐周期速度变化约束；JTAC 不读取；最终加速度使用顶层 `max_acceleration` |
| `joint_position_margin`、`enable_joint_position_limit` | 旧 URDF 位置边界收缩；JTAC 用顶层 `position_min/max` 明确给出边界 |
| `max_joint_velocity`、`enable_joint_velocity_limit` | 旧最终速度约束；JTAC 用顶层 `max_velocity` |
| `max_joint_acceleration`、`enable_joint_acceleration_limit` | 旧最终加速度约束；JTAC 用顶层 `max_acceleration` |

源配置的 `command_joints`、`chainable_command_interfaces`、
`enable_parameter_update_without_reactivation` 不作为 JTAC 功能迁入。
源配置根部的 `control_period` 不在展开白名单内；JTAC 周期约束使用顶层
`control_period.min/max`，默认两者为 0。源配置根部 `stop` 等 JTAC 专属字段不允许
与模式配置重复定义；`stop.recover_position_tolerance` 不是 JTAC 的恢复参数。

### 3.4 四类容差

| 检查 | 比较对象 | 参数 | 失败原因 | 阶段 |
|---|---|---|---|---|
| Action 路径容差 | 实际 - 当前名义参考 | `path_tolerance` / `default_path_position_tolerance` | `PathToleranceViolation` | Executing / EndpointWait |
| Action 目标容差 | 实际 - 名义终点 | `goal_tolerance` / `default_goal_*` | `GoalToleranceViolation` | EndpointWait / 停止后复核 |
| 项目跟随保护 | 实际 - 上周期已写命令 | `following_position_tolerance` | `FollowingError` | Executing / EndpointWait |
| 项目收尾条件 | 最后命令相对终点、实际速度相对零 | `completion_position/velocity_tolerance` | `CompletionConditionNotSatisfied` | EndpointWait / 停止后复核 |

Action 容差语义：
- 未指定关节：使用默认值；
- `0`：回退默认值；
- 正数：覆盖本次目标的该分量；
- `-1`：只关闭这一项 Action 检查；
- 其它负数、NaN、Inf：拒绝目标；
- 正加速度容差：拒绝目标（第一版没有加速度反馈）。

Action 容差不写回全局配置，不改变 `configuration_status` 的参数摘要；它是单次目标
快照。

### 3.5 参数生效边界

| 类别 | 运行中修改结果 |
|---|---|
| `Immutable` | 拒绝，必须重新配置 |
| `Motion` | 整次事务拒绝，参数服务器保持旧值，不产生 pending |
| `Stop` | 拒绝 |
| `Diagnostic` | 允许立即更新，不改变运动/导纳/停止版本 |

`set_parameters_atomically` 中只要混入一个禁止项，整次事务失败；同一请求里的诊断
项也不会部分生效。

修改固定配置的完整顺序：

```
停止目标
  -> stop_jtac_mode.py 等待 stopped + stop_confirmed=true
  -> 确认本臂控制器已卸载，底座/JSB 仍 active
  -> 修改 jtac_mode*.yaml（必要时同步 ros2_controllers.yaml）
  -> 重新安装 moon_moveit_config，并在启动终端 source 同一安装空间
  -> 重新启动 jtac.launch.py
  -> 核对新的 configuration_status.session_id / parameter_digest / 参数快照
  -> 再发送新目标
```

不要在运行中调用 `SetParameters` 修改固定运动/停止参数，也不要用旧 free/push
管理器“热切换”。

只修改模式 YAML/导纳源 YAML 时，在工作区执行：

```bash
colcon build --packages-select moon_moveit_config
source install/setup.bash
ros2 pkg prefix --share moon_moveit_config
```

最后一条显示真正读取的 share 目录；核对其中的配置文件和启动输出的展开参数快照。
不要直接改临时展开文件，下一次启动会重新生成。修改控制器参数声明/默认值时还需
重新构建 `moon_jtac_controller`；修改公共导纳算法时同时重建 `admittance_controller`
及其依赖消费者。共享库已加载的管理器进程未必会因控制器 unload 而装入新库，
部署新二进制版本应安排停止后重启底座进程。

修改 URDF/Xacro、FT 零偏/比例、关节方向或硬件伺服周期，需要在安全停止后重启
硬件底座，让硬件重新读取模型；仅重载 JTAC 不会更新已经创建的硬件接口。
底座默认 `power_on_at_activate=true`，重启属于真实硬件操作，不是纯参数预览。

### 3.6 修改参数速查

| 想改什么 | 改哪里 |
|---|---|
| 单臂启用/禁用导纳 | `jtac_mode*.yaml` 的 `arms.<side>.jtac.enable_admittance`；当前 deployment 门槛要求启用 force_exit，进而要求导纳开启 |
| 停止减速度/超时/确认阈值 | `jtac_mode*.yaml` 的 `arms.<side>.jtac.stop` |
| 停止时间门槛 | `jtac_mode*.yaml` 的 `jtac.stop_timing`（只影响启动校验） |
| 路径/目标/跟随/收尾默认容差 | `jtac_mode*.yaml` 的 `jtac.tolerances` |
| 位置/速度/加速度限值 | `jtac_mode*.yaml` 的 `jtac.position_min/max/max_velocity/max_acceleration` |
| 工具质量/CoG/重力补偿 | 导纳 CoG 在 `ros2_controllers.yaml`；`tool` 块只是记录 |
| 质量/阻尼/刚度/选择轴 | `ros2_controllers.yaml` 的 `<side>_admittance_controller` |
| FT 名称/frame/作用点 | `ros2_controllers.yaml` 的 `ft_sensor.*` |
| 外部基座变换话题/超时 | `ros2_controllers.yaml` 的 `admittance_controller.base_transform_*` |
| FT 最大年龄 | `jtac_mode*.yaml` 的 `jtac.ft_freshness.max_age_s` |
| 力/力矩退出阈值 | `jtac_mode*.yaml` 的 `jtac.force_exit` |
| 诊断限频/日志开关 | `jtac_mode*.yaml` 的 `jtac.feedback_rate_hz` / `diagnostic_rate_hz` / `trace_logging_enabled` |
| 起点/迟到容差 | `jtac_mode*.yaml` 的 `jtac.tolerances.start.position/velocity/lateness` |
| 轨迹点数/时长/控制周期上下界 | 控制器支持，但正式模式展开器尚未暴露；需受控扩展 `jtac_setup.py` 的字段校验和参数映射并补测试，或修改声明默认值后重新构建。直接往模式 YAML 添加这些键会被拒绝 |
| 实机部署门槛 | `jtac_mode_deployment.yaml` 的 `calibrated` / `driver_limits_verified` |
| 启动超时/快照目录/替换旧 JTC | `jtac.launch.py` 的 launch 参数 |

### 3.7 配置身份与运行记录

| 字段 | 含义 |
|---|---|
| `configuration_name` | 运行标识，例如“单臂低速验证配置” |
| `configuration_source` | 例如 `config/jtac_mode.yaml#arms.left` |
| `configuration_source_digest` | 启动入口展开参数文件的 `sha256:` 摘要 |
| `session_id` | 每次 `on_configure` 的唯一会话（UTC 时间 + 进程 + 序号） |
| `parameter_digest` | 控制器实际加载参数的 `fnv1a64:` 摘要 |
| `code_version` | 构建时 Git 提交/分支/dirty 标记 |
| `loaded_at` | 本地配置时间 |

- `parameter_digest` 不包含配置名称、记录路径、诊断频率或 `trace_logging_enabled`。
- `configuration_record_dir` 非空时，配置期写出 `jtac_config_<session_id>.json`；
  内容包括已解析的实际参数、默认容差、关节、frame、代码版本和记录路径。
- 磁盘 YAML 修改不会改变当前运行实例；重新 configure 才生成新会话、新摘要、新文件。

### 3.8 正式启动参数

下表是 `jtac.launch.py` 的参数，不是控制器 ROS 参数。

| 参数 | 默认 | 含义 |
|---|---|---|
| `side` | `left` | left/right；每次启动一个本臂实例 |
| `use_fake_hardware` | `false` | 决定测试/部署配置和假硬件重力覆盖；不是切换正在运行的底座硬件的开关 |
| `controller_manager` | `/controller_manager` | 已存在的管理器完整节点名 |
| `robot_description_topic` | `/hardware/robot_description` | 底座模型话题；demo 常用 `/robot_description` |
| `namespace` | 空 | 辅助节点命名空间；不统一重写所有服务/Action 名称，第一版交接流程使用默认无命名空间布局 |
| `model_timeout` | `60.0` s | 等待模型 |
| `transform_timeout` | `60.0` s | 等待有效外部变换 |
| `manager_timeout` | `30.0` s | 等待管理器服务 |
| `verify_timeout` | `60.0` s | 等待类型、active 状态和接口认领符合预期 |
| `transform_max_age` | `0.5` s | 启动时变换时效门槛，运行期另看导纳 `base_transform_timeout_s` |
| `param_snapshot_dir` | `~/.ros/moon_jtac_params` | 展开 YAML、来源记录和运行配置 JSON 的目录 |
| `stop_timeout` | `15.0` s | 模式入口等待停止确认的时间；不同于控制器 `stop.stop_timeout` |
| `replace_inactive_legacy` | `false` | 显式允许替换已 inactive、无接口认领且确认静止的旧 JTC |
| `use_joint_logger` | `false` | 是否启动 JTAC 日志器；实机验证建议 true |
| `joint_log_dir` | `/home/test/rokae_yunkong_ws/src/robot_hardware/joints_logs` | 当前代码的历史默认目录；部署时显式传入本机可写目录，例如 `$HOME/.ros/moon_joint_logs` |

停止客户端 `stop_jtac_mode.py` 支持 `--side left|right`、`--timeout 30`（总等待秒数）。
它当前使用默认绝对服务名 `/controller_manager`、`/prepare_jtac_chain_<side>/...`、
`/<side>_arm_controller/...`；不要仅设置 launch 的 namespace/自定义管理器就假设
停止工具能够自动适配。入口等待超时宜覆盖控制器停止时限，客户端总超时再包含卸载
余量。超时表示未确认，不应靠增大超时掩盖掉线或停止不可行。

### 3.9 日志器参数

| 参数 | 默认 | 含义 |
|---|---|---|
| `mode` | `position` | `position|chain|jtac`；正式 JTAC launch 注入 jtac |
| `arms` | `both` | `left|right|both`；正式 launch 按 side 注入 |
| `hardware` | `unknown` | `real|fake|unknown` 元数据标识，不改变硬件类型 |
| `log_dir` | `/home/test/rokae_yunkong_ws/src/robot_hardware/joints_logs` | 当前历史默认值；建议通过 launch 的 `joint_log_dir` 显式覆盖 |
| `use_admittance` / `use_jtac` | false | 未显式指定 mode 时使用的旧兼容开关，正式入口无需设置 |

控制器的 `diagnostic_rate_hz` 决定周期 JSON 采样频率；关键事件走独立发布路径。
`trace_logging_enabled` 控制文本执行轨迹日志，不等于关闭 `jtac_status` 或 CSV；
不要用“关掉 trace”作为关闭整个诊断链的方式。

### 3.10 实机底座关联参数

这些不属于 JTAC 参数，但必须随部署记录核对。

| 来源/参数 | 作用与修改方式 |
|---|---|
| `ros2_controllers.yaml:controller_manager.ros__parameters.update_rate` | 管理器频率，当前 250 Hz；与控制器周期约束、停止延迟预算一起核对 |
| `real.launch.py:servo_period_s` | 硬件通信周期，默认 0.004 s；不自动修改管理器频率 |
| `moon_v2.ros2_control.xacro:feedback_timeout_s` | 关节序号停更超时，当前 3.0 s；当前超时仅返回 ERROR 的缺口见 7.1，减小该值不能代替修复 |
| `moon_v2.ros2_control.xacro:sign_flip_joints` / `body_joint_order` | URDF 与厂商方向/轴序映射；按实物核对，不作为导纳调参项 |
| `power_on_at_activate` / `auto_power_off` | 当前均 true；硬件激活会上电，关闭通信线程时按配置掉电 |
| sensor 的 `ft_slave`、`ft_force_scale`、`ft_torque_scale`、`ft_bias` | 从站、原始值到 N/N·m 的比例和原始计数零偏；先扣 bias 再乘比例；不能与工具重力补偿混用 |
| `moon_v2.urdf.xacro:right_ft_bias` | 右臂零偏的当前 Xacro 参数来源；左臂零偏在 ros2_control Xacro sensor 块 |
| `real.launch.py:right_ft_slave` | 右臂 FT 从站名；按实物配置 |

实机配置不能复用假硬件的重力清零或零力注入。更换工具时同时更新真实 CoG/重量和
`tool` 记录，保留零偏、工具标定、驱动限值、构建版本及最终参数快照。

---

## 4. 运行时行为

### 4.1 状态机

```
Uninitialized
  --激活/建立命令基准--> Hold
  --接管目标--> Running
  --取消/超限/失败/完成--> Stopping
  --停止确认--> Hold + 结果
  --停止失败/超时/反馈失效--> Fault
```

- `Hold`：保持激活/停止终点位置，不自行运动。
- `Running`：唯一轨迹来源；每周期采样名义参考，必要时生成导纳候选。
- `Stopping`：停止命令逐周期减速，反馈确认后才产生终态。
- `Fault`：保持并拒绝新目标，不自动恢复或回退旧模式。

### 4.2 每周期流水线

```
读取硬件位置/速度
  -> 校验周期
  -> 消费接管/取消/参数/等待事件
  -> 按状态选择唯一来源
     Running: 采样轨迹 -> 导纳候选
     Stopping: StopGenerator
     Hold: 保持命令
     Fault: 保持策略
  -> 唯一一次最终检查
  -> 唯一一次写入命令接口
  -> 写入成功后才提交轨迹进度/导纳积分/停止状态
  -> 生成反馈快照、事件和周期耗时
```

关键语义：
- `reference` 是名义采样；`candidate` 是本周期的正常/导纳候选；`command` 是最后
  成功写入命令接口的值；`actual` 是硬件反馈。
- 候选被最终检查拒绝时，`command` 仍是上一次成功写入的值；不会把被拒绝候选说成
  已下发。
- `tau` 只在命令写入成功后提交；首次采样固定 `tau=0`。
- 轨迹段切换不重置导纳积分；新目标、停止、重新 configure 才重置运行期状态。
- 实际加速度没有可靠来源，所有接口都标记不可用，不补零。

### 4.3 停止闭环

```
取消/超限/失败/完成
  -> 请求停止
  -> 从最后已写命令和命令历史差分速度生成减速命令
  -> 每周期写入成功才提交停止状态
  -> 速度归零、终点保持
  -> 实际速度/位置/跟随误差连续满足 stop_settle_duration
  -> stop_confirmed
  -> Hold
  -> 按任务结果发终态
```

- 停止不可行、生成/写入失败、确认超时或反馈失效都进入 Fault，结果明确标记
  `stop not confirmed`。
- 反馈速度不可用时不会确认停止，也不会补零。
- 原始任务原因与停止失败原因分开保存，结果字符串分别输出 `task=`、`stop=`。

### 4.4 反馈与诊断话题

| 话题 | 类型/QoS | 用途 |
|---|---|---|
| `/<controller>/follow_joint_trajectory` | Action | 标准轨迹接口 |
| `/<controller>/jtac_status` | `std_msgs/String`，transient local | 完整诊断 JSON（周期采样 + 事件） |
| `/<controller>/configuration_status` | `std_msgs/String`，transient local | 配置身份，目标前即可读取 |
| `/<controller>/parameter_update_status` | `std_msgs/String`，transient local | 参数 applied/deferred/rejected |
| `/<controller>/exit_status` | `std_msgs/String`，transient local | 停止退出阶段和 `stop_confirmed` |
| `/<controller>/request_stop_and_exit` | `std_srvs/Trigger` | 只请求本实例停止 |

`jtac_status` 的 `diagnostic_version` 当前为 1：字段只追加，改变既有字段含义时
必须递增版本；消费端不得把缺失字段解释为零。

诊断契约的关键分组：
- `kind=sample|event`，`event_kind=final|candidate_rejected|result`；
- `cycle_sequence` / `control_time_ns` / `published_ns`；
- `cycle_compute_ns` / `cycle_compute_max_ns` / `cycle_overrun_count` /
  `measured_cycle_count`；
- `reference` / `candidate` / `command` / `actual` / `error`；
- `candidate.committed` / `commit_result`；
- `checks` 四类检查，`candidate_rejection` 候选拒绝原因；
- `stop` 的 requested/state/confirmed/unconfirmed/failure；
- `reasons.original` 与 `reasons.stop_failure`；
- `versions.goal` / `versions.active` / `versions.match`；
- `configuration` / `goal_tolerances` / `inputs` / `wrench_*`。

### 4.5 错误码

官方码：

| code | 含义 |
|---|---|
| 0 | 成功 |
| -1 | `INVALID_GOAL` |
| -2 | `INVALID_JOINTS` |
| -3 | `OLD_HEADER_TIMESTAMP` |
| -4 | `PATH_TOLERANCE_VIOLATED` |
| -5 | `GOAL_TOLERANCE_VIOLATED` |

项目扩展码（小于 -1000，名称带 `PROJECT_`）：

| code | 含义 |
|---|---|
| -1001 | 力/力矩超限 |
| -1002 | 导纳偏移/速度超限 |
| -1003 | 运动学失败或输出无效 |
| -1004 | 内部数值失败 |
| -1005 | 跟随保护超限 |
| -1006 | 最终命令约束失败 |
| -1007 | 命令接口写入失败（停止已单独确认时） |
| -1008 | 反馈/容差所需输入不可用 |
| -1009 | 执行状态未就绪 |
| -1010 | 停止未确认 |
| -1011 | 项目收尾条件未满足 |
| -1012 | 控制器级完成超时 |
| -1013 | 控制周期异常 |
| -1014 | 控制器停用/切换 |
| -1015 | 未分类内部错误 |
| -1016 | 目标接收后运动/导纳/停止参数版本变化 |
| -1017 | FT 输入失效或新鲜度未知 |

MoveIt 等客户端按“error_code 非 0 即失败”处理；项目码与官方码不相交。

### 4.6 周期耗时

- `cycle_compute_ns`：上一完整 `update()` 的实际执行耗时。
- `cycle_compute_max_ns`：最近一次 configure/activate 重置以来最大值。
- `cycle_overrun_count`：`update()` 耗时大于调用方本次传入 `period` 的次数。
- `measured_cycle_count`：最近一次 configure/activate 重置以来已测周期数。

这些字段只用于诊断，不参与控制或积分。双臂各自统计；日志器按 `side` 分开记录。
测量使用 `steady_clock`，会产生微小开销，不代表实际调度抖动或驱动周期。

---

## 5. 测试模块

### 5.1 C++ 测试

运行：

```bash
colcon test --packages-select moon_jtac_controller --event-handlers console_direct+
colcon test-result --verbose
```

| 目标 | 用例数 | 作用 |
|---|---|---|
| `test_moon_jtac_trajectory_layers` | 52 | 纯数值/无 ROS 节点：轨迹验证、插补、采样、容差、结果映射、目标账本、三缓冲、变换缓冲、配置记录 |
| `test_moon_jtac_controller` | 86 | 控制器生命周期、Action、接管、取消、停止、参数拒绝、诊断、双实例隔离、周期耗时、真实 action client/server |
| `test_jtac_manager_integration` | 6 | 真实 controller_manager + 一阶跟随假硬件：执行、取消、故障锁存、槽位复用、并发结果发送 |
| `test_jtac_admittance_integration` | 7 | 真实 AdmittanceRule + KDL + 六维力接口 + 外部变换：力方向、选择轴、重力补偿、FT 冻结、变换断流、力超限 |

重点用例：
- `test_trajectory_layers`：`reorders_joints_and_prepares_immutable_trajectory`、
  `rejects_nonzero_terminal_velocity`、`builds_quintic_segments_and_reconstructs_endpoints`、
  `contract_separates_candidate_command_commit_and_identity`、
  `event_buffer_preserves_events_in_order`、`ExternalTransformBufferTest.*`、
  `BrakeFeasibilityTest.*`、`ConfigurationRecordTest.*`。
- `test_moon_jtac_controller`：`control_cycle_timing_is_reported_with_overrun_count`、
  `dual_instances_advance_in_parallel_with_independent_configuration`、
  `fixed_configuration_stays_same_across_consecutive_goals`、
  `reload_clears_old_goal_diagnostics_and_events`、
  `diagnostic_events_bypass_rate_limit`、
  `stop_and_exit_fault_is_not_reported_as_confirmed`、
  `action_tolerance_override_is_goal_scoped`。
- 管理器集成：`execute_cancel_stop_confirm_then_next_trajectory`、
  `fault_latches_then_lifecycle_recovery_runs_next_trajectory`、
  `hardware_read_error_never_reports_successful_stop`；
  导纳集成：`ft_interfaces_and_real_rule_are_wired`、
  `external_transform_rotation_enters_gravity_compensation`、
  `ft_freeze_with_finite_values_aborts_as_input_invalid`、
  `transform_outage_direction_and_nonfinite_enter_stop_flow`。

测试硬件：
- `jtac_sim_hardware`：一阶位置跟随，速度来自位置差分；
- 故障模式通过 `jtac_test_hardware_state` 共享库注入（Freeze/Deviation/Invalid/速度偏置/
  FT 冻结等）；
- 它仍不是实机硬件。

### 5.2 Python 测试

运行：

```bash
colcon test --packages-select moon_moveit_config --event-handlers console_direct+
colcon test-result --verbose
```

| 模块 | 作用 |
|---|---|
| `test_jtac_setup.py` | 配置展开、关节顺序、模型提取、限值/停止/容差校验、部署门槛、类型/接口冲突、回滚目标选择器 |
| `test_jtac_config.py` | 控制器 YAML 的名称/类型/Action/关节一致性 |
| `test_launch_wiring.py` | launch 节点、参数、模式管理器开关、正式/测试入口分离 |
| `test_joint_run_logger.py` | JTAC 周期/事件/参数/配置行、raw JSON、缺口/重复/坏 JSON、旧锁存、磁盘故障、双臂分流、周期耗时、元数据 |
| `test_jtac_client.py` | MoveIt 客户端字段兼容、项目错误码按失败处理、配置状态解析 |
| `test_installed_entries.py` | 安装前缀中的脚本/模块/config/launch/docs 清单、可执行位、`ros2 pkg executables`、`--help` |
| `test_left_arm_joint_step.py` | 左臂手动客户端默认值/限值/接口检查/不切换参数组 |
| `test_waist_arm_joint_step.py` | 腰臂组合手动客户端、共享硬件组件、真实模式拒绝 mock |
| `test_cartesian_motion.py` | 笛卡尔客户端、反馈/FT 新鲜度、执行监视、取消、MoveIt/JTAC 识别 |
| `test_ft_calibrate.py` | FT/工具/CoG 标定数学、姿态、静态窗口、解析 |
| `test_admittance_model.py` | 单臂模型重根，只保留本臂链和传感器/工具固定链 |
| `test_admittance_modes.py` | 旧 free/push 管理器（历史实现，不属于第一版支持） |
| `test_spawn_admittance_chain.py` | 旧串联 spawn 命令（历史实现） |

当前共 **239 项 Python 测试，13 个 pytest 入口**。

### 5.3 端到端脚本

| 脚本 | 覆盖 | 运行 |
|---|---|---|
| `run_jtac_mode_integration.py` | 底座 + 正式模式层反复启停、参数快照、晚订阅、运行中普通/原子参数拒绝、标准 Action、取消、停止退出、同名类型冲突、重复启动、日志重建；**23 项 PASS** | `python3 moon_moveit_config/test/run_jtac_mode_integration.py --domain-id 188` |
| `run_jtac_moveit_integration.py` | 单臂 + 真实 MoveIt OMPL 规划执行、字段兼容、配置身份、两条连续轨迹、非法末速度拒绝、取消停止、取消后下一目标；左/右各 **11 项 PASS** | `python3 moon_moveit_config/test/run_jtac_moveit_integration.py --side left --domain-id 191` |
| `run_admittance_integration.py` | 旧串联导纳链/位置模式对照；历史验收，不是 JTAC 第一版入口 | 见旧文档 |
| `run_cartesian_integration.py` | 笛卡尔手动客户端集成；辅助验证 | 见旧文档 |

E2E 只允许在假硬件上运行；脚本会拒绝非 `mock_components/GenericSystem` 硬件，并
要求所选 ROS 域没有已有 `controller_manager`。

### 5.4 全量验证

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --event-handlers console_direct+ --packages-select \
  moon_jtac_controller moon_moveit_config
colcon test-result --verbose
```

2026-11-23 本轮实测证据（当前工作树含未提交修改）：

| 项目 | 结果/范围 |
|---|---|
| JTAC 临时目录重新构建 | 成功，复用工作区已安装的公共依赖；未重建缺 SDK 的实机插件 |
| JTAC CTest | 4/4 测试目标通过，内部共 151 gtest：52+86+6+7 |
| 配置包 Python | 按项目的独立 pytest 进程方式运行 13 个测试文件，239/239 通过 |
| 新增临时掉线复现 | **失败，发现缺陷**：read 返回 ERROR 后，旧零速度仍使保持目标得到 SUCCEEDED，详情见 7.1 |
| E2E/实机 | 本轮未启动实机、未重跑启停/MoveIt E2E；此前记录为启停 23 PASS、MoveIt 左右各 11 PASS |

本轮日志位于 `/tmp/jtac_real_review_20261123/`：`build.log`、`ctest.log`、
`pytest_isolated.log`、`read_error_reproducer.cpp`、`read_error_reproducer.log`。
临时目录不保证持久保存，交接归档时复制到项目验收记录目录，并保留对应源码版本和
未提交差异；本次只按授权修改 README，没有把临时测试写回源码。

不要将所有 `test_*.py` 合并到一个 pytest 进程作为安装验证：本轮该方式得到
238 通过、1 失败，原因是其他测试导入源码模块后污染安装前缀检查；按 CMake 的独立
进程方式重跑全部 239 项通过。此前 `colcon test-result` 的 663 汇总项属于历史聚合
结果，不等同于新增 663 个独立控制器用例。实机驱动的历史 2 个 ctest Not Run 和
未构建包也不能被写成“全工作区全部通过”。

---

## 6. 日志与数据重建

日志器支持 `mode=position|chain|jtac` 和 `arms=left|right|both`。JTAC 模式只订阅
本臂 `jtac_status`、`parameter_update_status`、`configuration_status`，不订阅旧导纳
节点。

JTAC 运行目录：

| 文件 | 内容 |
|---|---|
| `jtac_cycles.csv` | 每条 `kind=sample` 一行；`stamp_ns=control_time_ns`；含耗时列 |
| `jtac_events.csv` | 终态/候选拒绝事件，列与 cycles 相同；关键事件有界缓冲 |
| `jtac_parameters.csv` | 参数 applied/deferred/rejected，含会话和三个版本 |
| `jtac_joints.csv` | 逐关节 long 格式；前 15 列与旧 `joints.csv` 完全一致 |
| `jtac_configurations.csv` | 配置身份、关节顺序、frame、记录路径 |
| `raw/jtac_raw.jsonl` | 每条消息一行，保留控制器原始 JSON |
| `metadata.json` | schema 4：代码/硬件/模式/控制器、关节顺序、配置/记录、限值/停止、格式/关联键、计数、周期耗时 |

关联键：

```
(side, controller_instance, goal_id, generation, cycle_sequence, joint)
```

`stamp_ns` 是控制周期时间，不是订阅到达时间；`received_ns` 只表示传输到达。
`metadata.counters` 记录 malformed_json、missing_fields、duplicate_frames、
out_of_order_frames、cycle_gaps、max_cycle_gap、stale_latched_dropped、write_errors、
sample_rows_dropped、critical_received/delivered/dropped。

日志写入失败不会阻塞或控制机器人运动；普通采样可以显式丢弃并计数，终态/参数事件
单独缓冲并报告交付情况。启动时按会话 UTC 时间和 `published_ns` 丢弃上一轮锁存消息。

`command_source=jtac_interface`，`command_stage=pre_driver_limit`：`command_*` 是
控制器写入 ros2_control command interface 的值，位于驱动限幅/符号转换/通信之前，
不是电机实际接收指令。

---

## 7. 交接注意事项与已知限制

### 7.1 实机参数迁移后的状态

已从 `motion/JTAC/bridge/xuxun` 提交 `fc8f1a52246950cd90eb021e11197555b4dc0171`
定向迁移全身模型实机参数。映射、数值、来源、功能差异和逐字段待办见
[参数迁移与缺口清单](../moon_moveit_config/docs/admittance/jtac_parameter_migration.md)。

- 已完成：FT 比例/左右零偏、左右工具 CoG/重量及记录、含 0.05 rad 内缩余量的位置
  边界、速度/加速度上限、停止减速度、停止速度阈值/名义确认窗口/超时、力阈值、
  导纳位置/速度偏移接受阈值、目标位置与速度容差。
- 保持既有正确值：各臂 frame/KDL、质量/阻尼比/刚度、滤波系数和外部变换配置。
- 已根据完整导纳日志补齐候选值：path=0.35 rad、following=0.05 rad、completion
  速度=0.01 rad/s；FT年龄、停止、接管和收尾等待使用明确标注的暂估值。
- M/K/阻尼比6/六轴选择与实测一致，滤波配对支持0.1；保留这些已有值。
- 右J1在日志最后约33.6 s达到0.3 rad偏移上限；源分支钳制，目标分支拒绝超限。
  不把本次日志当作目标行为通过，也不增大偏移上限或收尾容差掩盖问题。
- 实测统计、参数依据与分步核定任务见
  [导纳日志分析与后续安排](../moon_moveit_config/docs/admittance/jtac_admittance_log_review.md)。
- 源实机 goal_time 被启动脚本覆盖为 0（无限等待）；目标 deployment 要求有限的
  正等待时限，不能直接使用源 YAML 中的 7.5 s。
- 死区、零空间回位和钳制算法未迁入；数值迁移不代表两个控制器行为完全一致。
- `calibrated`、`driver_limits_verified` 保持 false；候选参数和驱动依据核定前正式入口仍拒绝启动。
- 关节反馈失效问题按用户要求移出当前待办/阻塞，不列入本次缺口；未修改其实现。
- 当前源码的实机 SDK/驱动构建与加载验证仍需在部署环境完成。

补齐配置后按固定腰部、单臂低速无接触、取消与停止退出、单臂轻接触的顺序验证。
每次改参数均停止并重新加载；改 FT 比例/零偏需要安全重启底座，不能仅重载控制器。
共享管理器的双臂同时运行、腰臂同步及在线参数切换仍不属于本次参数迁移。

### 7.2 软件层未覆盖

- 第 4 项“启动中途失败”的 E2E 没有可靠注入“JTAC 已加载后 FT 激活失败”的资源竞争；
  现有证据是部署门槛/类型冲突/重复启动 E2E + `rollback_targets` 单元测试。
- 第 18 项“双臂并行”没有共享同一 controller_manager 的双臂同时 Action E2E；
  现有证据是单进程两实例交错推进、日志双臂分流，以及左右臂各自独立 E2E。
- `rokae_inex_hardware` 的 2 个 ctest 因 SDK 缺失 Not Run。

### 7.3 设计限制

- 第一版只支持 `position` 命令接口；不导出串联 reference 接口。
- 第一版不支持加速度反馈；正加速度容差会被拒绝。
- 关节位置/速度反馈只检查有限性和可用性；该已知问题按用户要求忽略，未修复。
  FT 有独立的 `valid/age/sequence` 检查。
- 腰部/升降不进入 JTAC；第一阶段固定腰部，腰臂同步不在本次准入范围。
- Humble `FollowJointTrajectory` 不支持多自由度/effort 扩展字段；`effort` 非空拒绝。
- 停止减速度、超时、跟随余量、位置余量尚未在实机负载下整定；制动可行性是保守估计。
- 外部基座变换超时从本机接收时刻起算，不使用消息 header 时间戳；实机腰臂同步运动
  时，“变换有效”不等于“同步补偿完成”。
- 无显式故障恢复服务；Fault 后需要重新配置/激活，旧目标和导纳积分不会恢复。
- 旧串联 free/push 在线切换、参数延期应用、运行中平滑更新属于后续计划，第一版不承诺。
- `~/jtac_status` 使用 JSON 字符串，后续可以替换为正式诊断消息；当前字段只追加，
  消费端必须忽略未知字段，不能把缺失字段当零。

### 7.4 关键文件修改建议

| 场景 | 建议 |
|---|---|
| 调整测试参数新安装配置，停止/重载后验证新会话 | JTAC 本体改 `jtac_mode.yaml`，导纳/CoG 改 `ros2_controllers.yaml`；重 |
| 实机部署 | 改 `jtac_mode_deployment.yaml`，不要复制测试示例值 |
| 改导纳公式/运动学 | 改 `admittance_controller` 公共库；JTAC 只包装，不复制公式 |
| 改控制器参数默认值/分类 | 改 `moon_jtac_controller_parameters.yaml` 并同步测试 |
| 改启动资源归属 | 改 `jtac.launch.py` / `jtac_mode.py`，并跑 `test_launch_wiring`、启停 E2E |
| 改日志字段 | 先改诊断契约和 `feedback_snapshot.cpp`，再改 `joint_run_logger.py` 和契约测试 |
| 改测试硬件 | `test/jtac_sim_hardware.cpp`、`jtac_test_hardware_state.*`，同步管理器集成测试 |
| 改 MoveIt 执行 | 改 `jtac_moveit_controllers_<side>.yaml` 和 `jtac_test.launch.py`，跑 MoveIt E2E |

### 7.5 交接检查清单

- [ ] 能构建 `moon_jtac_controller` 与 `moon_moveit_config`。
- [ ] 能跑 `jtac_test.launch.py side:=left` 并完成一条轨迹。
- [ ] 能跑 `run_jtac_mode_integration.py` 和 `run_jtac_moveit_integration.py`。
- [ ] 能从日志目录重建一次目标的配置、周期、事件和停止原因。
- [ ] 知道固定配置只能停止/重载修改，不使用在线切换。
- [ ] 知道停止退出必须等待 `stop_confirmed=true`，`--unload-on-kill` 不是确认。
- [ ] 按参数迁移清单补齐剩余空值/零占位并完成核定，不覆盖已迁入的左右独立标定。
- [ ] 当前源码的实机插件及 SDK 在部署环境构建/加载通过。
- [ ] 知道改源配置后要重新安装，改硬件 Xacro 后要安全重启底座。
- [ ] 知道 `command_*` 是驱动限幅前命令，不是电机实际接收值。
- [ ] 知道当前假硬件测试通过不等于实机通过。

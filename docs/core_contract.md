# JTAC 核心接口与数据所有权契约

当前接入入口见 [PORTING.md](PORTING.md)，目录与构建目标见 [SOURCE_LAYOUT.md](SOURCE_LAYOUT.md)。本文保留逐步冻结/落地的设计记录；早期示意签名与路径由后续章节及实际公共头文件补充。

- 状态：**第 1 步冻结契约**，尚未迁移实现。
- 基线提交：`22fe82642adaa0074e0fc55c7b3dc86fc6ce1b0d`（`codex/jtac-core-decoupling`）。
- 适用范围：最终 `moon_jtac_controller` 包内的 `jtac_types`、`jtac_execution`、
  `jtac_admittance`、`jtac_core` 四个纯层，以及它们与 ROS 封装层之间的边界。
- 本步只定义接口、所有权、线程边界和容量；**不把 6100 行主实现一次性移入新类**，
  不修改生产代码，也不声称完整 JTAC 核心已经无 ROS 依赖。

接口名称、头文件路径和字段顺序可以在后续步骤微调；本文件固定的语义、所有权和时序
不能在没有单独行为提交的情况下改变。

---

## 1. 设计约束

1. 核心公共头文件不得出现 ROS 类型、ROS 生成头、`rclcpp`、`ros2_control`、
   `pluginlib`、`tf2`、消息类型、`GoalHandle` 或 `Node`。Eigen 和标准库允许使用。
2. ROS 封装层可以依赖核心；核心不得反向依赖 ROS。依赖图不允许出现环。
3. 所有执行决策归核心：接受/拒绝目标、取消、容差、停止、故障、恢复、结果终态。
   ROS 封装不得另建一套执行状态机，只做消息转换、硬件读写、句柄和发送。
4. 输入视图只在一次 `update()` 调用内借用；核心不得保存指向封装临时容器的指针。
   视图必须显式携带有效性；有限数值不能证明新鲜度或可用性。
5. 第一轮保持固定配置策略、算法公式、判断优先级、停止过程和现有命令接口能力。
   扩展硬件模式、修正既有缺陷、优化数值算法分别提交。
6. 导纳、停止、命令检查只保留一份实现。旧串联插件通过转换层调用同一纯实现。
7. 现有插件名、Action、服务、话题、参数名和诊断字段保持兼容；名称兼容由 ROS 层负责，
   核心只使用稳定 token 和数值。

---

## 2. 模块与依赖图

### 2.1 目标模块

```text
jtac_types        纯值类型、视图、枚举、错误/事件/结果、配置值对象
jtac_execution    执行状态机、停止生成、制动可行性、命令历史/检查
jtac_admittance   导纳数值核心、力处理、导纳运行封装
jtac_core         配置/激活、目标账本、控制周期、输出与结果决策
moon_jtac_controller (ROS)  插件、Action、参数、硬件接口、消息映射、旧插件兼容
```

### 2.2 依赖方向

```text
                    +----------------+
                    |   jtac_types   |
                    +----------------+
                       ^          ^
                       |          |
          +------------+          +-------------+
          |                                     |
+-------------------+                 +--------------------+
|  jtac_execution   | <-------------- |  jtac_admittance   |
+-------------------+                 +--------------------+
          ^                                     ^
          +-----------------+-------------------+
                            |
                     +--------------+
                     |  jtac_core   |
                     +--------------+
                            ^
                            |
              +-----------------------------+
              | moon_jtac_controller (ROS)  |
              +-----------------------------+
```

约束：

- `jtac_execution` 只依赖 `jtac_types` 和 Eigen。
- `jtac_admittance` 依赖 `jtac_types`；允许依赖 `jtac_execution` 的命令类型，
  但不得依赖 `jtac_core` 或 ROS。
- `jtac_core` 依赖前三个纯库；不依赖 ROS。
- ROS 封装依赖 `jtac_core` 和外部 ROS/ros2_control 包；核心头文件搜索路径中不得出现
  ROS 头。
- 旧兼容插件 `jtac_legacy_admittance_ros` 在 ROS 层，调用同一纯导纳/执行实现；
  不复制算法。

后续步骤会用编译依赖检查和头文件包含检查验证这张图，而不是只看目录名。

---

## 3. 公共类型

以下代码块是语义草图，不是最终头文件。字段可拆分、命名可调整；注释中的时序和有效性
要求是冻结语义。

### 3.1 借用视图与单位

```cpp
template <typename T>
struct BorrowedSpan
{
  const T * data = nullptr;
  std::size_t size = 0;
};

// 视图有效期：只在同一次核心调用内有效。调用返回后不得保存 data/size。
// valid=false 表示不可用；不得用 0 或上一次值替代。
struct ScalarView
{
  BorrowedSpan<const double> values;
  bool valid = false;
};
```

单位固定：位置 rad，速度 rad/s，加速度 rad/s²，时间 s，力 N，力矩 N·m，
角度差 rad。关节顺序始终是 `JtacConfiguration::joint_names` 的顺序。

### 3.2 `CycleClock`

```cpp
enum class ClockDomain : std::uint8_t
{
  RosTime = 0,
  SteadyTime = 1,
};

struct CycleClock
{
  double dt_seconds = 0.0;              // 本周期实际控制周期
  std::uint64_t cycle_index = 0;        // 激活后单调递增

  ClockDomain scheduled_domain = ClockDomain::RosTime;
  std::int64_t scheduled_now_ns = 0;     // 同一预约时钟域的当前时间
  std::int64_t scheduled_start_ns = 0;   // 0 表示下一个允许接管的周期
  bool scheduled_start_present = false;

  std::int64_t monotonic_receive_ns = 0; // 仅用于新鲜度，不参与调度/积分
};
```

不变量：

- `dt_seconds` 必须是有限正数；可选上下界由配置给出。非法周期不推进 tau、积分或等待时钟。
- `scheduled_now_ns` 与 `scheduled_start_ns` 必须属于 `scheduled_domain`；
  轨迹点的 `time_from_start` 相对 `scheduled_start_ns`。
- `scheduled_start_ns == 0` 表示在下一个允许接管的周期启动，不表示“1970 年”。
- 时钟回退时不能产生负的轨迹时间；优先保持/等待，不静默跳段。
- `monotonic_receive_ns` 只用于 FT/外部变换等新鲜度判断，不能用于轨迹推进、积分、
  停止超时或完成等待。
- `cycle_index` 在每次激活时重置；跨实例不共享。

### 3.3 `JtacConfiguration`

```cpp
enum class CommandInterfaceType : std::uint8_t
{
  Position = 0,
  // 第一版只实现 Position；其它类型在配置期明确拒绝。
};

enum class StateInterfaceType : std::uint8_t
{
  Position = 0,
  Velocity,
};

struct ConfigurationIdentity
{
  std::string name;
  std::string source;
  std::string source_digest;
  std::string session_id;
  std::string parameter_digest;
  std::string code_version;
  bool fixed_configuration = true;
};

struct AdmittanceConfiguration
{
  bool enabled = false;
  std::string ft_sensor;
  std::string raw_wrench_frame;
  std::string compensated_wrench_frame;
  std::string parameter_prefix;  // 外部兼容前缀，例如 "admittance_controller."
  double ft_freshness_max_age = 0.0;
  // 导纳增益、限值、力退出阈值等在步骤 5/6 固化；本步只冻结所有权的整体性。
};

struct StopConfiguration
{
  std::vector<double> deceleration;
  std::vector<double> velocity_tolerance;
  std::vector<double> position_tolerance;
  std::vector<double> following_error;
  std::vector<double> position_margin;
  std::vector<double> lower_bound;
  std::vector<double> upper_bound;
  double settle_duration = 0.0;
  double timeout = 0.0;
};

struct DiagnosticsConfiguration
{
  double feedback_rate_hz = 0.0;
  double diagnostic_rate_hz = 0.0;
  bool trace_enabled = true;
  // 记录目录、日志器输出等由 ROS 层持有，不进入核心配置。
};

struct ParameterVersions
{
  std::uint64_t motion = 0;
  std::uint64_t admittance = 0;
  std::uint64_t stop = 0;
};

struct JtacConfiguration
{
  std::vector<std::string> joint_names;
  std::vector<CommandInterfaceType> command_interfaces;
  std::vector<StateInterfaceType> state_interfaces;
  JointLimits motion_limits;
  ToleranceDefaults tolerance_defaults;
  std::vector<bool> continuous_joints;

  double control_period_min = 0.0;
  double control_period_max = 0.0;
  double goal_completion_timeout = 0.0;
  double start_position_tolerance = 0.0;
  double start_velocity_tolerance = 0.0;
  double start_lateness_tolerance = 0.0;

  AdmittanceConfiguration admittance;
  StopConfiguration stop;
  DiagnosticsConfiguration diagnostics;
  ParameterVersions versions;
  ConfigurationIdentity identity;
};
```

所有权与时序：

- **第 5 步落地实现**以 `moon_jtac_controller/types/jtac_configuration.hpp` 为准：
  `JtacConfigurationInput` 是宿主无关原始输入，`build_jtac_configuration()` 是唯一
  纯校验/派生入口；接口字段使用字符串数组，配置分为 joint_limits/timing/
  tolerance_defaults/stop/ft/admittance/kinematics/versions。上面的
  `ConfigurationIdentity` 与 `DiagnosticsConfiguration` 仍由 ROS 层持有，
  不进入纯控制配置。
- 核心在非实时配置路径一次性接收**完整**配置；校验失败返回结构化错误，旧配置保持有效。
- 配置成功后在当前目标执行期间只读；新配置只能在目标释放后整体切换。
- `identity.session_id` 每次 configure 重新生成；它是诊断身份，不参与控制比较。
- 三个版本号分别表示运动、导纳、停止参数；目标接收时固化，启动/执行时三项都必须匹配。
- 固定配置模式下，运动/停止参数修改一律拒绝；诊断参数可以立即更新但不改变运动语义。
- 关节数上限：固定快照容量为 16（见第 8 节）；配置超过上限时配置失败，而不是截断。

### 3.4 `TrajectoryRequest`

```cpp
struct TrajectoryTime
{
  std::int32_t sec = 0;           // 原始编码：诊断、错误定位、无效值往返
  std::uint32_t nanosec = 0;      // 原始编码：同上
  bool valid = true;              // false 表示原始编码非法，nanoseconds 无意义
  std::int64_t nanoseconds = 0;   // valid=true 时纯层唯一权威时间值
};

struct TrajectoryPoint
{
  TrajectoryTime time_from_start;     // 时长：相对目标启动时刻
  std::vector<double> positions;
  std::vector<double> velocities;
  std::vector<double> accelerations;
  std::vector<double> efforts;
  bool positions_provided = false;
  bool velocities_provided = false;
  bool accelerations_provided = false;
  bool effort_provided = false;
};

struct JointToleranceRequest
{
  std::string joint;
  double position = 0.0;    // 保留原始 0/-1/正数语义，由核心解释
  double velocity = 0.0;
  double acceleration = 0.0;
};

struct TrajectoryRequest
{
  std::vector<std::string> joint_names;
  std::vector<TrajectoryPoint> points;
  std::vector<JointToleranceRequest> path_tolerance;
  std::vector<JointToleranceRequest> goal_tolerance;
  TrajectoryTime goal_time_tolerance;   // 时长
  TrajectoryTime start_time;            // 绝对时间
  std::string frame_id;
  std::uint64_t request_sequence = 0;
};
```

时间值语义：

- `valid=true` 时，`nanoseconds` 是纯层**唯一权威时间值**。调度、校验、插补、
  容差和完成判断只读取它；不得重新由 `sec/nanosec` 推导，也不得混用两者。
- `sec/nanosec` 只用于三个用途：保留 ROS 原始编码、记录错误位置、在无效值
  反向转换时还原输入。它们不参与控制计算。
- `valid=false` 表示原始编码非法（`nanosec >= 1e9`、绝对时间为负、或 int64 溢出）。
  此时 `nanoseconds` 无意义，纯验证层必须拒绝该字段，并用原始 `sec/nanosec`
  定位错误；不得把无效时间当作 0 继续执行。
- `start_time` 是绝对时间，`valid=true` 时要求 `nanoseconds >= 0`；
  `time_from_start` 与 `goal_time_tolerance` 是时长，允许负纳秒值，是否合法由纯
  验证层按字段语义判断。ROS 原始编码使用“秒向负无穷取整、`nanosec` 保持
  `[0, 1e9)`”的规范形式，例如 `-0.5 s` 表示为 `sec=-1, nanosec=500000000`。
- `start_time` 的时钟域由 `CycleClock::scheduled_domain` 提供；当前 ROS 封装
  固定为 ROS time。纯层不自行读取系统时钟，非 ROS 调用方直接以该域内的纳秒值构造。
- 非 ROS 调用方不得分别填写 `sec/nanosec` 与 `nanoseconds`，必须通过第 4 步
  提供的构造入口建立时间值：
  - 由唯一权威纳秒值构造：`from_nanoseconds(ns, kind)`；绝对时间拒绝负值，
    时长允许负值，构造器负责生成一致的 `sec/nanosec` 并置 `valid=true`。
  - 由原始编码构造：`from_parts(sec, nanosec, kind)`；供 ROS 转换与错误注入，
    检查 `nanosec` 范围、绝对时间非负和 int64 溢出，失败时保留原始编码并置
    `valid=false`。
  - 具体函数名和返回类型在第四步第一个提交中确定；本契约固定上述语义。
- 纯值 → ROS 反向转换：`valid=true` 时**必须**由 `nanoseconds` 生成 ROS
  `sec/nanosec`，忽略纯值中保留的原始编码；`valid=false` 时原样写回原始编码，
  保证错误仍可定位。`valid=true` 但绝对时间 `nanoseconds < 0` 属于构造违约，
  转换必须拒绝而不是生成负 stamp。
- 边界值（0、`1e9-1`、负时长、int32 秒上限、int64 溢出）和构造/转换等价测试
  在第四步第一个提交中补齐；本步只冻结语义。

转换规则：

- ROS 封装把消息字段逐一转换；**不得丢弃** `effort`、加速度或无法识别的字段。
  是否支持由核心校验并给出原因，不能在转换时静默删除。
- 时间字段按上述规则转换；原始编码始终保留，`valid` 如实反映编码是否合法。
- 关节名原样传入；重排、首点过渡、末速度、三次/五次插补和段内极值检查仍在核心完成。
- 目标路径/目标容差保留原始数值，核心再按关节生成有效容差快照。

### 3.5 `PreparedGoal`

```cpp
struct GoalToken
{
  std::uint64_t goal_id = 0;             // 接收时唯一分配
  std::uint64_t execution_generation = 0; // 执行代次
  std::uint64_t request_sequence = 0;    // 请求序号，用于陈旧请求识别
  std::uint64_t trajectory_slot = 0;     // 不可变轨迹身份（实现可见）
  // slot 是账本实现字段，不属于 token 身份；不得只用可复用 slot 判定目标。
};

struct PreparedGoal
{
  GoalToken token;
  PreparedTrajectory trajectory;         // 发布后 RT 只读
  TrajectoryToleranceSnapshot tolerances;
  ParameterVersions parameter_versions;
  TrajectoryStartState start_state;
  std::int64_t start_time_ns = 0;
  ClockDomain start_domain = ClockDomain::RosTime;
};
```

- `PreparedGoal` 只在非实时准备路径构造；成功发布后不可变，直到目标槽位释放。
- 目标身份由 `goal_id + execution_generation` 判定；`request_sequence` 用于识别陈旧接收，
  `trajectory_slot` 用于识别不可变轨迹。槽位可复用，不能单独作为身份。
- 取消请求携带同一 token；旧目标的延迟取消不得命中新目标。
- 目标接收结果由核心返回，ROS 层只做映射；校验错误文本只在非实时路径产生：

```cpp
struct GoalAdmission
{
  bool accepted = false;
  GoalToken token;
  StopReason reason = StopReason::None;
  FaultDetail detail;
  TrajectoryValidationError validation_error;  // 仅非实时路径使用
};
```

### 3.6 `CycleInput`

```cpp
enum class VelocitySource : std::uint8_t
{
  Unavailable = 0,
  Hardware,
  Difference,
};

struct JointStateSample
{
  BorrowedSpan<const double> position;
  BorrowedSpan<const double> velocity;
  bool position_valid = false;
  bool velocity_valid = false;
  VelocitySource velocity_source = VelocitySource::Unavailable;
};

struct WrenchSample
{
  bool raw_valid = false;
  bool compensated_valid = false;
  std::array<double, 6> raw{};          // Fx,Fy,Fz,Tx,Ty,Tz，传感器系
  std::array<double, 6> compensated{};  // 补偿后，base 系控制输入
  double age_seconds = -1.0;
  std::uint64_t sequence = 0;
};

struct TransformSample
{
  bool required = false;
  bool valid = false;
};

struct CycleInput
{
  CycleClock clock;
  JointStateSample joints;
  WrenchSample wrench;
  TransformSample transform;
  ParameterVersions active_versions;
};
```

有效期与有效性：

- 所有 `BorrowedSpan` 只在本次 `update()` 内有效；核心不得保存指针、不得在返回后解引用。
- `position_valid=false` 或 `velocity_valid=false` 时，核心不得把该值当作零或上一次值；
  `velocity_source=Unavailable` 时不能建立静止起点或完成停止确认。
- FT 的 `raw_valid`/`compensated_valid`、`age_seconds`、`sequence` 必须来自适配器的
  有效性/新鲜度来源。**仅检查数值有限不能证明反馈仍在更新**；当前 ROS 适配器的这一
  既有缺口登记为 K01，本次不宣称已修复。
- 外部变换 `required=true && valid=false` 时，导纳准备必须失败，不能继续使用旧变换。
- `active_versions` 是本周期的当前版本；目标 token 中的版本与它不一致时必须停止/拒绝，
  不能混用新旧配置。

### 3.7 `JointCommandView`

```cpp
enum class CommandSource : std::uint8_t
{
  None = 0,
  Trajectory,
  Stopping,
  Hold,
  Fault,
};

struct JointCommandView
{
  BorrowedSpan<const double> position;
  BorrowedSpan<const double> velocity;
  BorrowedSpan<const double> acceleration;
  bool position_available = false;
  bool velocity_available = false;
  bool acceleration_available = false;
  CommandSource source = CommandSource::None;
};
```

- 这是核心交给本地命令出口的候选；不是“硬件已经运动完成”的证明。
- 第一版只认领位置命令接口；速度/加速度仍参与历史差分和检查，`available` 必须如实标记。
- `available=false` 表示字段未提供，消费方不得读取对应缓冲的残留值。位置不可用时
  不生成有效候选、不接受位置命令；速度/加速度不可用时最终命令检查按输入错误拒绝。
  字段可用性与“加速度值是否可信”（`reference_acceleration_available` /
  `command_acceleration_trustworthy`）是两个维度，后者只决定是否执行加速度限值检查。
- 命令视图的存储归核心所有，只在同步 `CommandSink::write()` 调用期间有效。
- `source` 只用于诊断和写后提交归属；不能改变状态机的决策。

### 3.8 `GoalResult`

```cpp
enum class GoalOutcome : std::uint8_t
{
  None = 0,
  Succeeded,
  Cancelled,
  Aborted,
};

struct GoalResult
{
  GoalToken token;
  GoalOutcome outcome = GoalOutcome::None;
  StopReason original_reason = StopReason::None;
  StopReason stop_failure_reason = StopReason::None;
  FaultDetail detail;
  FaultDetail stop_failure_detail;
  bool stop_unconfirmed = false;
  std::uint64_t result_sequence = 0;
};
```

- 结果内容由核心决定一次，之后只读；任务原因与停止失败原因分开保存。
- 核心只返回领域结果，不返回 ROS `error_code`。Action 标准码/项目码映射在 ROS 层，
  映射表属于第 10 步，不进入核心。
- 结果被非实时消费者领取后进入 `Delivering` 并返回领取凭据；发送成功必须用
  同一凭据确认释放；发送失败可用同一凭据回退为待发送。

### 3.9 `ControllerEvent` 与周期快照

```cpp
enum class ControllerEventKind : std::uint8_t
{
  Cycle = 0,
  CandidateRejected,
  ResultDecided,
  StopPhaseChanged,
  Fault,
  ParameterOutcome,
  ConfigurationChanged,
};

struct ControllerEvent
{
  std::uint64_t sequence = 0;
  std::uint64_t cycle_index = 0;
  ControllerEventKind kind = ControllerEventKind::Cycle;
  GoalToken token;
  std::int32_t reason = 0;
  std::int32_t status = 0;
  std::int32_t constraint = 0;
  std::int32_t joint = -1;
  std::int32_t component = -1;
  double value = 0.0;
  double limit = 0.0;
  double allowed_lower = 0.0;
  double allowed_upper = 0.0;
  std::uint8_t output_source = 0;
  std::uint8_t stop_phase = 0;
  std::uint8_t goal_phase = 0;
  std::uint8_t execution_state = 0;
};
```

- `ControllerEvent` 是定长 POD，实时侧只写枚举和数值，不构造字符串、不分配。
- 周期快照沿用现有 `GoalFeedbackSnapshot` 的语义：实际/期望/候选/最终命令、
  偏移、导纳候选与提交状态、FT、变换、参数版本、检查与停止原因。迁移时只改
  命名空间/头路径，不改变字段含义。
- 轨迹记录 `ExecutionTrace` 保留为周期诊断通道；事件队列和周期快照通道分开，
  事件不会被限频或后续周期覆盖。

### 3.10 现有类型的拆分点

以下现有类型不能整体搬入纯层，必须先拆分；本步只固定拆分后的语义：

| 现有位置 | 纯层保留 | ROS 层保留 |
|---|---|---|
| `goal_context.hpp` | `GoalContext`：纯 UUID/token、phase、tau、等待、版本、容差快照与结果 | Action GoalHandle 映射、Action 容差消息转换、结果消息生成 |
| `goal_management.hpp` | 接收仲裁、启动时间/起点/轨迹/容差准备、结构化拒绝原因 | Action 响应/结果码映射 |
| `goal_ledger.hpp` | token/槽位/待执行发布/取消匹配/RT 访问计数/结果领取与送达确认 | Action handle 表与终态发送调用 |
| `trajectory_validator.hpp` | 纯 `TrajectoryRequest` 校验/重排/插补 | ROS `Goal` 到 `TrajectoryRequest` 的转换 |
| `trajectory_tolerances.hpp` | `ToleranceDefaults`、`TrajectoryToleranceSnapshot`、纯检查 | ROS `JointTolerance` 解释与 Action 覆盖转换 |
| `command_history.hpp` | 纯命令点/视图、差分与检查 | `command_history_ros.hpp` 中的 `trajectory_msgs` 视图适配 |
| `kinematics_adapter.hpp` | `kinematics_contract.hpp` 的纯 `KinematicsModel` 接口 | `RosKdlKinematicsModel`/KDL/pluginlib/参数/节点适配 |
| `admittance_rule.hpp/.cpp` | `admittance_runtime.hpp/.cpp`：数值参数、滤波、变换检查、候选/提交、限值解析与命令叠加 | ROS 参数、消息、Node、pluginlib、TF 订阅与状态消息 |
| `feedback_snapshot.hpp` / `execution_trace.hpp` | 定长 POD 与环形队列 | JSON 格式化、ROS 发布 |
| `parameter_snapshot.hpp` | 版本、策略、纯分类 | 参数名/ROS 参数服务器监听 |
| `moon_jtac_controller.hpp/.cpp` 生命周期与输入 | `jtac_core.hpp/.cpp`：纯配置、生命周期状态检查、关节/FT 输入校验、速度来源、保持基准、接管快照、停止上下文与预分配状态 | 接口认领、Action/消息、参数监听、句柄、发布与文件 I/O |

拆分后的纯头文件不得包含 `control_msgs`、`trajectory_msgs`、`rclcpp` 或
`controller_interface`；对应转换函数在第 2、4、10 步建立。

**第 6 步落地实现**：`admittance_runtime.hpp/.cpp` 是唯一纯导纳运行模块，
持有参数、`WrenchProcessor`、正式/候选积分、工作区、候选有效标记、周期/
参数版本和诊断数值。`AdmittanceRule` 只保留 ROS 参数/消息适配和
`RosKdlKinematicsModel` 生命周期，内部全部委托 `AdmittanceRuntime`。
`AdmittanceInput`（JTAC）改为纯接口；`make_admittance_rule_input()` 的节点、
参数、插件与外部变换订阅移至 `admittance_input_ros.hpp/.cpp` ROS 工厂。
旧串联插件继续使用 `AdmittanceRule` 的原有调用形状，但不再直接读取公共
参数成员，统一通过 `parameters()` 快照访问。

**第 7 步落地实现**：`goal_management.hpp/.cpp` 提供纯接收仲裁
（`evaluate_goal_admission`）与纯准备入口（`prepare_goal`：启动时间、起点快照、
轨迹校验、逐目标容差）。`GoalLedger` 增加明确的 `publish_pending`、
`pending_request_matches`、`match_cancel` 和 `acknowledge_result`。
ROS `handle_goal/handle_accepted/handle_cancel` 只做消息转换、调用这些入口和
管理 `goal_handles_`；结果发送仍由 ROS 层执行，但领取/重排/确认通过账本完成。
`goal_handles_` 保持在 ROS 层，终态发送完成前持有强引用。

**第 8 步落地实现**：`jtac_core.hpp/.cpp` 成为纯核心壳，持有
`JtacConfiguration`、轨迹校验/采样、执行状态机、`GoalLedger`、注入的
`AdmittanceInput`、停止上下文、三个参数版本以及全部预分配数值/反馈快照缓冲。
`configure/activate/deactivate/cleanup/error` 由核心检查生命周期状态；失败不
进入 `Configured/Active`，重新配置从明确的未配置状态开始。
`read_joint_feedback`、`read_ft_freshness` 只由 ROS 封装取值并标记来源；
`ingest_joint_feedback`、`ingest_ft_freshness` 在核心校验尺寸/有限性/新鲜度，
并推进差分速度、实际速度来源与接管快照。FT 入口除宿主的 `values_finite`
标志外，核心还对 `valid/age/sequence` 实际值再做有限性检查，然后沿用原有
valid/age/sequence 判断顺序与阈值；宿主标志不能替代数值检查。
关节状态接口当前没有硬件序列或接收时间证据，输入标记
`FreshnessEvidence::Unknown` 且不构造序列号；FT 的
valid/age/sequence 接口存在时才标记 `Hardware`。`make_start_state`、
`start_snapshot_matches`、`establish_hold_baseline`、`check_force_exit`、
`apply_stop_parameters` 等纯决策也已迁入核心。
主执行流水线（采样/检查/停止/命令出口）仍由 ROS `update()` 驱动，但只读写
核心拥有的状态，不再保留第二份积分、滤波、目标或停止状态；完整迁移留待第 9 步。

**第 8 步补充：未送达结果的生命周期**：`deactivate()` 只复位运动期状态，
保留 `GoalLedger` 中 `ResultReady/Delivering` 的目标、按槽位锁存的 final 反馈、
handle 与配置；结果仍由非实时发送通道继续投递，运动输出权不因结果未送达而保留。
`cleanup()/error()` 在有未送达结果时先停运动并返回 `ResultsPending`，不清空账本、
final 反馈或配置；结果确认后再调用一次才完成资源清理。存在未送达结果时拒绝
`configure()/activate()`，避免新配置覆盖旧结果所需数据。`handle_accepted` 晚到时
按 Goal UUID 在账本中找到停用/清理前已记录的终态，绑定 handle 后交给同一发送
通道，不把非 Active 槽位当作过期预留。`GoalLedger::reset()` 在清空前等待所有
槽位的实时访问计数归零，不以强制清零代替等待。

**第 8 步补充（二）：结果领取凭据**：`take_ready()` 返回
`ResultReceipt{slot, goal_id, execution_generation, delivery_sequence}`；
`requeue()/acknowledge_result()` 必须携带同一凭据并全部匹配，槽位号不再单独
代表目标。每次领取（含同一目标重试）都分配新的、只增不减的
`delivery_sequence`，`reset()` 也不回退，因此槽位复用或生命周期复位不会让旧
凭据命中新目标/新尝试。无条件回收收敛为私有方法；`cancel_reservation()` 只
用于撤销结果未决定、且目标 ID/代次匹配的预留，结果槽位只能经送达确认回收。
发送循环为每次尝试保存凭据，结果准备或发送失败/异常时用同一凭据重排，
成功用它确认；只有确认成功才释放 handle 与 final 快照。

**第 8 步补充（三）：最终配置的统一校验**：新增
`validate_jtac_configuration(JtacConfiguration, ConfigurationError)`。
参数构建器在提交前调用，`JtacCore::configure()` 对直接构造的配置也调用，
结构体注释不再承担合法性保证。校验范围包含关节结构/容量
（`kMaxJtacJoints=16`，固定容量快照共用同一常量）、数组长度与有限性、
位置上下界成对且有序、时间/周期取值、轨迹与接管容差、FT 年龄与力阈值、
停止配置一致性，以及导纳数值/运动学。`JtacConfiguration` 保存
`AdmittanceConfigurationSource`：`Inline` 校验完整导纳字段，`Injected` 只
校验 JTAC 顶层配置，由核心检查注入对象存在且 `configure()` 成功。
配置失败统一清理为明确的未配置状态（配置、关节名、导纳使能/版本、全部缓冲），
不保留“旧名称、空缓冲”。`ingest_joint_feedback()` 在未配置或缓冲尺寸不符时
拒绝写入；`ingest_ft_freshness()` 在未配置时返回无效输入。接管快照写入与
读取在关节数超过容量时拒绝/发布显式无效快照，不做静默截断。

---

## 4. `CommandSink`

```cpp
enum class CommandWriteResult : std::uint8_t
{
  Accepted = 0,          // 全部本地接口写入成功
  RejectedBeforeWrite,   // 尺寸/有限性/不支持分量检查失败，未写接口
  FailedPartial,         // 部分接口已写，部分未写
  FailedUnknown,         // 无可用状态/异常/返回值不可解释
};

class CommandSink
{
public:
  virtual ~CommandSink() = default;
  virtual CommandWriteResult write(const JointCommandView & command) = 0;
};
```

语义：

1. 在核心原写入位置**同步**调用，位于 `update()` 内；不是异步队列。
2. `Accepted` 只表示本地命令出口接受，**不表示真实硬件已经运动完成**。物理停止、
   到位和驱动响应仍由反馈/停止确认判断。
3. `RejectedBeforeWrite`：核心不得提交轨迹 tau、导纳积分或正式命令历史。
4. `FailedPartial`：核心视为失败；不得提交任何候选状态。下一周期/同周期必须允许
   停止、保持或故障出口再次写入；硬件可能已部分改变，不能假设回到旧命令。
5. `FailedUnknown`：核心视为失败；不得提交，必须走与失败相同的停止/故障路径。
6. 同一周期可以调用多次：正常候选失败 → 停止/保持/故障出口。实现不能把“每周期最多
   一次写入”写进 sink 契约，也不能缓存或重排调用。
7. 核心只有在 `Accepted` 之后才提交：
   - 轨迹周期进度 `tau`/段索引；
   - 导纳候选积分；
   - 正式命令历史/最后命令快照；
   - 停止阶段的已写命令。
8. 每次调用都产生一条写入尝试记录（来源、内容、结果）。测试记录器最多保存 4 次；
   生产路径不排队、不缓存。
9. RT 约束：`write()` 不得分配、阻塞等待、取锁、写文件、调用 ROS 日志或发布；
   不得抛异常。封装层若无法保证，必须使用预分配适配器。
10. 失败后同周期停止写入成功，结果仍按 B06 的既有规则处理；停止写入也失败时进入
    既有故障路径，不能把“候选失败但停止成功”写成正常完成。

---

## 5. 纯运动学接口

```cpp
using Pose = Eigen::Isometry3d;
using CartesianDelta = Eigen::Matrix<double, 6, 1>;

enum class KinematicsFrame : std::uint8_t
{
  Tip = 0,        // 工具/末端
  Control,        // 导纳控制 frame
  Centroid,       // 质心/重力补偿 frame
  FtSensor,       // 力传感器 frame
};

class Kinematics
{
public:
  virtual ~Kinematics() = default;

  virtual bool ready() const = 0;

  /// 当前/参考关节位置的正运动学；输出 base_from_frame。
  virtual bool current_fk(
    KinematicsFrame frame, const double * q, std::size_t n, Pose & out) const = 0;
  virtual bool reference_fk(
    KinematicsFrame frame, const double * q, std::size_t n, Pose & out) const = 0;

  /// 控制/质心 frame 变换；输出 base_from_frame。
  virtual bool frame_transform(
    KinematicsFrame frame, const double * q, std::size_t n, Pose & out) const = 0;

  /// 雅可比双向映射；失败时不写入部分输出。
  virtual bool joint_to_cartesian(
    const double * q, std::size_t n, const double * dq, std::size_t ndq,
    CartesianDelta & dx) const = 0;
  virtual bool cartesian_to_joint(
    const double * q, std::size_t n, const CartesianDelta & dx,
    double * dq, std::size_t ndq) const = 0;
};
```

语义：

- 模型加载、插件实例化、frame 校验和缓冲分配在**非实时**初始化路径完成；
  RT 只调用已就绪的纯接口。
- `ready()==false` 时所有计算返回 false；不能返回上一次结果或单位变换冒充成功。
- 尺寸、非有限输入、frame 不存在和插件失败都返回 false；调用方映射为
  `KinematicsFailure`/`KinematicsInvalidOutput`，不进行部分提交。
- `reference_fk` 与 `current_fk` 使用同一模型和 frame 定义；参考/当前不得混用坐标系。
- 接口不得读取 ROS 参数、节点、TF 或插件加载器；external world/base 变换由封装层
  作为输入快照提供（见 `TransformSample`），核心不知道 TF 的实现细节。
- 所有方法在 RT 调用期间不得分配、阻塞、取锁或抛异常。

**第 5 步落地契约**：具体头文件为
`admittance_controller/kinematics_contract.hpp`。`KinematicsFrameId` 固定为
Ft/Tip/Control/Cog/WorldBase；`KinematicsModel` 继承现有
`DifferentialKinematics`，用 `calculate_frame(frame, q, Isometry3d&)` 查询正运动学，
并通过 `frames()`/`identity()` 提供配置期绑定的 frame 与模型身份；
`compute_kinematics_transforms()` 在同一 q 上生成并校验六组变换。
`RosKdlKinematicsModel` 在配置期包装现有 KDL 插件，运行期按枚举访问、不再查参数。
上面的指针/长度草案由该头文件取代。

---

## 6. 数据所有权

| 数据 | 持有方 | 写入方/时机 | 读取方/限制 |
|---|---|---|---|
| 有效配置、三类版本、配置身份 | 核心 | 非实时 configure；完整校验后原子切换 | RT 只读；目标接收时固化版本 |
| 不可变轨迹、目标容差、PreparedGoal | 核心目标管理器 | 非实时准备；发布后不可变 | RT 只读；槽位释放前不得修改/回收 |
| 执行状态机、导纳积分、停止状态、命令历史 | 核心，每实例独立 | 单个 RT 写者 | 非实时只读快照；不直接读 RT 数组 |
| 目标 token、目标阶段、终态内容 | 核心账本 | 接收/RT 决定；决定后只读 | ROS 层只按 token 领取/确认，不修改 |
| Action GoalHandle、UUID 映射、发送状态 | ROS 封装 | 非实时回调/发送线程 | 核心只接收 `GoalToken`，不持有 handle |
| 硬件接口句柄、状态/命令接口、订阅、参数监听器 | ROS 封装 | 配置期绑定；RT 读取/写入适配 | 核心只通过 `CycleInput`/`CommandSink` 使用 |
| 运动学模型/插件、frame 名称 | ROS 封装 | 非实时初始化 | 核心通过纯 `Kinematics` 调用 |
| 周期快照、事件、轨迹记录 | 核心 RT 写；封装非实时读 | 定长缓冲/队列 | 慢消费者不得读撕裂状态；丢弃计数可见 |
| 参数更新请求与结果 | ROS 封装接收；核心策略判定 | 非实时 | RT 只读已应用版本；不读参数服务器 |
| 配置记录/Session/日志文件 | ROS 封装/非实时支撑 | 非实时 | 核心只提供数值身份，不写文件 |

核心不得持有 `GoalHandle`、节点、订阅、硬件接口句柄或插件加载器。封装层不得直接
修改核心的 tau、积分、停止状态或目标终态。

---

## 7. 线程边界

### 7.1 配置/激活/清理

- 调用方：ROS 生命周期线程。
- 并发：与 `update()` 互斥；清理前必须确保 RT 周期已停止。
- 允许分配、校验、加载运动学/导纳模型、建立缓冲和版本。
- 失败时保持旧配置或返回未激活状态，不留下半配置实例。
- 激活时建立保持点、命令历史基准、积分基准和周期计数；清理时清空账本/快照，
  等待 RT 访问计数归零后释放。

### 7.2 目标预处理/投递

- 调用方：Action 回调/执行器线程（非实时）。
- 并发：可与 RT `update()` 同时运行；不得直接写 RT 执行数组。
- 允许分配、解析、校验、构造 `PreparedGoal`、预留账本槽位。
- 通过单生产者/单消费者定长通道把 `GoalToken`/取消 token 交给 RT；
  RT 读取后按 token 和请求序号匹配。
- 一个实例同时最多一个**持有运动输出权**的活动目标；结果待发送的旧目标只占结果槽位，
  不阻止下一个目标进入，但其终态内容不得被覆盖。并发目标在非实时侧直接拒绝，
  不能覆盖已预留槽位。

### 7.3 RT `update()`

- 调用方：单个实时控制线程。
- 并发：同一实例只有一个 RT 写者；与非实时目标接收通过原子状态和无锁通道交接。
- 输入：`CycleInput` 的借用视图；输出：`CommandSink` 同步写入 + 周期快照/事件。
- 禁止：堆分配、字符串格式化、ROS 发布/日志、文件 I/O、阻塞等待、互斥锁、
  异常逃逸。所有缓冲在配置/激活时预分配。
- 只读不可变配置/轨迹/容差；写本实例的执行、积分、停止、历史和快照。
- 每周期最多访问两个账本槽位（当前目标 + 待接管目标），进入前登记 RT 访问计数。

### 7.4 结果领取/确认

- 调用方：非实时发送线程/定时器；与目标回调共享非实时串行化锁。
- 流程：领取已决定结果（返回 `ResultReceipt`）→ `Delivering` → ROS 发送 →
  成功后用同一凭据确认释放；发送失败用同一凭据回退待发送，不得静默丢弃终态。
- 槽位号只是存储位置；确认/重排必须匹配槽位、目标 ID、执行代次和本次领取序号。
  领取序号只增不减，生命周期复位也不回退。
- 释放前等待 RT 访问计数归零；不得在 RT 仍持有上下文指针时清空/复用槽位。
- 结果决定只发生一次；重复领取/发送不得产生第二个终态。旧凭据不得回收槽位
  复用后的新目标，也不得影响同一目标的新领取尝试。

---

## 8. 容量、满时行为与生命周期

| 通道/缓冲 | 容量 | 满时行为 | 说明 |
|---|---:|---|---|
| 目标账本槽位 | 8 | 无空闲槽位时拒绝新目标 | 结果待发送目标仍占槽位但不持有运动输出权；旧结果不覆盖 |
| 待接管目标通道 | 1 | 拒绝并发的第二个目标 | 不是覆盖队列；预留槽位参与仲裁 |
| 待处理取消通道 | 1 | 最新取消覆盖旧取消，但必须按 token 匹配 | 旧目标延迟取消不得命中新目标 |
| 就绪结果/槽位 | 每槽位 1 | 新结果不能覆盖未发送终态 | 结果决定一次；发送后释放 |
| 周期快照（三缓冲） | 3 个槽位 | 保留最新完整帧；慢消费者读到最后完整副本 | 生产者绝不写消费者独占槽位 |
| 轨迹记录环形队列 | 512 | 丢新记录并递增丢弃计数 | 永不阻塞；丢弃数进入诊断 |
| 事件环形队列 | 16 | 丢新事件并递增丢弃计数 | 终态/拒绝事件不得被限频吞掉 |
| 单周期写入尝试 | 4 | 记录器固定容量；生产路径同步调用、不排队 | 调用次数由原状态机路径决定；超出记录容量只影响测试记录 |
| 关节快照数组 | 16 | 配置超过 16 个关节时配置失败 | 动态命令/历史向量按关节数预分配 |
| 参数更新组 | 1 组 | 固定配置拒绝；非固定配置延后/整组应用 | 不拆成部分生效 |

销毁条件：

- 核心只在其 `update()` 已停止、生命周期清理已执行、非实时发送线程已停止后销毁。
- 账本槽位释放要求 `rt_access_count == 0`；未发送终态必须在停止前明确中止或记录。
- 封装层不得在核心销毁后继续回调 `CommandSink`/`Kinematics`；核心不得在封装层
  销毁后保存其指针。

---

## 9. 调用序列

### 9.1 配置与激活

```text
wrapper: 读取 ROS 参数/模型 → 构造完整 JtacConfiguration
core:    validate_configuration() → 失败返回结构化错误，旧配置不变
core:    allocate(joint_count, buffers) → 成功
wrapper: 绑定硬件接口/运动学/命令出口
core:    activate(initial joint state) → 建立保持/历史/积分基准
```

### 9.2 目标接收

```text
wrapper: ROS Goal → TrajectoryRequest（字段不丢失）
core:    preprocess_goal(request) → 校验/重排/插补/容差/版本快照
         → GoalAdmission{accepted, token, reason/detail}
core:    reserve slot + publish pending token（非实时）
wrapper: ACCEPT_AND_EXECUTE / REJECT（仅映射结果）
```

### 9.3 RT 周期

```text
wrapper: 读取 q/v/FT/transform → CycleInput（带 valid/时钟域）
core:    validate dt/clock/versions
core:    consume pending goal/cancel（按 token）
core:    sample trajectory / endpoint wait
core:    prepare candidate（导纳或直接参考）
core:    final checks → CommandSink::write()
core:    Accepted 后才 commit tau/积分/历史
core:    失败 → 同周期 stop/hold/fault 出口，可再次 write()
core:    publish cycle snapshot/events（定长）
```

### 9.4 取消与结果

```text
wrapper: cancel handle → token/cancel request
core:    非实时校验身份/阶段 → 发布 cancel token
RT:      消费 token → 多周期停止 → 反馈确认 → 决定 GoalResult
wrapper: take_ready → receipt → ROS result → acknowledge(receipt) → core release（等待 RT 退出）
```

---

## 10. 必须保持的既有语义

本契约不改变 B01–B14 的现行行为；只把归属和调用边界写清。

| 基线 | 契约落点 |
|---|---|
| B01 轨迹校验/重排/首点/末速度/插补/段内极值 | `TrajectoryRequest` 保留原始字段；核心 `preprocess_goal` 复用现有验证/插补 |
| B02 首次 tau=0、不超过终点、写后提交 | `CommandSink::Accepted` 后才 `commit_trajectory_time` |
| B03 导纳公式/方向/积分/候选接受 | `AdmittanceRuntime` 单份实现；候选与正式状态分开 |
| B04 力滤波独立提交、候选不提交 | `WrenchProcessor` 与积分状态分别持有；最终拒绝只 `discard_candidate` |
| B05 命令差分/连续关节展开/优先级 | 命令历史只记录 `Accepted` 的命令；核心执行检查 |
| B06 同周期停止回退、停止写失败 | `CommandSink` 每周期可多次调用；结果按原故障路径 |
| B07 取消/保护退出/完成的多周期停止 | 核心状态机/停止流程；任务原因与停止失败分开 |
| B08 dt、预约启动、单调新鲜度独立 | `CycleClock` 三组时间；禁止互相替代 |
| B09 目标 ID/代次/槽位/延迟取消/回收 | `GoalToken` + 账本 RT 访问计数；slot 不作身份 |
| B10 三类版本一致、固定配置拒绝 | `ParameterVersions` + `JtacConfiguration`；目标固化版本 |
| B11 RT 无分配/格式化/ROS/阻塞/文件 I/O | 第 7.3 节禁止项；定长缓冲/事件 |
| B12 双臂/多实例隔离 | 核心状态全部 per-instance；无共享可变全局 |
| B13 插件/Action/服务/话题/参数/诊断兼容 | ROS 层保留名称和映射；核心不感知消息名 |
| B14 源码/传递依赖/独立构建无 ROS | 目标；本步只冻结接口，尚未验证 |

---

## 11. 第 1 步验收

- [x] 新增本契约，列出类型、所有权、线程边界和依赖图。
- [x] 定义 `JtacConfiguration`、`TrajectoryRequest`、`PreparedGoal`、`CycleInput`、
  `CycleClock`、`JointCommandView`、`GoalToken`、`GoalResult`、`ControllerEvent`。
- [x] `GoalToken` 以 `goal_id + execution_generation` 判身份；slot 仅作实现字段。
- [x] `CycleClock` 分开 `dt_seconds`、同一时钟域的预约当前/启动时间、单调接收时间。
- [x] `CommandSink` 区分本地接受、写入前拒绝、部分写入和未知状态；允许同周期多次调用。
- [x] 纯运动学接口提供当前/参考 FK、控制/质心 frame 变换和雅可比双向映射；
  模型初始化在非实时侧。
- [x] 写明配置/激活/清理、目标预处理/投递、RT update、结果领取/确认的线程边界。
- [x] 核心公共接口不出现 ROS 类型/Node/GoalHandle/硬件句柄；输入视图有有效期。
- [x] 执行决策归核心；封装不另建状态机。
- [x] 内存上限、队列容量、满时行为、结果确认和销毁条件已定义。

**完成产物：** 本契约和依赖图。生产实现未搬迁；下一步只建立纯类型和 ROS 转换层，
不直接移动 6100 行主实现。

---

## 12. 延后事项与已知边界

- **K01**：当前 ROS 适配器只检查位置数值有限，不能证明硬件反馈仍在更新。本契约要求
  `CycleInput` 携带有效性/新鲜度；适配器实现属于第 5/10 步及独立缺陷修复，不能把
  本契约的文字当作缺陷已关闭。
- 导纳/停止配置的完整字段和数值来源在第 5、6 步固化；本步只固定“整组配置、三类版本、
  目标固化”的所有权。
- Action 标准码/项目码映射表在第 10 步固定；核心只返回领域 `GoalOutcome`/原因。
- 具体头文件路径、类型名和字段顺序可在第 2 步微调；若调整改变了本文件的所有权或
  时序，必须作为单独设计变更记录，不能静默改语义。
- 实机、MoveIt、配置包和真实 SDK 仍不在本仓库执行范围；完整核心无 ROS 的最终结论
  需要第 11、14 步的干净构建和安装消费者证据。

---

## 13. 第 9.2 步周期接口与数据所有权

本节固定第 9 步拆分使用的纯周期边界，不改变现有控制行为。纯类型定义在
`moon_jtac_controller/types/cycle_interface.hpp`，不包含 ROS 头。

| 数据 | 所有者及有效期 |
|---|---|
| 关节反馈、FT 元数据、原始力 | 宿主读取；核心在本周期内借用或复制到预分配缓冲 |
| 待执行目标、取消请求 | 宿主交接设施持有；核心消费纯请求快照 |
| 参数版本 | 非实时更新；核心按固定边界读取 |
| 候选、命令历史、停止状态 | 核心持有 |
| 最终反馈、诊断事件 | 核心生成；ROS 非实时侧发送 |
| GoalHandle、ROS 接口句柄 | ROS 封装持有 |

### 13.1 输入读取时点

- 关节反馈在周期入口读取一次，以 `JointFeedbackView` 借用；核心若要跨周期
  保留，必须复制到配置期预分配的缓冲，不能保存 `BorrowedSpan` 或指针。
- FT 有效性元数据、六维力和外部变换保留**按需读取**：只在原分支完成 FT
  有效性检查后读取，不为了组装大输入包而提前读取；检查优先级和 fresh 的
  含义保持不变。
- 核心只能通过纯 `CycleInputSource` 读取输入，不能访问 ROS 传感器、TF 或
  `controller_interface` 对象。适配器在调用点填充视图，视图只在本次读取/
  本周期内有效。
- 当前 `PendingGoal`/`PendingCancel` 已迁入纯头文件；ROS 层继续持有
  `RealtimeBuffer` 作为交接设施，请求身份、代次和序号去重语义不变。

### 13.2 纯返回状态

`CycleStatus` 区分 `Ok`、`NotConfigured`、`InvalidPeriod`、
`FeedbackUnavailable`、`InternalStateMismatch`、`InvalidBuffers` 和
`CommandWriteFailed`。ROS 控制器通过 `return_type_for()` 唯一映射为
`controller_interface::return_type::OK/ERROR`；非 `Ok` 不改变现有错误返回。

### 13.3 输出与容器约束

`CycleOutput` 复用现有 `JointCommandView` 和 `FaultDetail`：命令缓冲区由核心
持有，视图只在同步写入调用期间有效；ROS 命令出口不得保存视图。纯周期类型
均为可平凡复制（trivially copyable）的定长/POD 数据，周期内不创建字符串、
不调整容器大小。

### 13.4 同步命令出口

`command_sink.hpp` 定义纯 `CommandSink`：

- `WriteOutcome` 区分 `Accepted`、`Rejected`、`Partial`、`Unknown`。
  `Accepted` 只表示本地命令接口完整接受，不表示机器人已经执行完成；
  `Partial`/`Unknown` 必须按失败处理，不能提交轨迹、停止或导纳状态。
- `WriteResult` 携带结果类别、拒绝原因和关节/分量/误差/阈值；`write()`
  同步返回、不抛异常，同一周期可多次调用。
- 出口只在调用期间借用 `JointCommandView`，不得保存指针；只负责本地接口
  写入，不推进轨迹、不提交停止阶段、不修改导纳积分。
- ROS 实现 `RosCommandSink` 完成关节顺序映射和接口写入，沿用原
  `write_joint_positions` 的尺寸/非有限整体校验；测试可用预分配脚本出口
  按调用次序返回拒绝/接受，并记录每次实际调用。

### 13.5 最终命令检查与成功写入后的历史

- `JtacCore::prepare_checked_command()` 用核心候选缓冲依次计算候选历史、
  正常跟踪制动可行性和最终命令检查；只检查、不写命令。拒绝时返回
  `FaultDetail`，命令出口不得被调用。
- `JtacCore::commit_written_command()` 只在出口接受后调用一次，统一提交
  正式命令历史、`last_commanded_` 和 `last_written_positions_`；出口拒绝或
  提交失败时不部分提交。
- 候选位置/速度/加速度数值进入核心缓冲；ROS 的 `output_command_` 和
  `last_commanded_` 消息只作为出口/消息组装镜像，不再是控制历史的唯一来源。
- `last_commanded_` 与 `command_history_` 继续分开保存：提交时位置含义一致，
  但 history 的 velocity/acceleration 是位置差分，`last_commanded_` 保存
  实际写入的原始命令值，不能直接合并。
- 命令序号和诊断摘要仍在成功提交后更新，时点与旧流程一致。

### 13.6 纯数值反馈快照与 final 锁存

- `JtacCore::fill_feedback_snapshot()` 在核心栈上用预分配缓冲采集逐关节参考/
  实际/误差/命令/候选、目标身份、提交标记、检查/停止原因、参数版本、FT/变换
  状态和逐目标容差；不构造字符串、不发布、不分配。
- `JtacCore::publish_feedback_snapshot()` 把完整快照写入周期三缓冲和事件队列；
  `final` 同时按槽位 `latch_final_feedback()`，即使后续周期覆盖采样缓冲也不会
  丢失。
- 候选数值由核心 `admittance_candidate_` 纯缓冲提供，ROS `candidate_point_`
  只作为观察/消息镜像。
- ROS 层继续负责配置身份字符串、frame 名称的定长复制、JSON/日志格式化、
  Action feedback 与话题发布/限频；这些格式化和发布逻辑不进入核心。
- 候选拒绝事件仍在停止候选推进之前立即入队，保证事件中的候选值与最后成功
  写入命令不被后续停止周期覆盖。

### 13.7 轨迹采样、保护与完成判断

- `JtacCore::sample_reference()` 调用唯一一份 `TrajectorySampler`，写入核心参考
  缓冲并维护加速度来源与有效性；首次采样 tau=0、段边界、末点和非有限输出
  的语义不变。
- `check_path_tolerance()`、`check_following_protection()`、
  `standard_goal_satisfied()`、`completion_conditions_satisfied()` 已迁入核心：
  - 路径容差比较实际反馈与名义参考；
  - 跟随保护比较实际反馈与最后一次已写命令；
  - 目标容差比较实际反馈与名义终点；
  - 项目收尾条件比较最后已写命令与名义终点，并单独检查实际速度。
- 速度来源不可用时，速度检查返回 `NotReady`/`ToleranceUnavailable`，不得用
  零速度冒充有效测量。
- 多项条件同时失败时的原因优先级仍由原 `update()` 代码块顺序决定；核心
  只返回各自的结构化结果。

### 13.8 正常与末端候选准备

- `JtacCore::prepare_normal_candidate()` 在核心完成尺寸检查、按需 FT 校验、
  纯导纳候选、力退出检查与故障/力诊断；导纳关闭时候选等于名义参考。
- `JtacCore::prepare_endpoint_candidate()` 把 tau 固定在终点，参考速度/加速度
  显式置零并标记 `HoldConstant`，不调用采样器外推；仍可生成导纳候选。
- FT 元数据/力只在原检查位置通过纯 `CycleInputSource` 读取；ROS 适配器只读
  state 接口，核心不访问传感器/TF；变换仍由 AdmittanceInput 实现读取。
- 到达末点仍只进入末端等待；成功必须等停止曲线完成和反馈确认，不由候选
  准备产生。
- 候选数值保存在核心缓冲；ROS `candidate_point_` 只作为观察/消息镜像。

### 13.9 停止能力与停止启动

- `JtacCore::stop_capability_available()` 是唯一可行性判断：停止参数数组、
  最后一次成功写入的命令历史（位置与差分速度有效）和已配置的
  `StopGenerator` 必须同时可用；失败只填 `StopNotAvailable`/`NotReady`，
  不改状态机与运行状态。
- `JtacCore::start_controlled_stop()` 只允许从 Running 启动新停止。可行时
  状态机进入 Stopping/Requested，重启 `StopRuntime` 并记录本次 `StopOutcome`
  与任务原因；不可行时状态机进入 Fault，故障语义保持原样。
- 停止原因只由首次请求决定：已在 Stopping 时的后续取消/超限请求不能重新
  `start_controlled_stop()`，因此不能覆盖首次 `outcome`/`task_reason`/`stop_id`。
- `JtacCore::start_stop_profile()` 从命令历史建立 `StopGenerator` 计划并写
  初始 `StopState`；初始速度为零时停止曲线视为已在起点完成，终点就是最后
  一条已写命令。该入口不推进正式停止状态、不生成命令。
- 停止参数在目标活动期间由 ROS 参数边界延迟应用；目标捕获的
  `stop_parameter_version` 与执行期版本一致，停止数组来自同一快照。

### 13.10 停止候选生成

- `JtacCore::prepare_stop_candidate()` 在 `StopRuntime` 激活且 `stop_*` 缓冲
  尺寸正确时，用最后成功写入的命令历史、停止参数和减速度调用唯一一份
  `StopGenerator::step()`。
- 首次生成（阶段 `Requested`）先调用 `start_stop_profile()` 建立计划；后续
  生成只读正式 `StopState`。候选写入核心 `stop_positions_`/`stop_velocities_`/
  `stop_accelerations_`/`stop_target_position_` 与候选状态字段。
- 生成不写命令、不提交正式 `stop_state_`；连续生成而 `commit_stop_candidate()`
  未调用时正式停止状态不推进。
- 失败映射唯一保留在核心：缓冲不可用 → `StopNotAvailable`/`NotReady`；
  目标越界 → `BrakeInfeasible`/`ConstraintViolation`；非法周期 → 
  `NumericalFailure`/`InputError`。`update()` 仍按原路径进入故障结案。

### 13.11 停止提交与反馈确认

- `JtacCore::commit_stop_candidate()` 只在候选已生成时提交；写入成功之前
  不得调用。提交把候选 `StopState` 写为正式状态；候选曲线完成时锁存
  `command_complete`、`endpoint_valid` 和停止终点（取 `last_written_positions_`），
  并清零反馈确认窗口。没有候选时返回 false，不部分提交。
- `confirm_stop_feedback()` 要求命令侧完成且终点有效；用实际速度、终点位置
  误差和停止跟随误差逐关节比较，连续满足 `stop_settle_duration` 才置
  `confirmed`。任一越界都清零窗口并记录 `settle_reset_count`；速度来源
  不可用或反馈非有限时返回 `InvalidInput`/`InputError`，不能用零速度替代。
- 四个阶段彼此独立：候选生成（`stop_candidate_ready_`）、命令接受
  （正式 `StopState` 推进）、曲线结束（`command_complete`/终点锁存）、
  反馈确认（`confirmed`）。
- 超时累计与“停止未确认”结案仍留在 `update()`，核心确认本身从不宣称超时
  成功或正常取消完成。

### 13.12 目标结案与 Hold/Fault 转换

- `JtacCore::finish_goal()` 把当前槽位从 Active 提交为 ResultReady，立即
  释放运动输出权并清空当前槽位；结果继续占用原槽位直到非实时侧按领取
  凭据确认。没有活动槽位时是无操作，重复结案不产生第二个终态。
- `JtacCore::finish_goal_with_stop_failure()` 分开保存原始任务原因与停止
  失败原因，终态固定 Aborted、`stop_unconfirmed=true`；返回 false 表示没有
  活动槽位，未做任何修改。
- `JtacCore::return_to_hold()` 使用 `StopRequested → StopCommandReady →
  StopProfileComplete → StopConfirmed` 的既定事件序列到达 Hold/Confirmed，
  不以 final/Hold 标签代替多周期停止确认。
- 控制器只保留退出请求相关的薄包装（`exit_phase_`/`exit_stop_confirmed_`）；
  结案、账本状态与状态机转换没有第二份实现。
- 成功结案前的目标/收尾条件复核、保持基准建立失败时改判 Aborted、以及
  新目标启动前的 `reset_stop_runtime()` / 历史基准重建仍由 `update()` 在
  原位置执行。

### 13.13 周期入口与待执行请求

- 周期入口按固定三段由核心处理，`update()` 只负责 ROS 输入读取与返回码映射：
  1. `JtacCore::begin_cycle()`：记录诊断采样时间、清 FT/力新鲜标志、填写
     周期执行状态与当前目标身份、校验周期。非法周期返回 `InvalidPeriod`，
     不推进状态机、命令历史或轨迹时间。
  2. `JtacCore::ingest_cycle_feedback()`：接收宿主已读取的关节反馈并推进
     速度来源。反馈失效时直接按“停止未确认”结案当前目标（原始原因
     `FeedbackStale`、停止失败 `StopNotAvailable`），不启动停止运行、不生成
     停止命令，返回 `FeedbackUnavailable`。
  3. `JtacCore::process_pending_requests()`：发布接管快照、建立初始保持基准，
     并处理纯 `PendingGoal`/`PendingCancel` 快照：身份与序号校验、过期判断、
     启动前取消、起点/参数版本复核、启动基线建立。
- `RealtimeBuffer` 仍由 ROS 层持有；核心只接收已发布快照。RT 槽位访问登记
  仍由 `update()` 的 RAII 守卫完成：先登记当前目标，再在读取 pending 槽位
  前登记 pending；登记覆盖整个 `update()`，所有提前返回路径都必须由守卫
  析构释放，核心入口方法不会提前退出登记。
- 未来启动时刻的目标保持 Active 且不消费请求；过期目标按原规则拒绝；
  启动前取消在同一周期决定 Cancelled 且不进入执行。旧 pending/旧 cancel
  只消费序号，不影响槽位当前目标。
- 成功启动时核心重建命令历史基准、清空旧停止运行状态并调用导纳
  `reset_for_hold()`，新目标不继承旧目标的停止确认、停止原因或积分基准。

### 13.14 输出来源选择与停止请求优先级

- `JtacCore::select_cycle_output()` 承载原 `update()` 的决策段，严格按原顺序：
  取消处理 → 参数版本检查 → 轨迹/末端等待判断 → 路径与跟随保护 → 候选
  准备 → 输出来源确定。不得为代码整齐重新排序。
- 决策结果写入定长 `CycleScratch`：输出来源、停止请求、候选时间/段号、
  末点到达、待结案结果/故障细节与本周期提交标记。`CycleScratch` 只是原
  `update()` 局部变量的集中表示，每周期由核心覆盖写入，不是第二套状态机。
- “取消优先”在实现中保持：匹配的取消先请求停止，参数变化检查与轨迹/
  末端分支都以 `stop_requested` 短路；参数版本不匹配优先于采样；路径超限
  优先于跟随超限。多个条件同周期触发时只产生第一个原因。
- 采样入口仍保留可测试覆盖：核心默认调用唯一 `TrajectorySampler`；宿主可
  传入非分配的 `CycleSamplingHook` 以注入采样失败，不得保留视图或分配。
- 控制器在决策后只把核心已生成的导纳候选镜像到 ROS 消息缓冲供观察；
  写入路径仍读取核心缓冲。

### 13.15 写入尝试与同周期回退

- `JtacCore::execute_write_attempts()` 承载原 `update()` 的尝试链：
  正常候选尝试 → 失败丢弃未提交候选并在同周期发起停止 → 停止候选尝试 →
  停止写入或停止候选提交失败进入故障保持 → 保持/故障命令尝试。
- 四个分支保持原来的连续 `if`，**不得**改成互斥 `else if`：正常候选失败后
  同一周期必须继续执行停止尝试；停止尝试失败/提交失败后同一周期必须继续
  执行故障保持尝试。
- 只有命令出口接受后，停止候选才调用 `commit_stop_candidate()` 提交停止
  状态；写入被接受但后续提交失败时，实际写入记录（最后写入位置/历史）保留，
  软件故障通过停止失败原因与 Fault 状态单独记录。
- 命令出口通过非分配 `CycleWriteHook` 调用宿主现有 `write_checked_command`
  （保持测试可注入拒绝/失败）；“候选已算出但未被接受”的诊断事件通过
  `CycleEventHook` 在停止候选推进之前同步发出，保持原事件内容与时点。
- 本方法只执行尝试与回退，不改变轨迹时间、导纳积分、末端等待或结果结案；
  这些提交与结案仍按写入成功后的固定顺序执行。

### 13.16 写后提交、停止阶段推进与结案

- `JtacCore::complete_cycle()` 在写入已被接受后执行唯一的提交/结案路径：
  轨迹时间提交、导纳候选提交、末端等待切换、停止阶段（`StopCommandReady`/
  `StopProfileComplete`/`StopConfirmed`）与反馈确认推进、目标结案以及 final
  快照回调。
- 命令已经接受时，后续内部提交失败不能抹掉这次实际输出：正式命令历史与
  最后写入位置保留接受结果；停止候选提交失败按 `StopNotAvailable` 记录并
  进入 Fault，实际停止命令仍是后续故障保持的衔接点。
- 最终快照由宿主 `CycleResultHook` 在核心决定结果后同步补齐字符串并发布；
  核心仍负责数值、身份、原因与提交标记。
- 退出请求的对外状态（`Stopped`/`Fault`）由核心返回 `CycleExitState`，
  控制器只按 `exit_requested_` 同步；结案与状态推进没有第二份实现。
- 终端写入失败返回 `CommandWriteFailed`，目标按“停止未确认”结案，
  不虚构成功写入；成功路径在写入被接受后才提交 tau/积分并产生结果事件。

### 13.17 组装后的核心周期入口与 ROS 切换

- 唯一周期入口：
  `JtacCore::update(const CycleClock & clock, const CycleInput & input,
  CommandSink & output) -> CycleStatus`。核心按固定顺序连接：
  周期入口/输入校验 → pending 请求处理 → 输出来源决策 → 写入尝试与回退 →
  写后提交与结案；每一步只有核心这一份实现。
- `CycleInput` 是宿主借用的本周期输入：已读取的关节反馈、已发布的纯
  `PendingGoal`/`PendingCancel` 快照、退出请求、按需输入适配器
  `CycleInputSource`、`ExecutionTrace` 输出槽，以及采样/写入/事件/结果
  钩子。所有指针只在本次调用期间有效；核心不保存视图。
- 按需输入仍通过 `CycleInputSource` 在原 FT/力/变换检查点读取；**不得**在
  核心内部或适配器里预先组装大输入包，也不得让核心隐式访问 ROS。
- 宿主未提供 `CycleInput::write_hook` 时，核心通过 `CommandSink` 直接完成
  “最终检查 → 同步写入 → 提交”；提供钩子时钩子拥有同一语义，核心在成功
  返回后记录实际写入的诊断身份。
- 周期反馈、成功/取消/失败最终快照和候选拒绝事件由核心生成、入队并锁存；
  `CycleEventHook`/`CycleResultHook` 只接收已填好的数值快照用于补齐宿主
  字符串、耗时统计或观察，不得再次发布或入队。未注册回调的纯核心入口同样
  产生完整反馈与事件。
- 控制器 `update()` 只承担：转换时钟、读取反馈、读取交接请求快照、登记
  槽位访问、提供输入/适配器与钩子、调用一次核心、映射 `CycleStatus`、
  同步退出状态并记录整个 ROS 入口耗时。ROS 不再选择输出来源、不再直接
  修改正式命令历史或停止进度、不再有第二套输入估计/滤波/轨迹推进。

### 13.18 无 ROS 完整循环验收与双入口对照

- 第 9 步的 `standalone/` 普通 CMake 构建以纯 `CommandSink`、纯 `KinematicsModel` 和
  真实 `AdmittanceRuntimeAdapter` 运行完整目标；不链接 ROS、不初始化节点。
- 纯核心夹具 `test/pure_core_goal_harness.hpp` 覆盖：正常执行与末端等待、
  取消、故障与恢复、双实例交错；导纳路径使用真实 `AdmittanceRuntime`，
  统计 prepare/commit 次数并检查非零修正。
- 双入口对照在 ROS 测试内用同一组规范化输入（起点、轨迹、反馈跟随命令、
  取消周期）分别驱动纯核心与 ROS 封装。交接偏移只允许一周期并显式断言；
  对齐后要求**剩余周期数完全相同**，再逐周期比较来源、写入结果、停止阶段、
  确认状态、正式命令，以及每一次命令尝试的类型、内容和接受结果。除无导纳
  取消场景外，还覆盖两端真实导纳运行层和“正常写入失败 → 同周期停止回退”
  场景；跨宿主的导纳轨迹只比较结构，不比较受不同运动学影响的命令数值。
- 冻结回放仍以 19 个基线场景对照 `baseline_20261202_1114/replay`；新增边界
  场景（`invalid_period_hold`、`endpoint_wait_timeout`、
  `second_goal_after_cancel`）追加记录在独立目录，不覆盖旧基线。
  `tools/compare_replay.py --baseline-only` 只比较冻结的 19 个场景。
- 实时性口径：
  - 分配检查在 Release 普通构建中进行；地址/UB 检查单独构建，只做正确性
    与零分配验收，不套用 Release 耗时门槛。
  - 核心耗时在纯夹具中单独测量；完整 ROS `update()` 耗时在 ROS 测试中单独
    测量；两者不混为同一口径。
  - 9.1 冻结了“零分配 + 报告 p50/p99/max/超周期”的口径，没有冻结数值延迟
    上限；本步在测量前固定保守上限（Release：核心 p99 ≤ 2 ms、max ≤ 20 ms；
    完整 ROS update p99 ≤ 5 ms、max ≤ 20 ms）并记录实际分布。
  - 总体统计包含 normal/停止/Fault 保持的全部样本，并对每一类断言样本数
    大于零；Fault 样本来自“停止写入失败后继续执行保持命令”的真实场景，
    不以 `fault_p99=0` 的空集合通过。报告同时给出各类样本数、分配次数、
    mean/p99/max 与超周期数，断言口径与报告一致。

### 13.19 FT 输入有效性与序列号范围（第十步前修复）

- 原始六维力只在**读取成功、`raw_valid=true`、六个分量实际有限**同时满足
  时进入导纳准备。读取成功不能替代宿主的 `raw_valid` 证据；有限值也不能
  替代有效性。非有限分量记录 `component/value`，与 `raw_valid=false` 一样
  按 `InvalidInput`/`InputError` 拒绝候选，不调用导纳 `prepare`/`commit`。
  空 `ft_sensor_name()` 的测试注入实现不读取硬件六维力，保留原有例外。
- FT 序列号先检查**实际有限性**并确认 `0 <= sequence < 2^64`，通过后才执行
  `static_cast<uint64_t>`。不能信任宿主保留的 `values_finite` 标志，也不能
  用 `double(UINT64_MAX)` 作为含等号上界：它舍入成 2^64，转换该值属于未定义
  行为。超出可表示范围或非有限的值不转换，按 `FtInputInvalid`/`NotReady`
  拒绝；最大可表示的 `2^64 - 2048` 仍可正常转换。
- 两项校验都位于候选准备阶段，拒绝时轨迹时间与导纳积分不推进；调用方按
  既有规则在同一周期写入停止命令并按停止闭环结案。

### 13.20 核心自生成快照与双入口对照的严格性（第十步前修复）

- `JtacCore::publish_cycle_feedback()` 生成数值 `GoalFeedbackSnapshot`、
  写入三缓冲、在 `final=true` 时按槽位锁存，并在 `event=true` 时推入独立
  事件队列。`CycleFeedbackHook`（`CycleEventHook`/`CycleResultHook` 的
  共同类型）只接收已填好的快照，用于补齐 ROS 帧名/配置字符串/耗时统计或
  观察；不得再次填充、发布或入队。未注册回调的纯核心入口也能产生周期反馈、
  成功/取消/失败最终快照和候选拒绝事件。
- 双入口对照器先断言停止进入偏移不超过允许的一周期；前缀周期同样逐项比较
  （含提交标记与每次写入尝试），对齐后剩余周期数必须相同，再比较全部字段。
  该对照器另有变异自检：增加停止周期、遗漏一次回退尝试或改变提交时点都会
  使比较失败。
- 真实导纳对照两端都使用生产 `AdmittanceRuntimeAdapter`，但允许宿主运动学
  差异，因此只比较结构（状态、来源、尝试序列、接受结果、提交/停止标记），
  不比较数值命令；无导纳场景和写失败回退场景仍逐命令比较。
- 完整 ROS `update()` 耗时在带目标的正常轨迹上测量，并报告样本数、
  mean/p50/p99/max 与超周期数；保持空转不再作为整周期代表。
- 迁移前后耗时对照使用测试侧 `measure_core_cycle`：固定场景、20 周期预热、
  只包住 `step(false)` 的计时边界和相同的尝试记录开销；基线 worktree 复制
  同一份测试夹具，只替换生产核心源码。报告按 normal/停止/Fault 与场景分别
  给出样本数、分配、mean/p99/max、超周期，并记录提交与构建条件；历史数据
  不得因统计集合不同而直接当作同条件基线。

---

## 14. 第 10 步：ROS 封装收敛

- `MoonJtacController` 只持有 `JtacCore`、ROS 句柄/接口和消息适配；轨迹推进、
  导纳积分、停止状态机、命令历史与容差检查没有第二份实现。仅转发核心的
  包装和无人消费的 ROS 消息镜像已删除，测试 seam 直接调用核心。
- 生命周期回调先完成参数读取、模型/接口准备，再调用核心；停用/清理/错误
  在非实时锁内执行，未送达结果保留发送通道，旧代次定时器回调按
  `lifecycle_generation_` 退出。
- Action 回调只做消息转换、纯请求/账本分发和 handle 管理；Action 错误码由
  `result_mapping` 在 ROS 侧映射。
- `ExternalTransformBuffer` 只负责订阅交接和纯快照
  `(transform, age_seconds)`；`AdmittanceInput::read_transform_status()` 提供
  required/available/age/timeout，`JtacCore::prepare_normal_candidate()` 用
  唯一阈值决定超时并按原 `KinematicsFailure`/`NotReady` 拒绝。生产导纳输入
  只消费核心已接受的本周期变换，不再自行判断超时。
- 参数名分类、ROS 内部参数和事务记录留在封装；配置可应用性、版本一致性
  由纯配置/核心规则决定。JSON、配置记录落盘、日志和 topic 发布只在非实时
  侧；核心提供纯数值快照/事件。
- 标准 Feedback 保持 `desired`=名义参考、`actual`=实际反馈；导纳后命令与
  偏移在 `~/jtac_status` JSON 中单独表达；速度不可用时不输出有效零值。
- `~/request_stop_and_exit` 保持“请求 → 停止确认 → 目标结果处理 →
  `exit_status` 发布”的顺序。门槛按账本状态判断：先
  `has_active_goal()`（Reserved/Active），后 `has_pending_results()`
  （ResultReady/Delivering）。`context(slot)` 对空槽也返回存储地址，不能
  用来判断是否仍有目标。
- 包名/插件 ID、C++ 类型、动态库名、Action 名称/字段/错误码、FT/position
  接口、参数前缀/版本和状态话题 QoS 保持兼容。配置包、MoveIt 与整机启动
  验收属于仓库外集成，单独记录，不因本步通过而宣称完成。

---

## 15. 第 11 步：独立构建、安装导出与宿主示例

- 第 11 步引入 `standalone/` 作为独立纯 CMake 入口，直接编译 `src/` 中唯一一份源码。
  选项 `JTAC_BUILD_TESTS`、`JTAC_BUILD_EXAMPLES` 默认开启；
  `JTAC_BUILD_ROS`/`JTAC_BUILD_LEGACY_PLUGIN` 在本入口显式报错，ROS 构建仍
  由 colcon 包完成，统一根入口留到第 12 步。
- 安装导出 `MoonJtac::admittance`、`MoonJtac::execution`、
  `MoonJtac::trajectory`、`MoonJtac::core`，C++17、静态库 PIC；
  `MoonJtacConfig.cmake` 只依赖 Eigen3，不依赖 ament、ROS 或 GTest。
- 只安装纯头；ROS 适配头不进入独立安装前缀。安装树/导出文件不得包含源码
  绝对路径或 ROS 依赖。
- 纯前缀公开的声明必须能在四个安装静态库中链接到定义。`result_mapping.hpp`
  声明 `map_action_result()`，其实现在依赖 `control_msgs` 的 ROS 源中且只编入
  ROS 插件，因此**不进入纯安装前缀**，继续由 ROS 包安装和提供。若以后需要
  非 ROS 宿主使用该映射，必须拆出不依赖 ROS 的实现并纳入纯库与消费者测试；
  `tools/check_installed_api.py` 对安装头做声明/定义一致性审计，验收脚本还会
  注入一个只有声明没有定义的头确认审计会失败。
- `src/moon_jtac_controller/examples/pure_jtac_demo.cpp` 完成配置、假运动学、目标提交、周期
  输入、命令出口、非零速度取消、故障停止和结果领取/确认。
- `src/moon_jtac_controller/examples/installed_consumer` 只通过
  `find_package(MoonJtac CONFIG REQUIRED)` 消费安装前缀；验收会移动安装
  目录并把消费者源码复制到源码树外构建。`admittance_consumer` 仅链接
  `MoonJtac::admittance`。
- 清除 ROS 环境后的普通 CMake 构建/测试/消费者验收由
  `tools/verify_install.sh` 覆盖。真正无 ROS 的干净环境验收已在官方
  Ubuntu 22.04 基础镜像容器中执行：容器无 `/opt/ros`、无 ROS/ament 包，
  同一脚本完成纯构建、测试、示例、安装、更换前缀后的消费者和最小生产库
  构建；记录见 `validation/decoupling/step11_rosfree_container/`。

## 16. 第 12 步合并前决定：legacy 插件来源与旧包处置

- 合包默认保留原插件 class name
  `admittance_controller/AdmittanceController`、C++ type 和 base class；
  legacy 目标使用独立库名 `jtac_legacy_admittance_ros`，插件 XML 的
  `<library path>` 指向该库。
- 部署环境不得同时提供另一个同名 class 声明。pluginlib 从 ament 索引按包名
  排序取得 provider，并对同名 class 采用“先处理者获胜”；因此系统旧
  `admittance_controller` 包与新 `moon_jtac_controller` 共存时，系统声明会
  胜出，不能依靠 overlay 顺序。系统旧插件由
  `ros-humble-admittance-controller` 提供；验收/部署环境不得安装该包。
  无法移除旧包的环境必须迁移插件 ID。
- 合包验收使用 `tools/check_plugin_origin.sh`：检查 class 的唯一声明包、
  胜出 manifest 路径、解析库名，以及实例实际映射的 `.so`；不以“加载成功”、
  包前缀或搜索顺序作为来源正确的依据。
- 删除旧包前必须通过 `tools/check_legacy_disposition.py`：旧包全部受版本
  控制文件在 `validation/decoupling/step12_premerge/legacy_file_disposition.tsv`
  中恰好出现一次，并标注迁入、废弃或历史保留及新目标/兼容要求/验收关联。
- 决定、工具和证据记录见 `validation/decoupling/step12_premerge/`。

## 17. 第 12 步：原子合包与 legacy 插件迁移

- `moon_jtac_controller` 是唯一 ROS 包；`src/admittance_controller` 已删除。
  全部旧包受控文件按 `validation/decoupling/step12_premerge/legacy_file_disposition.tsv`
  迁入、废弃或历史保留，冻结清单用于删除后复核。
- 纯导纳/执行源码仍单源位于 `src/moon_jtac_controller`：`moon_jtac_admittance`
  （`admittance_core.cpp`、`wrench_processor.cpp`）与 `moon_jtac_execution`
  （停止、状态机、命令历史、运动学契约、导纳运行时、制动）。JTAC 的
  `moon_jtac_trajectory`、`moon_jtac_core_types`、`moon_jtac_core` 链接这些
  纯目标；第 12 步的 `standalone/` 用同一份源码装配 `MoonJtac::*`。
- 共享 ROS/KDL 适配 `moon_jtac_admittance_ros`（`RosKdlKinematicsModel`）始终
  构建；JTAC 的导纳输入和 legacy 插件共用它，不依赖可选 legacy 库。
- 可选 `JTAC_BUILD_LEGACY_PLUGIN`（默认 ON）构建
  `jtac_legacy_admittance_ros`，插件 XML 的 library path 指向该库，class
  name、C++ type、base class 和参数前缀 `admittance_controller` 不变。关闭时
  不构建/安装 legacy 库、XML 和旧模式测试，JTAC 仍完整构建运行。
- 参数生成使用两个目标：`moon_jtac_controller_parameters` 与
  `jtac_legacy_admittance_parameters`。后者生成头位于
  `moon_jtac_controller/jtac_legacy_admittance_parameters.hpp`，旧 include
  路径 `admittance_controller/admittance_controller_parameters.hpp` 由转发头
  保留；C++ namespace 仍为 `admittance_controller`。
- 包名 `admittance_controller` 不再由本仓库提供。外部
  `find_package(admittance_controller)`、`admittance_controller::...` target
  或 `get_package_share_directory("admittance_controller")` 必须改为统一包
  导出/资源路径；C++ namespace 和插件 ID 无需改名。部署环境不得安装系统
  `ros-humble-admittance-controller`，否则同名插件声明会冲突。
- 验收记录见 `validation/decoupling/step12_merge/`：ROS 容器无系统旧插件，
  legacy ON 608 tests、OFF 429 tests；插件来源检查确认加载
  `libjtac_legacy_admittance_ros.so`；纯构建、安装消费者和最小生产库在
  无 ROS 容器中重跑通过。

## 18. 第 13 步：源码目录与接入资料

生产源码按 types/trajectory/admittance/execution/core/ros 分组，公共头路径、namespace、插件标识、参数 YAML 内容与控制流程不变。两种构建共用 `cmake/SourceLists.cmake`；统一包支持 `JTAC_BUILD_ROS=OFF`。第 13 步曾把 `standalone` 转为薄兼容入口，该入口已在后续清理中移除，当前只使用统一包入口。纯安装保持四个目标及 33 个头。

当前构建、配置、时钟/命令出口/线程契约与接收侧验收入口见 [BUILDING.md](BUILDING.md)、[PORTING.md](PORTING.md) 和 [configuration_mapping.md](configuration_mapping.md)。路径变更见 [source_layout.tsv](source_layout.tsv)，前后回放与验收证据见 [第十三步记录](../validation/decoupling/step13_layout/README.md)。

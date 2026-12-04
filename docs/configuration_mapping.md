# JTAC 配置字段映射

本表是第 5 步冻结并沿用的配置映射。完整接入顺序、对象寿命与线程约束见 [PORTING.md](PORTING.md)。第十三步仅将参数生成 YAML 移至统一包 `config/`，字段及默认值保持不变。ROS 外部名称保持不变：
- 控制器参数继续使用 `moon_jtac_controller.*`；
- 导纳规则参数继续使用 `admittance_controller.*`。

纯字段位于 `moon_jtac_controller/types/jtac_configuration.hpp` 的
`JtacConfigurationInput` / `JtacConfiguration`。非 ROS 宿主直接填写
`JtacConfigurationInput`，再调用 `build_jtac_configuration()`。

版本列：`M` 运动版本、`A` 导纳版本、`S` 停止版本、`-` 诊断/结构身份。
覆盖规则：空数组表示“未启用或使用默认值”；显式数组必须与关节数一致。
长度 `J` 表示受控关节数。

## 1. 控制器结构

| 原名称 | 纯字段 | 默认值 | 单位/长度 | 启用/覆盖 | 版本 |
|---|---|---|---|---|---|
| `joints` | `joints` | 无 | 非空、唯一 | 必填；决定 J | - |
| `command_interfaces` | `command_interfaces` | `["position"]` | 字符串数组 | 必须包含 `position` | - |
| `state_interfaces` | `state_interfaces` | `["position","velocity"]` | 字符串数组 | 必须包含 `position` | - |
| `action_name` | `action_name` | `~/follow_joint_trajectory` | 字符串 | ROS 层使用 | - |
| `enable_admittance` | `enable_admittance` | `false` | bool | 开启时必须提供导纳参数 | - |
| `fixed_configuration` | `fixed_configuration` | `true` | bool | 固定配置策略 | - |
| `alpha` | `alpha`、`kinematics.alpha` | `0.0005` | rad/s | 必须有限正数；KDL 顶层阻尼 | M |
| `configuration_name` | 不进入控制配置 | `""` | 字符串 | 运行记录 | - |
| `configuration_source` | 不进入控制配置 | `""` | 字符串 | 运行记录 | - |
| `configuration_source_digest` | 不进入控制配置 | `""` | 字符串 | 运行记录 | - |
| `configuration_record_dir` | 不进入控制配置 | `""` | 字符串 | 运行记录输出 | - |
| `robot_description` | `kinematics.model_digest` | 空 | URDF 字符串 | 导纳启用时必须非空；只记录摘要 | - |

## 2. 轨迹与容差

| 原名称 | 纯字段 | 默认值 | 单位/长度 | 启用/覆盖 | 版本 |
|---|---|---|---|---|---|
| `position_min` | `position_min` | `[]` | rad 或 m，空或 J | 空表示不检查 | M |
| `position_max` | `position_max` | `[]` | rad 或 m，空或 J | 空表示不检查 | M |
| `max_velocity` | `max_velocity` | `[]` | rad/s 或 m/s，空或 J | 空表示不检查 | M |
| `max_acceleration` | `max_acceleration` | `[]` | rad/s² 或 m/s²，空或 J | 空表示不检查 | M |
| `max_trajectory_points` | `max_trajectory_points` | `10000` | 个 | 必须为正 | M |
| `max_trajectory_duration` | `max_trajectory_duration` | `60.0` | s | 必须有限正数 | M |
| `start_position_tolerance` | `start_position_tolerance` | `0.1` | rad 或 m | 有限非负 | M |
| `start_velocity_tolerance` | `start_velocity_tolerance` | `0.1` | rad/s 或 m/s | 有限非负 | M |
| `goal_start_lateness_tolerance` | `goal_start_lateness_tolerance` | `0.1` | s | 有限非负 | M |
| `endpoint_velocity_tolerance` | `endpoint_velocity_tolerance` | `0.001` | rad/s 或 m/s | 有限非负 | M |
| `default_path_position_tolerance` | `default_path_position_tolerance` | `0.1` | rad 或 m | 0 关闭 | M |
| `default_path_position_tolerance_per_joint` | 同名 | `[]` | 空或 J | **非空数组优先于全局值**；0 项回退全局 | M |
| `default_goal_position_tolerance` | 同名 | `0.01` | rad 或 m | 0 关闭 | M |
| `default_goal_position_tolerance_per_joint` | 同名 | `[]` | 空或 J | 数组优先；0 项回退全局 | M |
| `default_goal_velocity_tolerance` | 同名 | `0.01` | rad/s 或 m/s | 0 关闭 | M |
| `default_goal_velocity_tolerance_per_joint` | 同名 | `[]` | 空或 J | 数组优先；0 项回退全局 | M |
| `following_position_tolerance` | `following_position_tolerance` | `0.1` | rad 或 m | 0 关闭 | M |
| `following_position_tolerance_per_joint` | 同名 | `[]` | 空或 J | 数组优先；0 项回退全局 | M |
| `completion_position_tolerance` | `completion_position_tolerance` | `0.02` | rad 或 m | 0 关闭 | M |
| `completion_position_tolerance_per_joint` | 同名 | `[]` | 空或 J | 数组优先；0 项回退全局 | M |
| `completion_velocity_tolerance` | `completion_velocity_tolerance` | `0.01` | rad/s 或 m/s | 0 关闭 | M |
| `completion_velocity_tolerance_per_joint` | 同名 | `[]` | 空或 J | 数组优先；0 项回退全局 | M |

## 3. 周期、停止与诊断

| 原名称 | 纯字段 | 默认值 | 单位/长度 | 启用/覆盖 | 版本 |
|---|---|---|---|---|---|
| `control_period.min` | `control_period_min` | `0.0` | s | 0 关闭下界；不得大于上界 | M |
| `control_period.max` | `control_period_max` | `0.0` | s | 0 关闭上界 | M |
| `goal_completion_timeout` | `goal_completion_timeout` | `1.0` | s | 0 关闭 | M |
| `goal_time_tolerance`（Action） | 不进入控制器配置；随 `TrajectoryRequest` 传递 | 0 | s | 与控制器级完成超时取较小正值 | - |
| `feedback_rate_hz` | `feedback_rate_hz` | `50.0` | Hz | 0 关闭周期反馈 | - |
| `diagnostic_rate_hz` | `diagnostic_rate_hz` | `50.0` | Hz | 0 关闭周期诊断 | - |
| `trace_logging_enabled` | 不进入控制配置 | `true` | bool | ROS 诊断 | - |
| `stop.stop_deceleration` | `stop_deceleration` | `[]` | 空或 J，正数 | 空表示无软件停止能力 | S |
| `stop.stopped_velocity_tolerance` | `stopped_velocity_tolerance` | `[]` | 空或 J | 空回退 `1e-3` | S |
| `stop.stop_position_tolerance` | `stop_position_tolerance` | `[]` | 空或 J | 空回退 `1e-3` | S |
| `stop.stop_following_error` | `stop_following_error` | `[]` | 空或 J | 空回退 `0.1` | S |
| `stop.stop_position_margin` | `stop_position_margin` | `[]` | 空或 J | 空回退 `0` | S |
| `stop.stop_settle_duration` | `stop_settle_duration` | `0.1` | s | 有限非负 | S |
| `stop.stop_timeout` | `stop_timeout` | `1.0` | s | 有限正数 | S |
| 停止边界 | `stop.lower/upper` | `±1e12` | rad 或 m，J | 同时提供 `position_min/max` 时使用 | S |

## 4. FT 与力退出

| 原名称 | 纯字段 | 默认值 | 单位/长度 | 启用/覆盖 | 版本 |
|---|---|---|---|---|---|
| `ft_freshness_max_age` | `ft_freshness_max_age` | `0.5` | s | 有限正数；未知 age 永不视为有效 | - |
| `force_exit.enabled` | `force_exit_enabled` | `false` | bool | 需要导纳启用且至少一个非零阈值 | - |
| `force_exit.max_force` | `force_exit_max_force` | `[]` | 空或 3（Fx,Fy,Fz） | 0 轴关闭 | - |
| `force_exit.max_torque` | `force_exit_max_torque` | `[]` | 空或 3（Tx,Ty,Tz） | 0 轴关闭 | - |

## 5. 导纳规则

| 原名称 | 纯字段 | 默认值 | 单位/长度 | 启用/覆盖 | 版本 |
|---|---|---|---|---|---|
| `admittance.selected_axes` | `admittance.selected_axes` | 必填 | bool[6] | 轴选择只筛外力 | A |
| `admittance.mass` | `admittance.mass` | 必填 | 6，>0 | 派生 `mass_inv=1/mass` | A |
| `admittance.damping_ratio` | `admittance.damping_ratio` | 必填 | 6 | 派生 `D=2ζ√(mK)` | A |
| `admittance.stiffness` | `admittance.stiffness` | 必填 | 6，≥0 | 控制系旋转后使用 | A |
| `admittance.joint_damping` | `admittance.joint_damping` | `5.0` | 1/s | 有限非负 | A |
| `admittance.max_joint_position_offset` | `max_joint_position_offset` | `0.0` | rad 或 m | 数组为空时使用；0 关闭 | A |
| `admittance.max_joint_position_offset_array` | `max_joint_position_offset_array` | `[]` | 空或 J，>0 | 数组非空时优先 | A |
| `admittance.enable_joint_position_offset_limit` | `position_offset_limit_enabled` | `true` | bool | 关闭时忽略数组/标量 | A |
| `admittance.max_joint_velocity_offset` | 同名 | `0.0` | rad/s 或 m/s | 规则同上 | A |
| `admittance.max_joint_velocity_offset_array` | 同名 | `[]` | 空或 J | 数组优先 | A |
| `admittance.enable_joint_velocity_offset_limit` | `velocity_offset_limit_enabled` | `true` | bool | 关闭时忽略 | A |
| `admittance.max_joint_acceleration_offset` | 同名 | `0.0` | rad/s² 或 m/s² | 规则同上 | A |
| `admittance.max_joint_acceleration_offset_array` | 同名 | `[]` | 空或 J | 数组优先 | A |
| `admittance.enable_joint_acceleration_offset_limit` | `acceleration_offset_limit_enabled` | `true` | bool | 关闭时忽略 | A |
| `admittance.max_joint_position_step` | `max_joint_position_step` | `0.0` | rad 或 m | 数组为空时使用 | A |
| `admittance.max_joint_position_step_array` | 同名 | `[]` | 空或 J | 数组优先 | A |
| `admittance.enable_joint_position_step_limit` | `position_step_limit_enabled` | `true` | bool | 关闭时忽略 | A |
| `admittance.max_joint_velocity_step` | `max_joint_velocity_step` | `0.0` | rad/s 或 m/s | 数组为空时使用 | A |
| `admittance.max_joint_velocity_step_array` | 同名 | `[]` | 空或 J | 数组优先 | A |
| `admittance.enable_joint_velocity_step_limit` | `velocity_step_limit_enabled` | `true` | bool | 关闭时忽略 | A |
| `admittance.enable_joint_position_limit` | `admittance_position_limit_enabled` | `true` | bool | 关闭时跳过位置限值 | A |
| `admittance.enable_joint_velocity_limit` | `admittance_velocity_limit_enabled` | `true` | bool | 关闭时跳过速度限值 | A |
| `admittance.enable_joint_acceleration_limit` | `admittance_acceleration_limit_enabled` | `true` | bool | 关闭时跳过加速度限值 | A |
| `admittance.joint_position_margin` | `admittance_position_margin` | `[]` | 空或 J | 位置边界向内收缩 | A |
| `admittance.max_joint_velocity` | `admittance_max_velocity` | `[]` | 空或 J | 0 关闭 | A |
| `admittance.max_joint_acceleration` | `admittance_max_acceleration` | `[]` | 空或 J | 0 关闭 | A |

## 6. 运动学与坐标语义

| 原名称 | 纯字段 | 默认值 | 单位/长度 | 启用/覆盖 | 版本 |
|---|---|---|---|---|---|
| `admittance.kinematics.plugin_package` | `kinematics.plugin_package` | 必填 | 字符串 | 导纳启用时必填 | A |
| `admittance.kinematics.plugin_name` | `kinematics.plugin_name` | 必填 | 字符串 | 导纳启用时必填 | A |
| `admittance.kinematics.base` | `kinematics.base_frame` | 必填 | frame | 诊断/状态消息 frame | A |
| `admittance.kinematics.tip` | `kinematics.tip_frame` | 必填 | frame | 与 FT 同一次 FK | A |
| `admittance.ft_sensor.frame.id` | `kinematics.ft_frame` | 必填 | frame | FK 与雅可比共用该 frame | A |
| `admittance.control.frame.id` | `kinematics.control_frame` | 必填 | frame | 控制系刚度/阻尼旋转 | A |
| `admittance.fixed_world_frame.frame.id` | `kinematics.world_frame` | 必填 | frame | 重力方向；外部变换可替代 | A |
| `admittance.gravity_compensation.frame.id` | `kinematics.cog_frame` | 必填 | frame | CoG 位置/重量 | A |
| `admittance.gravity_compensation.CoG.pos` | `kinematics.cog_position` | 必填 | m，3 | 工具重量映射 `[0,0,-CoG.force]` | A |
| `admittance.gravity_compensation.CoG.force` | `kinematics.cog_force` | `0.0` | N | 工具重量 | A |
| plugin/模型摘要 | `kinematics.model_digest`、`inverse_strategy` | 空/`kdl` | 字符串 | 进入配置身份 | - |

## 7. 派生语义（不存储为独立输入）

- `mass_inv[i] = 1 / mass[i]`。
- `damping[i] = 2 * damping_ratio[i] * sqrt(mass[i] * stiffness[i])`。
- 刚度/阻尼先按控制系旋转到 base 系；轴选择只筛选控制系外力。
- 工具重量使用 `[0, 0, -CoG.force]`；不增加 TCP 力矩平移。
- 同一 `ft_frame` 同时用于 FK 与雅可比作用点。
- 调度时钟回退不产生负 dt；FT/外部变换新鲜度只使用单调时间或硬件 age。

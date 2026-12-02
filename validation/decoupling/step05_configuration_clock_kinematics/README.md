# 第 5 步：拆分配置解析、时钟和运动学适配

- 状态：**完成（新增纯路径与适配器，原生产路径保持可用）**。
- 起始提交：`9416a2f`（第 4 步提交）。
- 目标：建立纯配置、纯时钟/新鲜度策略、纯运动学契约和 ROS 适配器；
  本阶段不切换生产配置读取路径，避免一边改字段一边改公式。

## 新增内容

### 纯配置

- `moon_jtac_controller/types/jtac_configuration.hpp`：
  - `JtacConfiguration` 分组包含轨迹限值、容差、周期、停止、FT/力退出、
    导纳规则、运动学、三类版本。
  - `JtacConfigurationInput` 是宿主无关的原始输入；ROS、YAML 或非 ROS 宿主
    都先填该结构，再调用同一份 `build_jtac_configuration()`。
  - `derive_admittance_parameters()` 固定派生语义：
    `mass_inv=1/mass`、`damping=2*zeta*sqrt(mass*stiffness)`、
    `selected_axes` 转 0/1。
  - `build_command_limits()` / `build_continuous_joints()` 复现原最终检查快照
    和连续关节规则。
- 配置失败返回 `ConfigurationStage + field + reason`，并先清空输出，
  不残留“已配置”的半成品。
- 映射表：[configuration_mapping.md](../../../docs/configuration_mapping.md)，
  覆盖控制器与导纳参数的原名称、纯字段、默认值、单位、数组长度、
  启用/覆盖规则和版本。

### ROS 配置适配器

- `configuration_adapter_ros.hpp/.cpp`：读取生成的 `Params` 与
  `admittance_controller::Params`，填充纯输入；外部参数名保持
  `moon_jtac_controller.*` 和 `admittance_controller.*` 不变。
- 适配器只负责“环境读取 + 映射”；合法性、默认值、数组长度和派生值
  全部由纯层决定，非 ROS 宿主直接使用同一纯入口。

### 纯时钟与新鲜度

- `types/cycle_clock.hpp`：
  - `CycleClock` 保留 dt、调度时间、启动时间和单调接收时间，明确后者只用于
    新鲜度。
  - `advance_cycle_clock()` 检查非有限/非正周期、上下界、调度时钟回退和
    重复时间；只有 Ok 才推进 cycle_index。
  - `evaluate_ft_freshness()` 固定 `valid/age/sequence` 规则；未知 age 永不
    视为有效。
  - `monotonic_age_seconds()` 只使用单调纳秒值，不替代为可跳变的 ROS 时间。
- 外部变换订阅与 `RealtimeBuffer` 仍留在 ROS 层；现有实现继续使用
  `steady_clock`。

### 纯运动学契约与 ROS KDL 适配器

- `admittance_controller/kinematics_contract.hpp`：
  - `KinematicsFrameId` 固定 FT/Tip/Control/CoG/WorldBase，周期内按枚举访问。
  - `KinematicsModel` 继承现有 `DifferentialKinematics`，增加固定 frame 的
    正运动学查询、frame 集和模型身份。
  - `compute_kinematics_transforms()` 在同一 q 上生成六组变换并检查有限性/
    旋转正交；`is_valid_transform()` 从规则实现移入纯头，保持单一实现。
- `RosKdlKinematicsModel`：包装现有 KDL 插件，配置期绑定 frame，运行期不再
  查参数；`identity` 记录模型摘要、插件和求逆策略。

## 必须保持的语义

- `mass_inv[i]=1/mass[i]`；`damping=2*zeta*sqrt(mass*stiffness)`。
- 质量逐元素作用、控制系刚度/阻尼旋转、轴选择只筛外力的语义未改。
- 工具重量仍为 `[0,0,-CoG.force]`；未增加 TCP 力矩平移。
- 相同 `ft_frame` 用于 FK 与雅可比作用点；base/world/control/CoG 旋转方向
  沿用原实现。
- 时钟回退不产生负 dt；FT/外部变换新鲜度不使用 ROS 时间替代单调时间。
- 原参数前缀与 YAML 键不变。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake | 7 个程序、124 个用例全部通过 |
| ROS gtest 总数 | 441（admittance 247 + moon 194），0 失败 |
| `test_moon_jtac_configuration_pure` | 9/9 通过 |
| `test_moon_jtac_configuration_adapter` | 3/3 通过 |
| `test_kinematics_contract` | 2/2 通过（6/7 轴、非单位旋转、近奇异） |
| 跨进程回放 | 19 类场景、310 条确定性记录一致 |
| 与第 0 步保存基线比较 | 19 类场景、310 条确定性记录逐条一致 |

`test_kinematics_contract` 对同一 KDL 模型和 q 比较：
- FT/Tip/Control/CoG/WorldBase 正运动学；
- Cartesian→Joint 与 Joint→Cartesian 两个方向；
- 6 轴现有 URDF 与 7 轴生成链，包含非单位旋转和近奇异姿态。

`test_moon_jtac_configuration_pure` 覆盖：
- 6/7 关节全数组解析与旧规则逐字段对照；
- 空减速度、停止默认值、位置边界、命令限值、连续关节规则；
- 导纳 `mass_inv`/阻尼公式；
- 每个配置阶段的错误字段与失败后清空；
- 周期上下界、时钟回退、重复时间、FT age/valid/sequence 边界、
  单调时间未来/负值。

## 验收对照

- [x] `JtacConfiguration` 覆盖轨迹限值、容差、周期、停止、FT/新鲜度策略、
  导纳、运动学和三类版本。
- [x] 生成参数/ROS 回调/URDF 摘要归适配层；纯校验独立且非 ROS 宿主可直达。
- [x] 保留 `admittance_controller.*` 与现有 YAML 键。
- [x] 参数映射表建立。
- [x] `resolve_stop_parameters`、`update_command_limits`、
  `update_tolerance_defaults` 的规则在纯层有单一实现与测试。
- [x] 运动学通过宿主适配器初始化；纯接口固定 frame 标识。
- [x] `RosKdlKinematicsModel` 包装现有插件；模型摘要/求逆策略进入配置身份。
- [x] 外部变换订阅与 RealtimeBuffer 保留 ROS 层；纯新鲜度只使用单调时间。
- [x] 6/7 关节配置逐字段对照。
- [x] 配置失败阶段/字段可追溯且不残留半成品。
- [x] 6/7 轴 FK 与双向雅可比数值对照。
- [x] 时钟回退、重复时间、新鲜度边界由纯测试和既有用例覆盖。

## 说明

- 本阶段**没有**把 `on_init/on_configure` 切换到新的纯配置路径；现有控制器
  仍使用原成员和解析函数。纯配置/适配器已独立测试，切换计划放在后续步骤，
  避免同时修改配置字段和控制公式。
- `admittance_controller::Params` 中未进入纯结构的字段（例如上游
  `chainable_command_interfaces`、部分 display/诊断参数）仍由旧路径读取；
  映射表已标明归属。
- 仓库内没有完整的左右臂外部 YAML；本步用 6/7 关节参数夹具覆盖两臂规模，
  外部配置接入时按映射表直接填充 `JtacConfigurationInput`。
- 依赖证据见 `deps/pure_modules_dependencies.txt`：三个纯源编译命令无 ROS
  token，纯配置测试链接只含纯库。

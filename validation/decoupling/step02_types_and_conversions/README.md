# 第 2 步：纯类型与 ROS 转换层

- 状态：**完成（有一个明确延后项）**。
- 起始提交：`cb3a2b970a12`（第 1 步契约提交）。
- 本步不迁移轨迹校验/插补算法，主控制器和旧调用点仍使用原 ROS 类型；
  转换层已建立并通过等价性测试，第 4 步把轨迹层改成纯接口时接入。

## 新增/修改文件

| 文件 | 变化 |
|---|---|
| `admittance_controller/include/admittance_controller/joint_command_types.hpp` | 新增纯类型：`BorrowedSpan`、`JointSample`、`JointCommand`、`JointCommandView` |
| `moon_jtac_controller/include/moon_jtac_controller/types/trajectory_request.hpp` | 新增纯类型：`TrajectoryTime`、`TrajectoryPoint`、`JointToleranceRequest`、`TrajectoryRequest` |
| `moon_jtac_controller/include/moon_jtac_controller/ros_conversions.hpp` | 新增 ROS→纯类型转换声明 |
| `moon_jtac_controller/src/ros_conversions.cpp` | 新增转换实现 |
| `moon_jtac_controller/test/test_ros_conversions.cpp` | 新增表驱动转换/等价性测试 |
| `standalone/pure_types_compile_check.cpp` | 新增纯头无 ROS 编译检查 |
| `moon_jtac_controller/CMakeLists.txt` | 加入转换源文件和 `test_ros_conversions` |
| `standalone/CMakeLists.txt` | 加入 `jtac_pure_types_compile_check` 对象目标 |

没有修改 `moon_jtac_controller.cpp`、`trajectory_validator.cpp`、
`trajectory_tolerances.cpp`、`command_history.cpp`、`admittance_input.cpp`
或任何控制行为。

## 转换语义

- `JointSample`/`JointCommand` 使用 C++17 指针+长度的只读视图或拥有型
  `std::vector`，不引入 `std::span`；q/v/a 分别带可用性标志。
- 共享命令类型放在旧包的纯执行模块 `admittance_controller`；旧包不依赖
  `moon_jtac_controller`。最终合并包时迁入 `types/`。
- `TrajectoryRequest` 原样保存：关节名、逐点 q/v/a/effort 的存在性、点位时间、
  header.stamp、frame_id、路径/目标容差和 goal_time_tolerance。
- `effort` 和加速度字段不被转换层丢弃；是否支持由后续纯验证层拒绝。
- 容差条目原样保留 0、-1、正数、非法负数和缺省（没有对应条目），不提前归一化。
- `time_to_nanoseconds`：stamp 的 sec 必须非负，nanosec 必须小于 1e9，
  int64 溢出检查；`duration_to_nanoseconds`：nanosec 必须小于 1e9，允许负值，
  负 duration 的语义判断留给纯层。
- 时间转换不使用 double 秒舍入；原始 sec/nanosec 始终保留，编码非法时
  `TrajectoryTime.valid=false`，仍可还原原始消息。
- 核心数值结果和领域错误码留在纯层；`ConversionError` 只是 ROS 层错误，
  FollowJointTrajectory 错误码映射尚未迁移。

## 测试结果

| 项目 | 结果 |
|---|---|
| 普通 CMake 测试 | 4 个 CTest 程序、53 个用例，全部通过 |
| 纯类型无 ROS 编译检查 | `jtac_pure_types_compile_check` 对象编译通过 |
| `test_ros_conversions` | 5/5 通过 |
| `moon_jtac_controller` 全部 | 5 个程序、175 个用例，0 失败 |
| ROS gtest 总数 | 414（admittance 239 + moon 175） |
| 旧导纳包 | 239 个用例中 1 个 K09 抖动；最终全量步骤 238/239 |

`test_ros_conversions` 覆盖：

- 时间转换表：0、1 s + 999999999 ns、负 stamp、nanosec=1e9、int32 最大时间、
  负 duration、非法 duration。
- 字段保留：frame_id、起点时间、逐点字段存在性、effort、加速度、
  0/-1/正数容差、goal_time_tolerance 原始纳秒。
- `JointCommand` 往返：q/v/a 及字段可用性。
- 旧 ROS 校验 vs 转换往返：21 个场景，包括空轨迹、缺 positions、非有限值、
  点/stamp 非法纳秒、负时间、极大时间、未知/重复关节、容差 0/-1/正数/非法负数、
  正加速度容差、空关节名、非有限容差、effort、不一致导数字段、延迟首点。
  比较接受/拒绝、错误 `field`、`point`、`joint`，全部一致。

## 验收对照

- [x] 转换前后关节顺序、字段长度、缺省标记、纳秒值及未知字段拒绝行为一致。
- [x] 边界输入表驱动测试已覆盖清单列出的类别。
- [x] 有效/无效请求比较旧 ROS 直接校验与转换往返后的校验结果；错误定位一致。
- [x] 纯类型头在只有标准库的 standalone 对象目标中直接编译。
- [x] 纯类型中没有 ROS 构造函数、条件编译 ROS 成员或消息类型。
- [~] “在 ROS 回调里转换一次再调用纯逻辑”尚未接入生产回调：当前
  `handle_goal`/`handle_accepted` 仍调用原 ROS 校验器；第 4 步迁移纯轨迹层时
  使用本转换层。当前不引入无意义的往返转换，避免在算法迁移前改变拒绝顺序。
- [x] 回退条件：没有任何转换把原来拒绝的目标变成接受（21 场景对照）。

## 已知问题

- K09：旧导纳包 `receive_message_and_publish_updated_status` 的 1 ms 消息等待
  在全量运行中再次出现；`moon_jtac_controller` 175/175 和本步 5 个转换用例
  全部通过。未修改该旧测试，证据见 `logs/ros_final_test.log` 和
  `ros/flake_test_admittance_controller.gtest.xml`。
- 生产回调仍使用旧轨迹校验/容差路径；转换层目前由测试调用。第 4 步接入纯轨迹
  验证后才能删除旧路径。

// Copyright (c) 2021, PickNik, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
/// \authors: Denis Stogl, Andy Zelenak, Paul Gesel

#ifndef ADMITTANCE_CONTROLLER__ADMITTANCE_RULE_HPP_
#define ADMITTANCE_CONTROLLER__ADMITTANCE_RULE_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "admittance_controller/admittance_controller_parameters.hpp"
#include "admittance_controller/admittance_core.hpp"
#include "admittance_controller/fault_types.hpp"
#include "admittance_controller/kinematics_adapter.hpp"
#include "admittance_controller/wrench_processor.hpp"
#include "control_msgs/msg/admittance_controller_state.hpp"
#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace admittance_controller
{
// StopReason / CheckStatus / ConstraintType / FaultDetail 定义在 fault_types.hpp，
// 由本头文件统一引入，保持原有包含路径可用。

/// 导纳修正检查使用的本周期限值快照。
/// 由参数版本一次性展开；检查函数只读该快照，不读取参数或其他成员。
struct AdmittanceLimitSnapshot
{
  std::vector<double> max_position_offset;
  std::vector<double> max_velocity_offset;
  std::vector<double> max_acceleration_offset;
  bool position_offset_enabled = true;
  bool velocity_offset_enabled = true;
  bool acceleration_offset_enabled = true;
};

struct AdmittanceTransforms
{
  // transformation from force torque sensor frame to base link frame at reference joint angles
  Eigen::Isometry3d ref_base_ft_;
  // transformation from force torque sensor frame to base link frame at reference + admittance
  // offset joint angles
  Eigen::Isometry3d base_ft_;
  // transformation from control frame to base link frame at reference + admittance offset joint
  // angles
  Eigen::Isometry3d base_control_;
  // transformation from end effector frame to base link frame at reference + admittance offset
  // joint angles
  Eigen::Isometry3d base_tip_;
  // transformation from center of gravity frame to base link frame at reference + admittance offset
  // joint angles
  Eigen::Isometry3d base_cog_;
  // world ← base 的变换（base_link 在 world 中的位姿）；取其旋转的转置用于 world → base
  Eigen::Isometry3d world_base_;
};

/// ROS 适配与计算组织层：
/// ROS 参数 -> 数值参数、ROS 输入 -> 数值输入、准备/检查运动学变换、调用 WrenchProcessor、
/// 调用 AdmittanceCore、检查状态、成功后提交记忆、叠加关节修正，并生成候选命令与状态消息。
/// 不实现导纳公式、力处理数值或运动学映射；这些分别在 AdmittanceCore、
/// WrenchProcessor 和 KinematicsAdapter 中。
///
/// 跨周期状态与更新条件（每项只有一个正式存储位置）：
/// | 状态或数据 | 正式存储位置 | 允许更新的时机 |
/// |---|---|---|
/// | 原始反馈、输入有效性、故障原因 | AdmittanceController 的 raw_* / input_validity_ /
/// cycle_fault_reason_ | 每周期记录，包括失败周期 |
/// | 滤波记忆 | WrenchProcessor::memory_.world_filtered | 输入检查与四组六维输出有限性检查全部通过后 |
/// | 核心候选状态 | core_next_ / core_output_candidate_ | 核心计算过程中写入，不代表正式状态 |
/// | 正式积分状态 | core_previous_ | 候选通过检查并被选为正常执行命令后 |
/// | 正式核心输出快照 | core_output_ | 与 core_previous_ 同一时刻提交 |
/// | 最后写入命令 | AdmittanceController::last_commanded_ | 对应命令完成本地接口写入后 |
///
/// 允许滤波处理成功、随后运动学失败：此时滤波记忆继续推进，积分状态不推进。
/// 候选检查采用“超限拒绝”：超出阈值时整周期拒绝候选，不裁剪、不做抗积分饱和；
/// 拒绝候选不等于机械臂已经停止，停止动作由外层异常策略负责。
///
/// 候选有效性：candidate_valid_ 在每周期开始时清除，只有核心计算完整成功后才置位；
/// 提交、丢弃、reset()、停用后都会清除。参数版本变化时也会丢弃旧候选，但不清零正式积分。
/// candidate_cycle_ 记录候选所属的周期编号，只有编号等于当前周期时才允许提交，
/// 避免误提交上一周期候选。
class AdmittanceRule
{
public:
  explicit AdmittanceRule(
    const std::shared_ptr<admittance_controller::ParamListener> & parameter_handler)
  {
    parameter_handler_ = parameter_handler;
    parameters_ = parameter_handler_->get_params();
    num_joints_ = parameters_.joints.size();
    reset(num_joints_);
  }

  /// Configure admittance rule memory using number of joints and load kinematics plugin.
  controller_interface::return_type configure(
    const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const size_t num_joint);

  /// Reset all values back to default（配置/停用路径，允许重新分配）
  controller_interface::return_type reset(const size_t num_joints);

  /**
   * @brief 停止后恢复专用：只操作预分配运行状态，不初始化消息、不调整容器。
   *
   * 把名义关节参考设为 hold_reference，并清零导纳位置/速度修正、笛卡尔修正速度和
   * 加速度修正、候选与工作区，同时清空力滤波记忆。参数、参数版本和诊断周期编号不变。
   * 这保证恢复后的第一份候选满足 q_r=q_hold、Δq=0、Δq̇=0，不会重新带入停止前的积分。
   * 缓冲尺寸不匹配或 hold_reference 非有限时返回 false。
   */
  bool reset_runtime_state_for_hold(const std::vector<double> & hold_reference);

  /**
   * Calculate all transforms needed for admittance control using the loader kinematics plugin. If
   * the transform does not exist in the kinematics model, then TF will be used for lookup. The
   * return value is true if all transformation are calculated without an error \param[in]
   * current_joint_state current joint state of the robot \param[in] reference_joint_state input
   * joint state reference \param[out] success true if no calls to the kinematics interface fail
   */
  bool get_all_transforms(
    const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
    const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state);

  /**
   * Updates parameter_ struct if any parameters have changed since last update. Converts ROS
   * parameters into plain numeric parameters for AdmittanceCore and WrenchProcessor.
   */
  void apply_parameters_update();

  /**
   * 准备本周期候选：更新参数、准备变换、处理有效测量、调用核心，并组装候选命令。
   * 不提交正式积分/输出；成功时 candidate_valid() 为 true，调用方还需调用
   * commit_candidate() 或 discard_candidate()。
   *
   * \param[in] current_joint_state current joint state of the robot
   * \param[in] measured_wrench most recent measured wrench from force torque sensor
   * \param[in] reference_joint_state input joint state reference
   * \param[in] period time in seconds since last controller update
   * \param[out] candidate_joint_states 候选命令，仅在返回 StopReason::None 时有效；
   *             失败时不写入，缓冲区中残留的旧值也不得使用。
   * \return StopReason::None 表示候选已完整计算并等待提交；其他值表示明确失败原因。
   */
  StopReason prepare_candidate(
    const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
    const geometry_msgs::msg::Wrench & measured_wrench,
    const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state,
    const rclcpp::Duration & period,
    trajectory_msgs::msg::JointTrajectoryPoint & candidate_joint_states);

  /// 丢弃本周期候选：只清除候选有效标记，正式积分状态与正式输出保持不变。
  void discard_candidate();

  /// 提交本周期候选：仅当 candidate_valid_ 为 true 且周期编号匹配时，
  /// 才把 core_next_/core_output_candidate_ 复制到正式状态；提交后清除候选标记。
  /// 只复制预分配状态，不调用运动学、滤波或参数更新。
  /// \return true 表示已提交；false 表示没有可提交的本周期候选。
  bool commit_candidate();

  /**
   * Set fields of `state_message` from current admittance controller state.
   *
   * \param[out] state_message message containing target position/vel/accel, wrench, and actual
   * robot state, among other things
   */
  const control_msgs::msg::AdmittanceControllerState & get_controller_state();

  /// 返回 base 系滤波前六维力（重力补偿已扣除、未做指数平滑）。
  const Vector6d & get_wrench_base_raw() const { return wrench_processor_.wrench_base_raw(); }

  /// 最近一个 prepare_candidate() 周期的故障/拒绝原因；只用于诊断记录。
  StopReason last_fault_reason() const { return last_fault_reason_; }

  /// 最近一个 prepare_candidate() 周期的故障细节（关节/分量/触发值/阈值）。
  const FaultDetail & last_fault_detail() const { return last_fault_detail_; }

  /// 本周期候选是否已完成计算且仍待提交。提交、拒绝、reset()/停用后为 false。
  bool candidate_valid() const { return candidate_valid_; }

  /// 候选是否属于当前周期，可用于写入前的最后检查。
  bool candidate_ready() const { return candidate_valid_ && candidate_cycle_ == cycle_counter_; }

  /// 候选所属周期编号；candidate_valid() 为 false 时为 0。
  uint64_t candidate_cycle() const { return candidate_cycle_; }

  /// 本周期候选输出。仅在 candidate_valid() 为 true 时有意义；
  /// 它不是正式结果，拒绝命令时不得发布。
  const AdmittanceOutput & candidate_output() const { return core_output_candidate_; }

  /// 本周期候选积分记忆。仅在 candidate_valid() 为 true 时有意义。
  const AdmittanceMemory & candidate_memory() const { return core_next_; }

  /// 由控制器订阅外部节点发布的 T_world_base（base_link ← 模型根），
  /// 替代 KDL 对 fixed_world_frame 的链内查询；用于模型根不是 base_link 的情况。
  void set_external_world_transform(const Eigen::Isometry3d & transform)
  {
    external_world_transform_ = transform;
    use_external_world_transform_ = true;
  }

  bool uses_external_world_transform() const { return use_external_world_transform_; }

  /// 本周期导纳修正限值快照；由 apply_parameters_update() 一次展开。
  const AdmittanceLimitSnapshot & limit_snapshot() const { return limit_snapshot_; }

  /// 诊断用周期编号：本次 prepare 所属周期、滤波最后成功周期、积分最后提交周期。
  uint64_t current_cycle() const { return cycle_counter_; }
  uint64_t filter_success_cycle() const { return filter_success_cycle_; }
  uint64_t integration_commit_cycle() const { return integration_commit_cycle_; }
  /// 参数版本号；每次检测到参数变化递增，用于标记限值快照版本。
  uint64_t parameter_version() const { return parameter_version_; }

  /// 导纳候选检查：只读，不修改候选、不提交积分、不写历史。
  /// dt 与限值快照由调用方显式给出；本轮只返回接受/拒绝，不生成受限候选。
  /// 返回 None 表示接受；InvalidInput 表示含非有限值；AdmittanceLimit 表示超限。
  /// 后续若引入受限候选生成，应返回“受限命令 + 与之一致的候选状态”，
  /// 当前接口先保持轻量，FaultDetail 只描述拒绝原因。
  FaultDetail evaluate_candidate(
    const AdmittanceMemory & candidate, const AdmittanceOutput & output, double dt,
    const AdmittanceLimitSnapshot & limits) const;

public:
  // admittance config parameters
  std::shared_ptr<admittance_controller::ParamListener> parameter_handler_;
  admittance_controller::Params parameters_;

protected:
  // 外部世界变换；未启用时仍按原逻辑从 KDL 链查询 fixed_world_frame。
  Eigen::Isometry3d external_world_transform_{Eigen::Isometry3d::Identity()};
  bool use_external_world_transform_{false};

  template <typename T1, typename T2>
  void vec_to_eigen(const std::vector<T1> & data, T2 & matrix);

  /// 记录本周期故障细节并返回原因。
  StopReason record_fault(
    StopReason reason, int joint = -1, int component = -1, double value = 0.0,
    double limit = 0.0);

  // number of robot joint
  size_t num_joints_;

  // 运动学插件适配层（插件加载与 frame 名称都封装在这里）
  std::unique_ptr<KinematicsAdapter> kinematics_;

  // 力处理：坐标旋转、重力补偿与滤波
  WrenchProcessor wrench_processor_;

  // 导纳核心的显式状态：
  // core_previous_ 是唯一权威积分记忆；core_next_ 是 step 的本周期候选缓冲；
  // core_output_ 是最近一次已提交的正式输出快照；core_output_candidate_ 是本周期候选输出；
  // core_workspace_ 是临时空间。
  // 只有候选通过有限性与超限检查后，core_next_/core_output_candidate_ 才同时提交为正式状态。
  // 所有动态向量在 reset()（配置/停用）时分配，控制周期内只写元素、不调整尺寸。
  AdmittanceParameters core_parameters_;
  AdmittanceMemory core_previous_;
  AdmittanceMemory core_next_;
  AdmittanceOutput core_output_;
  AdmittanceOutput core_output_candidate_;
  AdmittanceWorkspace core_workspace_;

  // 轻量候选有效性记录（非物理状态）：
  // - 每周期开始时 candidate_valid_=false、candidate_cycle_=0；
  // - 核心 step 完整成功后才置 candidate_valid_=true 并记录当前周期编号；
  // - 提交、拒绝、reset()/停用后清除；
  // - cycle_counter_ 每周期递增，防止误提交上一周期候选。
  bool candidate_valid_{false};
  uint64_t cycle_counter_{0};
  uint64_t candidate_cycle_{0};
  // 诊断：滤波最后成功周期与积分最后提交周期可能不同。
  uint64_t filter_success_cycle_{0};
  // 配置期缓存的 FT frame 名称，避免状态消息组装时每周期构造临时字符串。
  std::string configured_ft_frame_name_;
  uint64_t integration_commit_cycle_{0};
  uint64_t parameter_version_{0};

  // 候选接受阈值：按关节存储，单位与关节位置/速度一致；值为 0 表示该关节不启用。
  // 第一版只做超限拒绝，不裁剪，也不做抗积分饱和。
  // 数组非空时优先使用数组；数组为空时把旧标量展开到全部关节。
  // 检查入口显式接收该快照，不从规则成员隐式取值。
  AdmittanceLimitSnapshot limit_snapshot_;
  // 限值参数来自单个参数快照；长度/符号无效时整份限值拒绝使用，本周期按输入无效拒绝。
  bool joint_limit_parameters_valid_{true};
  bool joint_limit_error_logged_{false};

  // 允许的控制周期范围（秒）；0 表示不启用对应边界。dt 必须始终有限且大于 0。
  double min_control_period_{0.0};
  double max_control_period_{0.0};

  // 最近一个 prepare_candidate() 周期的故障/拒绝原因（仅诊断记录）。
  StopReason last_fault_reason_{StopReason::None};
  FaultDetail last_fault_detail_;

  // 每周期输入：当前关节位置在配置阶段预分配；其余为固定尺寸。
  AdmittanceInput core_input_;
  // 仅用于计算参考 FT 变换的关节位置副本，配置阶段分配。
  Eigen::VectorXd reference_joint_positions_;

  // transforms needed for admittance update
  AdmittanceTransforms admittance_transforms_;

  // ROS 状态消息快照：只由 get_controller_state() 从数值结果生成，
  // 不参与任何计算，也不构成第二份积分状态。
  control_msgs::msg::AdmittanceControllerState state_message_;
};

}  // namespace admittance_controller

#endif  // ADMITTANCE_CONTROLLER__ADMITTANCE_RULE_HPP_

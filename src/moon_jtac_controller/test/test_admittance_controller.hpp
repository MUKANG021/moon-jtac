// Copyright (c) 2021, Stogl Robotics Consulting UG (haftungsbeschränkt)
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
/// \author: Denis Stogl

#ifndef TEST_ADMITTANCE_CONTROLLER_HPP_
#define TEST_ADMITTANCE_CONTROLLER_HPP_

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "gmock/gmock.h"

#include "admittance_controller/admittance_controller.hpp"
#include "admittance_controller/command_history_ros.hpp"
#include "control_msgs/msg/admittance_controller_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "semantic_components/force_torque_sensor.hpp"
#include "test_asset_6d_robot_description.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

// TODO(anyone): replace the state and command message types
using ControllerCommandWrenchMsg = geometry_msgs::msg::WrenchStamped;
using ControllerCommandPoseMsg = geometry_msgs::msg::PoseStamped;
using ControllerCommandJointMsg = trajectory_msgs::msg::JointTrajectoryPoint;
using ControllerStateMsg = control_msgs::msg::AdmittanceControllerState;

namespace
{
const double COMMON_THRESHOLD = 0.001;

constexpr auto NODE_SUCCESS =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
constexpr auto NODE_FAILURE =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::FAILURE;
constexpr auto NODE_ERROR =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR;
}  // namespace

// subclassing and friending so we can access member variables
class TestableAdmittanceController : public admittance_controller::AdmittanceController
{
  FRIEND_TEST(AdmittanceControllerTest, joint_names_parameter_not_set);
  FRIEND_TEST(AdmittanceControllerTest, interface_parameter_not_set);
  FRIEND_TEST(AdmittanceControllerTest, all_parameters_set_configure_success);
  FRIEND_TEST(AdmittanceControllerTest, check_interfaces);
  FRIEND_TEST(AdmittanceControllerTest, activate_success);
  FRIEND_TEST(AdmittanceControllerTest, receive_message_and_publish_updated_status);
  FRIEND_TEST(AdmittanceControllerTest, check_frame_ids_in_controller_state);

public:
  CallbackReturn on_init() override
  {
    if (!get_node()->has_parameter("robot_description"))
    {
      get_node()->declare_parameter("robot_description", rclcpp::ParameterType::PARAMETER_STRING);
      get_node()->set_parameter({"robot_description", robot_description_});
    }

    return admittance_controller::AdmittanceController::on_init();
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override
  {
    return admittance_controller::AdmittanceController::on_configure(previous_state);
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override
  {
    const auto result =
      admittance_controller::AdmittanceController::on_activate(previous_state);
    if (result == NODE_SUCCESS && auto_start_on_activate_)
    {
      start_for_test();
    }
    return result;
  }

  /// 测试默认显式启动，避免所有旧用例都手写服务请求；专门验证状态机的用例置 false。
  void set_auto_start_on_activate(bool value) { auto_start_on_activate_ = value; }

  /// 把导出的参考设成当前反馈，然后经状态机显式进入 Running。
  void start_for_test()
  {
    for (size_t i = 0; i < joint_state_.positions.size(); ++i)
    {
      if (position_reference_.size() == joint_state_.positions.size())
      {
        position_reference_[i].get() = joint_state_.positions[i];
      }
      if (velocity_reference_.size() == joint_state_.positions.size())
      {
        velocity_reference_[i].get() = 0.0;
      }
    }
    read_state_reference_interfaces(reference_);
    dispatch_execution_event(admittance_controller::ExecutionEvent::BaselineEstablished);
    dispatch_execution_event(admittance_controller::ExecutionEvent::StartRequested, true, false);
  }

  // 测试辅助：直接读取输入并检查原始快照/有效性，不经过导纳计算。
  void read_inputs() { read_state_from_hardware(joint_state_, ft_values_); }
  const admittance_controller::InputValidity & input_validity() const { return input_validity_; }
  const trajectory_msgs::msg::JointTrajectoryPoint & raw_joint_state() const
  {
    return raw_joint_state_;
  }
  const geometry_msgs::msg::Wrench & raw_ft_values() const { return raw_ft_values_; }
  const trajectory_msgs::msg::JointTrajectoryPoint & computed_joint_state() const
  {
    return joint_state_;
  }
  const geometry_msgs::msg::Wrench & computed_ft_values() const { return ft_values_; }
  const trajectory_msgs::msg::JointTrajectoryPoint & candidate_command() const
  {
    return reference_admittance_;
  }
  const trajectory_msgs::msg::JointTrajectoryPoint & command_to_write() const
  {
    return command_to_write_;
  }
  bool command_initialized() const { return command_initialized_; }
  admittance_controller::StopReason cycle_fault_reason() const { return cycle_fault_reason_; }
  const admittance_controller::FaultDetail & cycle_fault_detail() const
  {
    return cycle_fault_detail_;
  }
  admittance_controller::ExecutionState execution_state() const
  {
    return execution_state_machine_.state();
  }
  admittance_controller::StopPhase stop_phase() const
  {
    return execution_state_machine_.phase();
  }
  const admittance_controller::ExecutionTransition & last_transition() const
  {
    return execution_state_machine_.last_transition();
  }
  bool stop_confirmed() const { return stop_context_.stop_confirmed; }
  bool stop_command_complete() const { return stop_context_.stop_command_complete; }
  bool stop_feedback_settled() const { return stop_context_.stop_feedback_settled; }
  bool stop_physical_stop_verified() const
  {
    return stop_context_.stop_physical_stop_verified;
  }
  const std::vector<double> & stop_endpoint_position() const
  {
    return stop_endpoint_position_;
  }
  void set_feedback_freshness_for_test(
    admittance_controller::InputValidity::FeedbackFreshness freshness,
    admittance_controller::InputValidity::FeedbackTrustSource source)
  {
    set_feedback_freshness(freshness, source);
  }
  const admittance_controller::StopContext & stop_context() const { return stop_context_; }
  const admittance_controller::StopState & stop_state() const { return stop_state_; }
  const admittance_controller::StopCandidate & stop_candidate() const { return stop_candidate_; }
  bool driver_fault_handoff() const { return driver_fault_handoff_; }
  const std::vector<double> & stop_target() { return stop_generator_.target(); }
  void request_stop_for_test() { pending_execution_requests_.fetch_or(kStopRequestBit); }
  void request_cancel_for_test() { pending_execution_requests_.fetch_or(kCancelRequestBit); }
  void request_recover_for_test() { pending_execution_requests_.fetch_or(kRecoverRequestBit); }
  void accept_upstream_handoff_for_test(uint64_t generation)
  {
    accept_upstream_handoff(generation);
  }
  uint64_t execution_generation_for_test() const { return execution_generation_; }
  uint64_t pending_handoff_generation_for_test() const
  {
    return pending_handoff_generation_.load(std::memory_order_acquire);
  }
  uint64_t confirmed_handoff_generation_for_test() const
  {
    return upstream_handoff_generation_.load(std::memory_order_acquire);
  }
  void service_upstream_cancel_retry_for_test() { service_upstream_cancel_retry(); }
  uint64_t upstream_cancel_publish_count_for_test() const
  {
    return upstream_cancel_publish_count_.load(std::memory_order_acquire);
  }
  uint64_t last_cancel_published_generation_for_test() const
  {
    return last_cancel_published_generation_.load(std::memory_order_acquire);
  }
  void inject_reference_message_for_test(
    const std::vector<double> & positions, const std::vector<double> & velocities)
  {
    auto msg = std::make_shared<trajectory_msgs::msg::JointTrajectoryPoint>();
    msg->positions = positions;
    msg->velocities = velocities;
    input_joint_command_.writeFromNonRT(msg);
  }
  void request_start_for_test() { pending_execution_requests_.fetch_or(kStartRequestBit); }
  admittance_controller::StopOrigin primary_stop_origin() const { return primary_stop_origin_; }
  admittance_controller::StopReason primary_stop_reason() const { return primary_stop_reason_; }
  admittance_controller::StopOrigin secondary_fault_origin() const
  {
    return secondary_fault_origin_;
  }
  admittance_controller::StopReason secondary_fault_reason() const
  {
    return secondary_fault_reason_;
  }
  bool command_interfaces_available_for_test() const { return command_interfaces_available(); }
  bool check_brake_feasibility_for_test(
    const std::vector<double> & position, const std::vector<double> & velocity, double dt,
    admittance_controller::FaultDetail & detail) const
  {
    return check_brake_feasibility(position, velocity, dt, detail);
  }
  const trajectory_msgs::msg::JointTrajectoryPoint & last_commanded() const
  {
    return last_commanded_;
  }
  const admittance_controller::JointCommandLimit & joint_limit(size_t index) const
  {
    return joint_limits_[index];
  }
  void set_test_joint_limit(
    size_t index, bool continuous, bool position_limited, double lower, double upper)
  {
    auto & limit = joint_limits_[index];
    limit.continuous = continuous;
    limit.position_limited = position_limited;
    limit.position_check_enabled = position_limited;
    limit.lower = lower;
    limit.upper = upper;
    limit.margin = 0.0;
    limit.runtime_lower = lower;
    limit.runtime_upper = upper;
  }
  void set_test_last_position(size_t index, double value)
  {
    last_commanded_.positions[index] = value;
  }
  void set_test_last_velocity(size_t index, double value)
  {
    last_commanded_.velocities[index] = value;
  }
  void clear_command_interfaces_for_test() { command_interfaces_.clear(); }
  void set_test_position_reference(size_t index, double value)
  {
    position_reference_[index].get() = value;
  }
  void set_test_velocity_reference(size_t index, double value)
  {
    velocity_reference_[index].get() = value;
  }
  void set_test_acceleration_reference(size_t index, double value)
  {
    acceleration_reference_[index].get() = value;
  }
  void read_reference_inputs() { read_state_reference_interfaces(reference_); }
  admittance_controller::CommandHistory & command_history()
  {
    return command_history_;
  }
  const admittance_controller::CommandHistory & candidate_history_buffer() const
  {
    return candidate_command_history_;
  }
  const admittance_controller::CommandHistory & hold_history_buffer() const
  {
    return hold_command_history_;
  }
  admittance_controller::StopReason check_candidate_command(
    const trajectory_msgs::msg::JointTrajectoryPoint & candidate,
    admittance_controller::FaultDetail & detail) const
  {
    // 默认用与候选一致的历史检查，避免旧用例被历史差分检查干扰；
    // 专门验证历史差分的用例使用 check_candidate_command_with_history()。
    admittance_controller::CommandHistory history;
    history.position = candidate.positions;
    history.velocity.assign(candidate.positions.size(), 0.0);
    history.acceleration.assign(candidate.positions.size(), 0.0);
    history.valid = true;
    history.velocity_valid = true;
    history.acceleration_valid = true;
    history.period = 0.01;
    auto context = make_final_command_check_context(0.01, &history, true);
    context.history = &history;
    detail = check_final_command(admittance_controller::view(candidate), context);
    return detail.reason;
  }
  admittance_controller::StopReason check_candidate_command_with_history(
    const trajectory_msgs::msg::JointTrajectoryPoint & candidate,
    const admittance_controller::CommandHistory & formal_history,
    const admittance_controller::CommandHistory & candidate_history,
    admittance_controller::FaultDetail & detail) const
  {
    auto context = make_final_command_check_context(0.01, &candidate_history, true);
    context.history = &formal_history;
    detail = check_final_command(admittance_controller::view(candidate), context);
    return detail.reason;
  }
  admittance_controller::StopReason check_candidate_command_with_period(
    trajectory_msgs::msg::JointTrajectoryPoint & candidate,
    const admittance_controller::CommandHistory & formal_history, double dt,
    admittance_controller::FaultDetail & detail) const
  {
    // 用真实周期生成候选历史，再进入同一最终检查入口；不经过积分。
    // 测试辅助可以自行分配；控制周期内使用控制器预分配的成员缓冲区。
    admittance_controller::CommandHistory candidate_history;
    ensure_command_history_storage(candidate_history);
    compute_candidate_command_history(
      admittance_controller::mutable_view(candidate), formal_history, dt, candidate_history);
    auto context = make_final_command_check_context(dt, &candidate_history, true);
    context.history = &formal_history;
    detail = check_final_command(admittance_controller::view(candidate), context);
    return detail.reason;
  }
  admittance_controller::FaultDetail evaluate_rule_candidate(
    const admittance_controller::AdmittanceMemory & candidate,
    const admittance_controller::AdmittanceOutput & output, double dt)
  {
    return admittance_->evaluate_candidate(
      candidate, output, dt, admittance_->limit_snapshot());
  }
  admittance_controller::FaultDetail evaluate_rule_candidate_with_limits(
    const admittance_controller::AdmittanceMemory & candidate,
    const admittance_controller::AdmittanceOutput & output, double dt,
    const admittance_controller::AdmittanceLimitSnapshot & limits)
  {
    return admittance_->evaluate_candidate(candidate, output, dt, limits);
  }
  const admittance_controller::AdmittanceLimitSnapshot & rule_limit_snapshot()
  {
    return admittance_->limit_snapshot();
  }
  admittance_controller::CommandSource command_source() const { return command_source_; }
  admittance_controller::StopReason latched_fault_reason() const
  {
    return latched_fault_reason_;
  }
  const admittance_controller::FaultDetail & latched_fault_detail() const
  {
    return latched_fault_detail_;
  }
  bool cycle_candidate_valid() const { return cycle_candidate_valid_; }
  bool cycle_candidate_accepted() const { return cycle_candidate_accepted_; }
  uint64_t cycle_candidate_cycle() const { return cycle_candidate_cycle_; }
  admittance_controller::StopReason cycle_candidate_reject_reason() const
  {
    return cycle_candidate_reject_reason_;
  }
  admittance_controller::StopReason cycle_output_fault_reason() const
  {
    return cycle_output_fault_reason_;
  }
  const admittance_controller::FaultDetail & cycle_output_fault_detail() const
  {
    return cycle_output_fault_detail_;
  }
  bool cycle_command_written() const { return cycle_command_written_; }
  bool cycle_status_published() const { return cycle_status_published_; }
  void inject_base_transform(const geometry_msgs::msg::TransformStamped & msg)
  {
    base_transform_buffer_.writeFromNonRT(
      std::make_shared<geometry_msgs::msg::TransformStamped>(msg));
  }
  void clear_base_transform()
  {
    base_transform_buffer_.writeFromNonRT(
      std::shared_ptr<geometry_msgs::msg::TransformStamped>{});
  }
  const std::string & configured_world_frame() const
  {
    return admittance_->parameters().fixed_world_frame.frame.id;
  }
  const std::string & configured_base_frame() const
  {
    return admittance_->parameters().kinematics.base;
  }
  const control_msgs::msg::JointTrajectoryControllerState & internal_log() const
  {
    return joint_internal_publisher_->msg_;
  }
  const control_msgs::msg::JointTrajectoryControllerState & joint_log() const
  {
    return joint_log_publisher_->msg_;
  }
  const std_msgs::msg::Int32MultiArray & validity_log() const
  {
    return input_validity_publisher_->msg_;
  }
  const std_msgs::msg::Int32MultiArray & execution_state_log() const
  {
    return execution_state_publisher_->msg_;
  }
  const std_msgs::msg::Float64MultiArray & check_result_log() const
  {
    return check_result_publisher_->msg_;
  }
  const trajectory_msgs::msg::JointTrajectoryPoint & reference_command() const
  {
    return reference_;
  }
  const control_msgs::msg::AdmittanceControllerState & rule_state()
  {
    return admittance_->get_controller_state();
  }
  bool rule_candidate_valid() { return admittance_->candidate_valid(); }
  uint64_t rule_candidate_cycle() { return admittance_->candidate_cycle(); }
  uint64_t rule_filter_success_cycle() const { return admittance_->filter_success_cycle(); }
  uint64_t rule_integration_commit_cycle() const
  {
    return admittance_->integration_commit_cycle();
  }
  const admittance_controller::AdmittanceOutput & rule_candidate_output()
  {
    return admittance_->candidate_output();
  }
  const admittance_controller::AdmittanceMemory & rule_candidate_memory()
  {
    return admittance_->candidate_memory();
  }
  admittance_controller::StopReason prepare_rule_candidate(
    const trajectory_msgs::msg::JointTrajectoryPoint & current_joint_state,
    const geometry_msgs::msg::Wrench & measured_wrench,
    const trajectory_msgs::msg::JointTrajectoryPoint & reference_joint_state,
    const rclcpp::Duration & period,
    trajectory_msgs::msg::JointTrajectoryPoint & candidate_joint_states)
  {
    return admittance_->prepare_candidate(
      current_joint_state, measured_wrench, reference_joint_state, period, candidate_joint_states);
  }
  bool commit_rule_candidate() { return admittance_->commit_candidate(); }
  void discard_rule_candidate() { admittance_->discard_candidate(); }
  void reset_rule() { admittance_->reset(num_joints_); }
  void apply_rule_parameters() { admittance_->apply_parameters_update(); }

  /**
   * @brief wait_for_commands blocks until a new ControllerCommandMsg is received.
   * Requires that the executor is not spinned elsewhere between the
   *  message publication and the call to this function.
   */
  void wait_for_commands(
    rclcpp::Executor & executor,
    const std::chrono::milliseconds & timeout = std::chrono::milliseconds{500})
  {
    auto until = get_node()->get_clock()->now() + timeout;
    while (get_node()->get_clock()->now() < until)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
  }

private:
  bool auto_start_on_activate_ = true;
  std::string robot_description_ = ros2_control_test_assets::valid_6d_robot_urdf;
};

class AdmittanceControllerTest : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    //    rclcpp::init(0, nullptr);
  }

  void SetUp()
  {
    // initialize controller
    controller_ = std::make_unique<TestableAdmittanceController>();

    command_publisher_node_ = std::make_shared<rclcpp::Node>("command_publisher");
    force_command_publisher_ =
      command_publisher_node_->create_publisher<ControllerCommandWrenchMsg>(
        "/test_admittance_controller/force_references", rclcpp::SystemDefaultsQoS());
    // pose_command_publisher_ =command_publisher_node_->create_publisher<ControllerCommandPoseMsg>(
    //    "/test_admittance_controller/pose_commands", rclcpp::SystemDefaultsQoS());
    joint_command_publisher_ = command_publisher_node_->create_publisher<ControllerCommandJointMsg>(
      "/test_admittance_controller/joint_references", rclcpp::SystemDefaultsQoS());

    test_subscription_node_ = std::make_shared<rclcpp::Node>("test_subscription_node");
    test_broadcaster_node_ = std::make_shared<rclcpp::Node>("test_broadcaster_node");
  }

  static void TearDownTestCase()
  {
    //    rclcpp::shutdown();
  }

  void TearDown() { controller_.reset(nullptr); }

protected:
  controller_interface::return_type SetUpController(
    const std::string & controller_name, const std::vector<rclcpp::Parameter> & parameter_overrides)
  {
    auto options = rclcpp::NodeOptions()
                     .allow_undeclared_parameters(false)
                     .parameter_overrides(parameter_overrides)
                     .automatically_declare_parameters_from_overrides(true);
    return SetUpControllerCommon(controller_name, options);
  }

  controller_interface::return_type SetUpController(
    const std::string & controller_name = "test_admittance_controller")
  {
    auto options = rclcpp::NodeOptions()
                     .allow_undeclared_parameters(false)
                     .automatically_declare_parameters_from_overrides(true);
    return SetUpControllerCommon(controller_name, options);
  }

  controller_interface::return_type SetUpControllerCommon(
    const std::string & controller_name, const rclcpp::NodeOptions & options)
  {
    auto result = controller_->init(controller_name, "", options);

    controller_->export_reference_interfaces();
    assign_interfaces();

    return result;
  }

  void assign_interfaces()
  {
    std::vector<hardware_interface::LoanedCommandInterface> command_ifs;
    command_itfs_.reserve(joint_command_values_.size());
    command_ifs.reserve(joint_command_values_.size());

    for (auto i = 0u; i < joint_command_values_.size(); ++i)
    {
      command_itfs_.emplace_back(
        hardware_interface::CommandInterface(
          joint_names_[i], command_interface_types_[0], &joint_command_values_[i]));
      command_ifs.emplace_back(command_itfs_.back());
    }

    auto sc_fts = semantic_components::ForceTorqueSensor(ft_sensor_name_);
    fts_state_names_ = sc_fts.get_state_interface_names();
    std::vector<hardware_interface::LoanedStateInterface> state_ifs;

    const size_t num_state_ifs =
      joint_state_values_.size() * state_interface_types_.size() + fts_state_names_.size();
    state_itfs_.reserve(num_state_ifs);
    state_ifs.reserve(num_state_ifs);

    // 按 state_interfaces 参数顺序创建每个关节的状态接口；默认只有 position，
    // 速度基准测试会配置 position + velocity。
    for (const auto & interface_type : state_interface_types_)
    {
      for (auto i = 0u; i < joint_state_values_.size(); ++i)
      {
        double * value = &joint_state_values_[i];
        if (interface_type == hardware_interface::HW_IF_VELOCITY)
        {
          value = &joint_velocity_state_values_[i];
        }
        else if (interface_type == hardware_interface::HW_IF_ACCELERATION)
        {
          value = &joint_acceleration_state_values_[i];
        }
        state_itfs_.emplace_back(
          hardware_interface::StateInterface(joint_names_[i], interface_type, value));
        state_ifs.emplace_back(state_itfs_.back());
      }
    }

    std::vector<std::string> fts_itf_names = {"force.x",  "force.y",  "force.z",
                                              "torque.x", "torque.y", "torque.z"};

    for (auto i = 0u; i < fts_state_names_.size(); ++i)
    {
      state_itfs_.emplace_back(
        hardware_interface::StateInterface(
          ft_sensor_name_, fts_itf_names[i], &fts_state_values_[i]));
      state_ifs.emplace_back(state_itfs_.back());
    }

    controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));
  }

  void broadcast_tfs()
  {
    static tf2_ros::TransformBroadcaster br(test_broadcaster_node_);
    geometry_msgs::msg::TransformStamped transform_stamped;

    transform_stamped.header.stamp = test_broadcaster_node_->now();
    transform_stamped.header.frame_id = fixed_world_frame_;
    transform_stamped.transform.translation.x = 1.3;
    transform_stamped.transform.translation.y = 0.5;
    transform_stamped.transform.translation.z = 0.5;
    transform_stamped.transform.rotation.x = 0;
    transform_stamped.transform.rotation.y = 0;
    transform_stamped.transform.rotation.z = 0;
    transform_stamped.transform.rotation.w = 1;

    transform_stamped.child_frame_id = ik_base_frame_;
    br.sendTransform(transform_stamped);

    transform_stamped.child_frame_id = ik_tip_frame_;
    br.sendTransform(transform_stamped);

    transform_stamped.header.frame_id = ik_tip_frame_;
    transform_stamped.transform.translation.x = 0;
    transform_stamped.transform.translation.y = 0;
    transform_stamped.transform.translation.z = 0;
    transform_stamped.transform.rotation.x = 0;
    transform_stamped.transform.rotation.y = 0;
    transform_stamped.transform.rotation.z = 0;
    transform_stamped.transform.rotation.w = 1;

    transform_stamped.child_frame_id = control_frame_;
    br.sendTransform(transform_stamped);

    transform_stamped.transform.translation.z = 0.05;
    transform_stamped.child_frame_id = sensor_frame_;
    br.sendTransform(transform_stamped);

    transform_stamped.transform.translation.z = 0.2;
    transform_stamped.child_frame_id = endeffector_frame_;
    br.sendTransform(transform_stamped);
  }

  void subscribe_and_get_messages(ControllerStateMsg & msg)
  {
    // create a new subscriber
    ControllerStateMsg::SharedPtr received_msg;
    auto subs_callback = [&](const ControllerStateMsg::SharedPtr cb_msg) { received_msg = cb_msg; };
    auto subscription = test_subscription_node_->create_subscription<ControllerStateMsg>(
      "/test_admittance_controller/status", 10, subs_callback);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(test_subscription_node_->get_node_base_interface());

    // call update to publish the test value
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      controller_interface::return_type::OK);

    // wait for message to be passed
    const auto timeout = std::chrono::milliseconds{1};
    const auto until = test_subscription_node_->get_clock()->now() + timeout;
    while (!received_msg && test_subscription_node_->get_clock()->now() < until)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    }

    ASSERT_TRUE(received_msg);

    // take message from subscription
    msg = *received_msg;
  }

  void publish_commands()
  {
    auto wait_for_topic = [&](const auto topic_name)
    {
      size_t wait_count = 0;
      while (command_publisher_node_->count_subscribers(topic_name) == 0)
      {
        if (wait_count >= 5)
        {
          auto error_msg =
            std::string("publishing to ") + topic_name + " but no node subscribes to it";
          throw std::runtime_error(error_msg);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        ++wait_count;
      }
    };

    // TODO(destogl): comment in when using unified mode
    //     if (controller_->admittance_->unified_mode_) {
    //       wait_for_topic(force_command_publisher_->get_topic_name());
    //     }

    //    wait_for_topic(pose_command_publisher_->get_topic_name());

    ControllerCommandWrenchMsg force_msg;
    force_msg.header.frame_id = sensor_frame_;
    force_msg.wrench.force.x = 0.1;
    force_msg.wrench.force.y = 0.2;
    force_msg.wrench.force.z = 0.3;
    force_msg.wrench.torque.x = 3.1;
    force_msg.wrench.torque.y = 3.2;
    force_msg.wrench.torque.z = 3.3;

    ControllerCommandPoseMsg pose_msg;
    pose_msg.header.frame_id = endeffector_frame_;
    pose_msg.pose.position.x = 0.1;
    pose_msg.pose.position.y = 0.2;
    pose_msg.pose.position.z = 0.3;
    pose_msg.pose.orientation.x = 0;
    pose_msg.pose.orientation.y = 0;
    pose_msg.pose.orientation.z = 0;
    pose_msg.pose.orientation.w = 1;

    // TODO(destogl): comment in when using unified mode
    //     if (controller_->admittance_->unified_mode_) {
    //       force_command_publisher_->publish(force_msg);
    //     }
    //    pose_command_publisher_->publish(pose_msg);

    wait_for_topic(joint_command_publisher_->get_topic_name());

    ControllerCommandJointMsg joint_msg;
    //    joint_msg.joint_names = joint_names_;
    trajectory_msgs::msg::JointTrajectoryPoint trajectory_point;
    auto num_joints = joint_names_.size();
    trajectory_point.positions.reserve(num_joints);
    trajectory_point.velocities.resize(num_joints, 0.0);
    for (auto index = 0u; index < num_joints; ++index)
    {
      trajectory_point.positions.emplace_back(joint_state_values_[index]);
    }
    joint_msg = trajectory_point;

    joint_command_publisher_->publish(joint_msg);
  }

protected:
  // TODO(anyone): adjust the members as needed

  // Controller-related parameters
  // 与 test_asset_6d_robot_description.hpp 中默认 URDF 的关节名称一致，
  // 避免普通测试绕过实际的 URDF 限位加载。
  const std::vector<std::string> joint_names_ = {"joint_a1", "joint_a2", "joint_a3",
                                                 "joint_a4", "joint_a5", "joint_a6"};
  std::vector<std::string> command_interface_types_ = {"position"};
  std::vector<std::string> state_interface_types_ = {"position"};
  const std::string ft_sensor_name_ = "ft_sensor_name";

  bool hardware_state_has_offset_ = false;

  const std::string ik_base_frame_ = "base_link";
  const std::string ik_tip_frame_ = "tool0";
  const std::string ik_group_name_ = "arm";

  const std::string control_frame_ = "tool0";
  const std::string endeffector_frame_ = "endeffector_frame";
  const std::string fixed_world_frame_ = "fixed_world_frame";
  const std::string sensor_frame_ = "link_6";

  std::array<bool, 6> admittance_selected_axes_ = {true, true, true, true, true, true};
  std::array<double, 6> admittance_mass_ = {5.5, 6.6, 7.7, 8.8, 9.9, 10.10};
  std::array<double, 6> admittance_damping_ratio_ = {2.828427, 2.828427, 2.828427,
                                                     2.828427, 2.828427, 2.828427};
  std::array<double, 6> admittance_stiffness_ = {214.1, 214.2, 214.3, 214.4, 214.5, 214.6};

  std::array<double, 6> joint_command_values_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  // 默认反馈必须落在 URDF 位置限制内，否则普通测试会因为限位检查而失败。
  std::array<double, 6> joint_state_values_ = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  std::array<double, 6> joint_velocity_state_values_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::array<double, 6> joint_acceleration_state_values_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::array<double, 6> fts_state_values_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::vector<std::string> fts_state_names_;

  std::vector<hardware_interface::StateInterface> state_itfs_;
  std::vector<hardware_interface::CommandInterface> command_itfs_;

  // Test related parameters
  std::unique_ptr<TestableAdmittanceController> controller_;
  rclcpp::Node::SharedPtr command_publisher_node_;
  rclcpp::Publisher<ControllerCommandWrenchMsg>::SharedPtr force_command_publisher_;
  //  rclcpp::Publisher<ControllerCommandPoseMsg>::SharedPtr pose_command_publisher_;
  rclcpp::Publisher<ControllerCommandJointMsg>::SharedPtr joint_command_publisher_;
  rclcpp::Node::SharedPtr test_subscription_node_;
  rclcpp::Node::SharedPtr test_broadcaster_node_;
};

// From the tutorial: https://www.sandordargo.com/blog/2019/04/24/parameterized-testing-with-gtest
class AdmittanceControllerTestParameterizedMissingParameters
: public AdmittanceControllerTest,
  public ::testing::WithParamInterface<std::string>
{
public:
  virtual void SetUp()
  {
    AdmittanceControllerTest::SetUp();
    auto node = std::make_shared<rclcpp::Node>("test_admittance_controller");
    overrides_ = node->get_node_parameters_interface()->get_parameter_overrides();
  }

  static void TearDownTestCase() { AdmittanceControllerTest::TearDownTestCase(); }

protected:
  controller_interface::return_type SetUpController(const std::string & remove_name)
  {
    std::vector<rclcpp::Parameter> parameter_overrides;
    for (const auto & override : overrides_)
    {
      if (override.first != remove_name)
      {
        rclcpp::Parameter param(override.first, override.second);
        parameter_overrides.push_back(param);
      }
    }

    return AdmittanceControllerTest::SetUpController(
      "test_admittance_controller_no_overrides", parameter_overrides);
  }

  std::map<std::string, rclcpp::ParameterValue> overrides_;
};

// From the tutorial: https://www.sandordargo.com/blog/2019/04/24/parameterized-testing-with-gtest
class AdmittanceControllerTestParameterizedInvalidParameters
: public AdmittanceControllerTest,
  public ::testing::WithParamInterface<std::tuple<std::string, rclcpp::ParameterValue>>
{
public:
  virtual void SetUp() { AdmittanceControllerTest::SetUp(); }

  static void TearDownTestCase() { AdmittanceControllerTest::TearDownTestCase(); }

protected:
  controller_interface::return_type SetUpController()
  {
    auto param_name = std::get<0>(GetParam());
    auto param_value = std::get<1>(GetParam());
    std::vector<rclcpp::Parameter> parameter_overrides;
    rclcpp::Parameter param(param_name, param_value);
    parameter_overrides.push_back(param);
    return AdmittanceControllerTest::SetUpController(
      "test_admittance_controller", parameter_overrides);
  }
};

#endif  // TEST_ADMITTANCE_CONTROLLER_HPP_

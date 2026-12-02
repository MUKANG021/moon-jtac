// Copyright (c) 2026, swh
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

// 真实导纳接线验收：真实 controller_manager + 真实 AdmittanceRuleInput +
// KDL 插件 + 六维力 state 接口 + 外部基座变换话题。
//
// 覆盖：
// - 六维力接口名称/顺序（Fx,Fy,Fz,Tx,Ty,Tz）与坐标系；
// - 固定零偏只在硬件层扣一次、重力补偿只在控制器扣一次；
// - 单轴力/力矩方向与 selected_axes（未选轴无运动，选中轴产生对应平移/转动）；
// - 有效外部变换进入控制器（旋转会改变重力补偿方向）；
// - 断流/方向错误/非有限值进入既有停止与结果流程；
// - 停止确认与后续目标。
//
// 变换超时沿用实现的本机接收时刻（steady_clock），测试故意把消息
// header.stamp 设为很旧的 1 ns，仍应被接受；不把消息时间戳当作延迟判据。

#include <gmock/gmock.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "jtac_test_hardware_state.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
using TransformStamped = geometry_msgs::msg::TransformStamped;

const std::string kControllerName = "jtac_admittance_integration";
const std::string kActionName =
  "/jtac_admittance_integration/follow_joint_trajectory";
const std::string kStatusName = "/jtac_admittance_integration/jtac_status";
const std::string kTransformTopic = "/jtac_admittance_integration/base_transform";

// 测试 URDF：两轴平面臂，FT 坐标系在末端，外部 world -> base_link 由话题提供。
// 传感器 <param name="ft_bias"> 模拟实机驱动在接口层扣除的固定零偏。
std::string get_test_urdf()
{
  return R"(
<robot name="jtac_admittance_integration">
  <link name="base_link"/>
  <link name="link1"/>
  <link name="link2"/>
  <link name="jtac_ft_link"/>
  <link name="jtac_tip"/>
  <joint name="joint1" type="revolute">
    <origin xyz="0 0 0"/>
    <parent link="base_link"/>
    <child link="link1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.0" upper="3.0" effort="100.0" velocity="10.0"/>
  </joint>
  <joint name="joint2" type="revolute">
    <origin xyz="1.0 0 0"/>
    <parent link="link1"/>
    <child link="link2"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.0" upper="3.0" effort="100.0" velocity="10.0"/>
  </joint>
  <joint name="ft_mount_joint" type="fixed">
    <origin xyz="1.0 0 0"/>
    <parent link="link2"/>
    <child link="jtac_ft_link"/>
  </joint>
  <joint name="tip_mount_joint" type="fixed">
    <origin xyz="0.1 0 0"/>
    <parent link="jtac_ft_link"/>
    <child link="jtac_tip"/>
  </joint>
  <ros2_control name="JtacAdmittanceSimSystem" type="system">
    <hardware>
      <plugin>moon_jtac_controller_test/JtacSimHardware</plugin>
    </hardware>
    <joint name="joint1">
      <command_interface name="position"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="joint2">
      <command_interface name="position"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <sensor name="jtac_ft_sensor">
      <state_interface name="force.x"/>
      <state_interface name="force.y"/>
      <state_interface name="force.z"/>
      <state_interface name="torque.x"/>
      <state_interface name="torque.y"/>
      <state_interface name="torque.z"/>
      <state_interface name="valid"/>
      <state_interface name="age"/>
      <state_interface name="sequence"/>
      <param name="ft_bias">0.5,-0.25,0.125,0.01,-0.02,0.03</param>
    </sensor>
  </ros2_control>
</robot>
)";
}

const std::array<double, 6> kFtBias{0.5, -0.25, 0.125, 0.01, -0.02, 0.03};
constexpr double kToolWeight = 9.81;

std::string indent_text(const std::string & text, const std::string & prefix)
{
  std::ostringstream output;
  std::istringstream input(text);
  std::string line;
  while (std::getline(input, line))
  {
    output << prefix << line << '\n';
  }
  return output.str();
}

/// 生成 CM 读取的控制器参数文件。URDF 与 ResourceManager 使用同一份字符串，
/// 避免测试模型和 KDL 模型出现两份拷贝。
std::string make_controller_params(const std::string & urdf)
{
  std::ostringstream yaml;
  yaml << kControllerName << ":\n"
       << "  ros__parameters:\n"
       << "    joints: [joint1, joint2]\n"
       << "    command_interfaces: [position]\n"
       << "    state_interfaces: [position, velocity]\n"
       << "    enable_admittance: true\n"
       << "    action_name: " << kActionName << "\n"
       << "    robot_description: |\n"
       << indent_text(urdf, "      ")
       << "    alpha: 0.0005\n"
       << "    position_min: [-3.0, -3.0]\n"
       << "    position_max: [3.0, 3.0]\n"
       << "    max_velocity: [10.0, 10.0]\n"
       << "    max_acceleration: [10.0, 10.0]\n"
       << "    control_period:\n"
       << "      min: 0.001\n"
       << "      max: 0.1\n"
       << "    default_path_position_tolerance: 0.5\n"
       << "    default_goal_position_tolerance: 0.05\n"
       << "    default_goal_velocity_tolerance: 0.1\n"
       << "    following_position_tolerance: 0.1\n"
       << "    completion_position_tolerance: 0.05\n"
       << "    completion_velocity_tolerance: 0.1\n"
       << "    goal_completion_timeout: 2.0\n"
       << "    feedback_rate_hz: 100.0\n"
       << "    diagnostic_rate_hz: 100.0\n"
       << "    trace_logging_enabled: false\n"
       << "    ft_freshness_max_age: 0.2\n"
       << "    force_exit:\n"
       << "      enabled: true\n"
       << "      max_force: [50.0, 50.0, 50.0]\n"
       << "      max_torque: [15.0, 15.0, 15.0]\n"
       << "    stop:\n"
       << "      stop_deceleration: [5.0, 5.0]\n"
       << "      stopped_velocity_tolerance: [0.02, 0.02]\n"
       << "      stop_position_tolerance: [0.02, 0.02]\n"
       << "      stop_settle_duration: 0.02\n"
       << "      stop_timeout: 2.0\n"
       << "      stop_following_error: [0.5, 0.5]\n"
       << "      stop_position_margin: [0.0, 0.0]\n"
       << "    admittance_controller:\n"
       << "      joints: [joint1, joint2]\n"
       << "      command_interfaces: [position]\n"
       << "      state_interfaces: [position, velocity]\n"
       << "      kinematics:\n"
       << "        plugin_package: kinematics_interface\n"
       << "        plugin_name: kinematics_interface_kdl/KinematicsInterfaceKDL\n"
       << "        base: base_link\n"
       << "        tip: jtac_tip\n"
       << "        alpha: 0.0005\n"
       << "      ft_sensor:\n"
       << "        name: jtac_ft_sensor\n"
       << "        frame:\n"
       << "          id: jtac_ft_link\n"
       << "        filter_coefficient: 1.0\n"
       << "      control:\n"
       << "        frame:\n"
       << "          id: jtac_tip\n"
       << "      fixed_world_frame:\n"
       << "        frame:\n"
       << "          id: world\n"
       << "      gravity_compensation:\n"
       << "        frame:\n"
       << "          id: jtac_ft_link\n"
       << "        CoG:\n"
       << "          pos: [0.0, 0.0, 0.0]\n"
       << "          force: " << kToolWeight << "\n"
       << "      admittance:\n"
       << "        selected_axes: [false, true, false, false, false, true]\n"
       << "        mass: [5.0, 5.0, 5.0, 0.5, 0.5, 0.5]\n"
       << "        damping_ratio: [2.0, 2.0, 2.0, 2.0, 2.0, 2.0]\n"
       << "        stiffness: [300.0, 300.0, 300.0, 25.0, 25.0, 25.0]\n"
       << "        joint_damping: 5.0\n"
       << "        enable_joint_position_offset_limit: false\n"
       << "        enable_joint_velocity_offset_limit: false\n"
       << "        enable_joint_acceleration_offset_limit: false\n"
       << "      base_transform_topic: " << kTransformTopic << "\n"
       << "      base_transform_timeout_s: 0.15\n"
       << "      robot_description: |\n"
       << indent_text(urdf, "        ");
  return yaml.str();
}

struct WrenchBlock
{
  bool available = false;
  std::string frame;
  std::array<double, 3> force{};
  std::array<double, 3> torque{};
};

struct WrenchStatus
{
  WrenchBlock raw;
  WrenchBlock compensated;
  bool transform_required = false;
  bool transform_valid = false;
  bool freshness_available = false;
  bool freshness_valid = false;
  double valid_value = 0.0;
  double age = -1.0;
  double sequence = -1.0;
};

bool read_triplet(
  const std::string & block, const std::string & key, std::array<double, 3> & values)
{
  const std::string marker = "\"" + key + "\":[";
  size_t position = block.find(marker);
  if (position == std::string::npos)
  {
    return false;
  }
  position += marker.size();
  for (size_t index = 0; index < values.size(); ++index)
  {
    char * end = nullptr;
    const double value = std::strtod(block.c_str() + position, &end);
    if (end == block.c_str() + position)
    {
      return false;
    }
    values[index] = value;
    position = static_cast<size_t>(end - block.c_str());
    if (index + 1 < values.size())
    {
      if (position >= block.size() || block[position] != ',')
      {
        return false;
      }
      ++position;
    }
  }
  return true;
}

bool parse_wrench_block(
  const std::string & json, const std::string & key, WrenchBlock & block)
{
  const std::string marker = "\"" + key + "\":";
  const size_t begin = json.find(marker);
  if (begin == std::string::npos)
  {
    return false;
  }
  const size_t end = json.find(
    key == "wrench_raw" ? "\"wrench_compensated\":" : "\"external_transform\":",
    begin);
  const std::string text = json.substr(begin, end == std::string::npos ? end : end - begin);
  block.available = text.find("\"available\":true") != std::string::npos;
  const size_t frame_position = text.find("\"frame\":\"");
  if (frame_position != std::string::npos)
  {
    const size_t frame_begin = frame_position + std::string("\"frame\":\"").size();
    const size_t frame_end = text.find('"', frame_begin);
    if (frame_end != std::string::npos)
    {
      block.frame = text.substr(frame_begin, frame_end - frame_begin);
    }
  }
  return read_triplet(text, "force", block.force) &&
         read_triplet(text, "torque", block.torque);
}

bool read_scalar(
  const std::string & text, const std::string & key, double & value)
{
  const std::string marker = "\"" + key + "\":";
  const size_t position = text.find(marker);
  if (position == std::string::npos)
  {
    return false;
  }
  const char * begin = text.c_str() + position + marker.size();
  char * end = nullptr;
  const double parsed = std::strtod(begin, &end);
  if (end == begin)
  {
    return false;
  }
  value = parsed;
  return true;
}

WrenchStatus parse_wrench_status(const std::string & json)
{
  WrenchStatus status;
  parse_wrench_block(json, "wrench_raw", status.raw);
  parse_wrench_block(json, "wrench_compensated", status.compensated);
  const size_t transform = json.find("\"external_transform\":");
  if (transform != std::string::npos)
  {
    const std::string text = json.substr(transform);
    status.transform_required =
      text.find("\"required\":true") != std::string::npos;
    status.transform_valid = text.find("\"valid\":true") != std::string::npos;
  }
  const size_t freshness = json.find("\"ft_freshness\":");
  if (freshness != std::string::npos)
  {
    const std::string text = json.substr(freshness);
    status.freshness_available =
      text.find("\"available\":true") != std::string::npos;
    status.freshness_valid = text.find("\"valid\":true") != std::string::npos;
    read_scalar(text, "valid_value", status.valid_value);
    read_scalar(text, "age", status.age);
    read_scalar(text, "sequence", status.sequence);
  }
  return status;
}

enum class TransformMode
{
  Stream,      // 消息正确，持续发布
  Reversed,    // header/child 方向反了，应被忽略
  NonFinite,   // 数值非有限，应被忽略
};

class JtacAdmittanceManagerIntegrationTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    jtac_test_hardware::set_feedback_mode(jtac_test_hardware::FeedbackMode::Normal);
    jtac_test_hardware::set_following_deviation(0.0);
    jtac_test_hardware::set_velocity_bias(0.0);
    jtac_test_hardware::set_ft_frozen(false);
    // 接口输入 = 工具重力，补偿后为零；固定零偏由 URDF ft_bias 在硬件层扣除。
    set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});

    const std::string urdf = get_test_urdf();
    params_path_ = std::filesystem::temp_directory_path() /
      ("jtac_admittance_params_" + std::to_string(::getpid()) + ".yaml");
    {
      std::ofstream params(params_path_);
      ASSERT_TRUE(params.is_open());
      params << make_controller_params(urdf);
    }

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);
    manager_ = std::make_unique<controller_manager::ControllerManager>(
      std::make_unique<hardware_interface::ResourceManager>(urdf, true, true),
      executor_, "jtac_admittance_integration_manager", "", options);
    manager_->set_parameter(
      {kControllerName + ".params_file", params_path_.string()});
    manager_->set_parameter(
      {kControllerName + ".type", "moon_jtac_controller/MoonJtacController"});

    controller_ = manager_->load_controller(kControllerName);
    ASSERT_NE(controller_, nullptr);
    ASSERT_EQ(
      manager_->configure_controller(kControllerName),
      controller_interface::return_type::OK);

    driver_node_ = std::make_shared<rclcpp::Node>("jtac_admittance_test_driver");
    executor_->add_node(driver_node_);
    time_ = driver_node_->now();
    client_ = rclcpp_action::create_client<FollowJointTrajectory>(
      driver_node_, kActionName);
    status_subscription_ = driver_node_->create_subscription<std_msgs::msg::String>(
      kStatusName, rclcpp::QoS(10).reliable(),
      [this](const std_msgs::msg::String::SharedPtr message) {
        std::lock_guard<std::mutex> lock(status_mutex_);
        latest_status_ = message->data;
        if (message->data.find("\"wrench_raw\":{\"available\":true") !=
          std::string::npos)
        {
          latest_wrench_status_ = message->data;
        }
      });
    transform_publisher_ =
      driver_node_->create_publisher<TransformStamped>(
        kTransformTopic, rclcpp::SystemDefaultsQoS());

    ASSERT_TRUE(switch_controller(true));
    for (int cycle = 0; cycle < 100 && !client_->action_server_is_ready(); ++cycle)
    {
      step();
    }
    ASSERT_TRUE(client_->action_server_is_ready());
    for (int cycle = 0; cycle < 10; ++cycle)
    {
      step();
    }
  }

  void TearDown() override
  {
    transform_publish_each_step_ = false;
    client_.reset();
    status_subscription_.reset();
    transform_publisher_.reset();
    driver_node_.reset();
    controller_.reset();
    manager_.reset();
    executor_.reset();
    std::error_code error;
    std::filesystem::remove(params_path_, error);
    jtac_test_hardware::set_feedback_mode(jtac_test_hardware::FeedbackMode::Normal);
    jtac_test_hardware::set_following_deviation(0.0);
    jtac_test_hardware::set_velocity_bias(0.0);
    jtac_test_hardware::set_ft_frozen(false);
  }

  controller_interface::return_type step()
  {
    if (transform_publish_each_step_)
    {
      publish_transform();
    }
    manager_->read(time_, period_);
    const auto result = manager_->update(time_, period_);
    manager_->write(time_, period_);
    executor_->spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    time_ = time_ + period_;
    return result;
  }

  bool switch_controller(bool activate)
  {
    std::atomic<bool> done{false};
    controller_interface::return_type result = controller_interface::return_type::ERROR;
    std::thread switcher(
      [&]() {
        if (activate)
        {
          result = manager_->switch_controller(
            {kControllerName}, {},
            controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT,
            false, rclcpp::Duration::from_seconds(3.0));
        }
        else
        {
          result = manager_->switch_controller(
            {}, {kControllerName},
            controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT,
            false, rclcpp::Duration::from_seconds(3.0));
        }
        done.store(true, std::memory_order_release);
      });
    for (int cycle = 0; cycle < 4000 && !done.load(std::memory_order_acquire); ++cycle)
    {
      step();
    }
    switcher.join();
    return done.load(std::memory_order_acquire) &&
           result == controller_interface::return_type::OK;
  }

  void publish_transform()
  {
    if (transform_mode_ == TransformMode::Stream &&
      !transform_publish_each_step_)
    {
      return;
    }
    TransformStamped message;
    message.header.stamp = rclcpp::Time(1, 0, RCL_ROS_TIME);
    if (transform_mode_ == TransformMode::Reversed)
    {
      message.header.frame_id = "base_link";
      message.child_frame_id = "world";
    }
    else
    {
      message.header.frame_id = "world";
      message.child_frame_id = "base_link";
    }
    message.transform.rotation.w = 1.0;
    if (transform_rotate_y_)
    {
      // 90° about y: base z -> world x, 用来证明外部变换的旋转进入重力补偿。
      message.transform.rotation.w = std::sqrt(0.5);
      message.transform.rotation.y = std::sqrt(0.5);
    }
    if (transform_mode_ == TransformMode::NonFinite)
    {
      message.transform.translation.x =
        std::numeric_limits<double>::quiet_NaN();
    }
    transform_publisher_->publish(message);
  }

  void set_transform(TransformMode mode)
  {
    transform_mode_ = mode;
    transform_publish_each_step_ = true;
  }

  void stop_transform()
  {
    transform_publish_each_step_ = false;
  }

  /// 让测试设置“接口层已经扣过固定零偏后的值”。
  void set_sensor_interface(const std::array<double, 6> & interface_values)
  {
    std::array<double, 6> raw{};
    for (size_t index = 0; index < raw.size(); ++index)
    {
      raw[index] = interface_values[index] + kFtBias[index];
    }
    jtac_test_hardware::set_ft_raw(raw);
  }

  GoalHandle::SharedPtr send_goal(
    double start1, double start2, double delta1, double delta2,
    double duration_s = 2.0)
  {
    FollowJointTrajectory::Goal goal;
    goal.trajectory.joint_names = {"joint1", "joint2"};
    trajectory_msgs::msg::JointTrajectoryPoint first;
    first.positions = {start1, start2};
    first.velocities = {0.0, 0.0};
    goal.trajectory.points.push_back(first);
    trajectory_msgs::msg::JointTrajectoryPoint last;
    last.positions = {start1 + delta1, start2 + delta2};
    last.velocities = {0.0, 0.0};
    const int64_t ns = static_cast<int64_t>(std::llround(duration_s * 1e9));
    last.time_from_start.sec = static_cast<int32_t>(ns / 1000000000LL);
    last.time_from_start.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    goal.trajectory.points.push_back(last);

    auto future = client_->async_send_goal(goal);
    for (int cycle = 0; cycle < 500 &&
      future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready; ++cycle)
    {
      step();
    }
    if (future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready)
    {
      return nullptr;
    }
    return future.get();
  }

  std::optional<GoalHandle::WrappedResult> wait_result(
    const GoalHandle::SharedPtr & handle, int max_steps)
  {
    auto future = client_->async_get_result(handle);
    for (int step_index = 0; step_index < max_steps; ++step_index)
    {
      if (future.wait_for(std::chrono::milliseconds(0)) ==
        std::future_status::ready)
      {
        return future.get();
      }
      step();
    }
    if (future.wait_for(std::chrono::milliseconds(0)) ==
      std::future_status::ready)
    {
      return future.get();
    }
    return std::nullopt;
  }

  bool cancel_goal(const GoalHandle::SharedPtr & handle)
  {
    auto future = client_->async_cancel_goal(handle);
    for (int cycle = 0; cycle < 500 &&
      future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready; ++cycle)
    {
      step();
    }
    if (future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready)
    {
      return false;
    }
    return future.get()->return_code == 0;
  }

  void prime_transform(TransformMode mode = TransformMode::Stream)
  {
    set_transform(mode);
    for (int cycle = 0; cycle < 40; ++cycle)
    {
      step();
    }
  }

  std::string latest_status()
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return latest_status_;
  }

  std::string latest_wrench_status()
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return latest_wrench_status_;
  }

  double joint_position(size_t joint)
  {
    return jtac_test_hardware::simulated_position(joint);
  }

  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::unique_ptr<controller_manager::ControllerManager> manager_;
  rclcpp::Node::SharedPtr driver_node_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_subscription_;
  rclcpp::Publisher<TransformStamped>::SharedPtr transform_publisher_;
  controller_interface::ControllerInterfaceBaseSharedPtr controller_;
  std::filesystem::path params_path_;
  std::string latest_status_;
  std::string latest_wrench_status_;
  std::mutex status_mutex_;
  TransformMode transform_mode_ = TransformMode::Stream;
  bool transform_publish_each_step_ = false;
  bool transform_rotate_y_ = false;
  rclcpp::Time time_{0, 0, RCL_ROS_TIME};
  const rclcpp::Duration period_ = rclcpp::Duration::from_seconds(0.01);
};

TEST_F(JtacAdmittanceManagerIntegrationTest, ft_interfaces_and_real_rule_are_wired)
{
  // 六维力接口名称与顺序必须与 semantic_components::ForceTorqueSensor 一致，
  // 且排在关节状态接口之后；这是状态接口层面的硬性接线检查。
  const auto names = controller_->state_interface_configuration().names;
  const std::vector<std::string> expected_tail{
    "jtac_ft_sensor/force.x", "jtac_ft_sensor/force.y",
    "jtac_ft_sensor/force.z", "jtac_ft_sensor/torque.x",
    "jtac_ft_sensor/torque.y", "jtac_ft_sensor/torque.z",
    "jtac_ft_sensor/valid", "jtac_ft_sensor/age",
    "jtac_ft_sensor/sequence"};
  ASSERT_GE(names.size(), expected_tail.size());
  EXPECT_TRUE(std::equal(
    expected_tail.begin(), expected_tail.end(),
    names.end() - static_cast<std::ptrdiff_t>(expected_tail.size())));
  EXPECT_NE(
    std::find(names.begin(), names.end(), "joint1/position"), names.end());

  prime_transform();
  // 原始接口值就是 -9.81 N（重力），补偿后应为零；固定零偏已在硬件层扣除。
  set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }
  const double start1 = joint_position(0);
  const double start2 = joint_position(1);

  auto goal = send_goal(start1, start2, 0.0, 0.0, 1.0);
  ASSERT_NE(goal, nullptr);
  auto result = wait_result(goal, 600);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_NE(result->result, nullptr);
  EXPECT_EQ(result->result->error_code, 0);

  const auto status_text = latest_wrench_status();
  ASSERT_FALSE(status_text.empty());
  const WrenchStatus status = parse_wrench_status(status_text);
  EXPECT_TRUE(status.raw.available);
  EXPECT_TRUE(status.compensated.available);
  EXPECT_EQ(status.raw.frame, "jtac_ft_link");
  EXPECT_EQ(status.compensated.frame, "base_link");
  EXPECT_NEAR(status.raw.force[2], -kToolWeight, 1e-6);
  EXPECT_NEAR(status.raw.force[0], 0.0, 1e-6);
  EXPECT_NEAR(status.compensated.force[0], 0.0, 1e-6);
  EXPECT_NEAR(status.compensated.force[1], 0.0, 1e-6);
  EXPECT_NEAR(status.compensated.force[2], 0.0, 1e-6);
  EXPECT_NEAR(status.compensated.torque[0], 0.0, 1e-6);
  EXPECT_NEAR(status.compensated.torque[1], 0.0, 1e-6);
  EXPECT_NEAR(status.compensated.torque[2], 0.0, 1e-6);
  EXPECT_TRUE(status.transform_required);
  EXPECT_TRUE(status.transform_valid);

  // 零补偿输入不应产生导纳位移。
  EXPECT_NEAR(joint_position(0), start1, 0.002);
  EXPECT_NEAR(joint_position(1), start2, 0.002);
}

TEST_F(JtacAdmittanceManagerIntegrationTest, force_direction_selected_axis_and_next_goal)
{
  prime_transform();
  set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }
  const double start1 = joint_position(0);
  const double start2 = joint_position(1);

  // 时长必须覆盖观察/取消窗口，避免力测试期间轨迹先到末端等待而自然结束。
  auto goal = send_goal(start1, start2, 0.0, 0.0, 10.0);
  ASSERT_NE(goal, nullptr);
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    step();
  }

  // selected_axes 只选 y 与 rz：+x 力被屏蔽，不产生运动；诊断仍记录完整的
  // 补偿后 x 力，说明“输入存在”与“是否参与控制”是两件事。
  set_sensor_interface({20.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 250; ++cycle)
  {
    step();
  }
  const double x_force_position1 = joint_position(0);
  const double x_force_position2 = joint_position(1);
  EXPECT_NEAR(x_force_position1, start1, 0.002);
  EXPECT_NEAR(x_force_position2, start2, 0.002);
  WrenchStatus status = parse_wrench_status(latest_wrench_status());
  EXPECT_NEAR(status.compensated.force[0], 20.0, 1e-3);
  // 传感器系随关节转动；平面两轴臂净转角≈0，但仍有 ~1e-4 rad 残差。
  EXPECT_NEAR(status.compensated.force[1], 0.0, 0.01);

  // +y 力进入选择轴。KDL 的六维雅可比同时约束末端角速度，平面两轴臂的
  // 最小范数解是肩关节正向、肘关节反向（两者之和≈0），末端沿 +y 平移。
  set_sensor_interface({0.0, 20.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 250; ++cycle)
  {
    step();
  }
  EXPECT_GT(joint_position(0), x_force_position1 + 0.003);
  EXPECT_LT(joint_position(1), x_force_position2 - 0.003);
  EXPECT_NEAR(
    joint_position(0) + joint_position(1),
    x_force_position1 + x_force_position2, 0.005);
  status = parse_wrench_status(latest_wrench_status());
  EXPECT_TRUE(status.compensated.available);
  EXPECT_EQ(status.compensated.frame, "base_link");
  EXPECT_NEAR(status.compensated.force[0], 0.0, 0.01);
  EXPECT_NEAR(status.compensated.force[1], 20.0, 1e-3);

  // 非零导纳运动下取消：仍走多周期停止并确认，之后可继续下一目标。
  ASSERT_TRUE(cancel_goal(goal));
  auto cancel_result = wait_result(goal, 600);
  ASSERT_TRUE(cancel_result.has_value());
  EXPECT_EQ(cancel_result->code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_NE(cancel_result->result, nullptr);
  EXPECT_EQ(cancel_result->result->error_code, 0);
  EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(0)), 0.02);
  EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(1)), 0.02);

  set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    step();
  }
  const double resume1 = joint_position(0);
  const double resume2 = joint_position(1);
  auto next = send_goal(resume1, resume2, 0.1, 0.1, 1.5);
  ASSERT_NE(next, nullptr);
  auto next_result = wait_result(next, 800);
  ASSERT_TRUE(next_result.has_value());
  EXPECT_EQ(next_result->code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_NEAR(joint_position(0), resume1 + 0.1, 0.05);
}

TEST_F(JtacAdmittanceManagerIntegrationTest, torque_direction_and_selected_axis)
{
  prime_transform();
  set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }
  const double start1 = joint_position(0);
  const double start2 = joint_position(1);
  auto goal = send_goal(start1, start2, 0.0, 0.0, 10.0);
  ASSERT_NE(goal, nullptr);
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    step();
  }

  // tx 未选择：纯力矩输入被屏蔽，不产生转动；诊断仍记录补偿后的 tx。
  set_sensor_interface({0.0, 0.0, -kToolWeight, 5.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 250; ++cycle)
  {
    step();
  }
  EXPECT_NEAR(joint_position(0), start1, 0.002);
  EXPECT_NEAR(joint_position(1), start2, 0.002);
  WrenchStatus status = parse_wrench_status(latest_wrench_status());
  EXPECT_NEAR(status.compensated.torque[0], 5.0, 1e-3);
  EXPECT_NEAR(status.compensated.torque[2], 0.0, 1e-3);

  // tz 已选择：末端绕 z 正向转动。平面两轴臂的最小范数解为肩负、肘正，
  // 关节和为正（净转角），但两者不相等。
  set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 2.0});
  for (int cycle = 0; cycle < 250; ++cycle)
  {
    step();
  }
  EXPECT_LT(joint_position(0), start1 - 0.003);
  EXPECT_GT(joint_position(1), start2 + 0.003);
  EXPECT_GT(
    joint_position(0) + joint_position(1),
    start1 + start2 + 0.003);
  status = parse_wrench_status(latest_wrench_status());
  EXPECT_NEAR(status.compensated.torque[0], 0.0, 0.01);
  EXPECT_NEAR(status.compensated.torque[2], 2.0, 1e-3);

  ASSERT_TRUE(cancel_goal(goal));
  auto cancel_result = wait_result(goal, 600);
  ASSERT_TRUE(cancel_result.has_value());
  EXPECT_EQ(cancel_result->code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_NE(cancel_result->result, nullptr);
  EXPECT_EQ(cancel_result->result->error_code, 0);

  set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    step();
  }
  const double resume1 = joint_position(0);
  const double resume2 = joint_position(1);
  auto next = send_goal(resume1, resume2, 0.1, 0.1, 1.5);
  ASSERT_NE(next, nullptr);
  auto next_result = wait_result(next, 800);
  ASSERT_TRUE(next_result.has_value());
  EXPECT_EQ(next_result->code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(JtacAdmittanceManagerIntegrationTest, external_transform_rotation_enters_gravity_compensation)
{
  prime_transform();
  // 接口输入 = 传感器系 -z 重力；世界系旋转为单位阵时补偿后为零。
  set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }
  const double start1 = joint_position(0);
  const double start2 = joint_position(1);
  auto goal = send_goal(start1, start2, 0.0, 0.0, 10.0);
  ASSERT_NE(goal, nullptr);
  for (int cycle = 0; cycle < 40; ++cycle)
  {
    step();
  }
  WrenchStatus status = parse_wrench_status(latest_wrench_status());
  EXPECT_NEAR(status.compensated.force[0], 0.0, 1e-6);
  EXPECT_NEAR(status.compensated.force[2], 0.0, 1e-6);

  // world <- base_link 旋转 90° about y。传感器的 -z 重力不再沿世界 z，
  // 固定世界 z 重力补偿会留下非零分量；若外部变换没有进入控制器则仍为零。
  transform_rotate_y_ = true;
  for (int cycle = 0; cycle < 150; ++cycle)
  {
    step();
  }
  status = parse_wrench_status(latest_wrench_status());
  EXPECT_TRUE(status.transform_required);
  EXPECT_TRUE(status.transform_valid);
  EXPECT_GT(
    std::hypot(status.compensated.force[0], status.compensated.force[2]),
    5.0);
  // 只选择 y 平移和 rz 转动：残留分量不产生运动。
  EXPECT_NEAR(joint_position(0), start1, 0.003);
  EXPECT_NEAR(joint_position(1), start2, 0.003);

  // 恢复单位变换后补偿回到零。
  transform_rotate_y_ = false;
  for (int cycle = 0; cycle < 150; ++cycle)
  {
    step();
  }
  status = parse_wrench_status(latest_wrench_status());
  EXPECT_NEAR(status.compensated.force[0], 0.0, 1e-6);
  EXPECT_NEAR(status.compensated.force[2], 0.0, 1e-6);

  ASSERT_TRUE(cancel_goal(goal));
  auto cancel_result = wait_result(goal, 600);
  ASSERT_TRUE(cancel_result.has_value());
  EXPECT_EQ(cancel_result->code, rclcpp_action::ResultCode::CANCELED);
}

TEST_F(JtacAdmittanceManagerIntegrationTest, ft_freeze_with_finite_values_aborts_as_input_invalid)
{
  prime_transform();
  set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }
  const double start1 = joint_position(0);
  const double start2 = joint_position(1);
  auto goal = send_goal(start1, start2, 0.0, 0.0, 10.0);
  ASSERT_NE(goal, nullptr);
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    step();
  }
  WrenchStatus status = parse_wrench_status(latest_wrench_status());
  ASSERT_TRUE(status.freshness_available);
  EXPECT_TRUE(status.freshness_valid);
  EXPECT_LT(status.age, 0.2);

  // 冻结 FT 帧序列：六维数值保持有限且不变，sequence 停止递增，age 增长。
  // 控制器必须依据显式有效性输入判断，而不是看“数值有没有变化”。
  jtac_test_hardware::set_ft_frozen(true);
  auto result = wait_result(goal, 1500);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(result->result, nullptr);
  EXPECT_EQ(result->result->error_code, -1017);
  EXPECT_NE(
    result->result->error_string.find("PROJECT_FT_INPUT_INVALID"),
    std::string::npos);
  EXPECT_NE(result->result->error_code, -1001);
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }
  EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(0)), 0.02);
  EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(1)), 0.02);

  // 恢复帧序列后，下一目标正常完成。
  jtac_test_hardware::set_ft_frozen(false);
  for (int cycle = 0; cycle < 40; ++cycle)
  {
    step();
  }
  const double resume1 = joint_position(0);
  const double resume2 = joint_position(1);
  auto next = send_goal(resume1, resume2, 0.1, 0.1, 1.5);
  ASSERT_NE(next, nullptr);
  auto next_result = wait_result(next, 800);
  ASSERT_TRUE(next_result.has_value());
  EXPECT_EQ(next_result->code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(JtacAdmittanceManagerIntegrationTest, force_limit_exit_is_distinct_from_input_invalid)
{
  prime_transform();
  set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }
  const double start1 = joint_position(0);
  const double start2 = joint_position(1);
  auto goal = send_goal(start1, start2, 0.0, 0.0, 10.0);
  ASSERT_NE(goal, nullptr);
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    step();
  }

  // 先注入低于阈值的 20 N，确认诊断记录的是补偿/滤波后的 base 系控制输入。
  set_sensor_interface({0.0, 20.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    step();
  }
  WrenchStatus status = parse_wrench_status(latest_wrench_status());
  EXPECT_TRUE(status.compensated.available);
  EXPECT_NEAR(status.compensated.force[1], 20.0, 1e-3);
  EXPECT_TRUE(status.freshness_valid);

  // 阈值 50 N；注入 60 N 触发独立力退出。
  set_sensor_interface({0.0, 60.0, -kToolWeight, 0.0, 0.0, 0.0});
  auto result = wait_result(goal, 600);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(result->result, nullptr);
  EXPECT_EQ(result->result->error_code, -1001);
  EXPECT_NE(
    result->result->error_string.find("PROJECT_FORCE_LIMIT"),
    std::string::npos);
  EXPECT_NE(
    result->result->error_string.find("task=ForceLimit"),
    std::string::npos);
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }
  EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(0)), 0.02);
  EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(1)), 0.02);

  // 力阈值不是“推物成功”：结果必须是 Aborted；移除外力后可继续下一目标。
  set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
  for (int cycle = 0; cycle < 30; ++cycle)
  {
    step();
  }
  const double resume1 = joint_position(0);
  const double resume2 = joint_position(1);
  auto next = send_goal(resume1, resume2, 0.1, 0.1, 1.5);
  ASSERT_NE(next, nullptr);
  auto next_result = wait_result(next, 800);
  ASSERT_TRUE(next_result.has_value());
  EXPECT_EQ(next_result->code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(JtacAdmittanceManagerIntegrationTest, transform_outage_direction_and_nonfinite_enter_stop_flow)
{
  const std::array<TransformMode, 3> modes{
    TransformMode::Reversed, TransformMode::NonFinite, TransformMode::Stream};
  for (const auto mode : modes)
  {
    set_sensor_interface({0.0, 0.0, -kToolWeight, 0.0, 0.0, 0.0});
    // 每个场景先建立一条有效变换，再进入故障，确保验证的是“已有有效样本后
    // 断流/无效”，而不是从未收到变换的启动路径。
    prime_transform();
    for (int cycle = 0; cycle < 20; ++cycle)
    {
      step();
    }

    const double start1 = joint_position(0);
    const double start2 = joint_position(1);
    auto goal = send_goal(start1, start2, 0.3, 0.2, 2.0);
    ASSERT_NE(goal, nullptr);
    for (int cycle = 0; cycle < 40; ++cycle)
    {
      step();
    }

    if (mode == TransformMode::Stream)
    {
      // 断流：停止发布，已接收样本在本地超时后失效。
      stop_transform();
    }
    else
    {
      set_transform(mode);
    }
    auto result = wait_result(goal, 1500);
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->code, rclcpp_action::ResultCode::ABORTED);
    ASSERT_NE(result->result, nullptr);
    EXPECT_EQ(result->result->error_code, -1003);
    EXPECT_NE(
      result->result->error_string.find("PROJECT_KINEMATICS_FAILURE"),
      std::string::npos);
    // 停止确认成功：结果不是 -1010，且反馈速度已衰减。
    EXPECT_NE(
      result->result->error_code,
      -1010);
    for (int cycle = 0; cycle < 20; ++cycle)
    {
      step();
    }
    EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(0)), 0.02);
    EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(1)), 0.02);

    // 恢复有效变换后，后续目标从当前实际位置开始并正常完成。
    prime_transform();
    const double resume1 = joint_position(0);
    const double resume2 = joint_position(1);
    auto next = send_goal(resume1, resume2, 0.1, 0.1, 1.5);
    ASSERT_NE(next, nullptr);
    auto next_result = wait_result(next, 800);
    ASSERT_TRUE(next_result.has_value());
    EXPECT_EQ(next_result->code, rclcpp_action::ResultCode::SUCCEEDED);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

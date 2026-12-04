// Copyright (c) 2026, MoonDynamics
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

#include <gmock/gmock.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "rclcpp/executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/utilities.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "test_asset_6d_robot_description.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace
{
const std::string kControllerName = "admittance_integration";
const std::vector<std::string> kJoints = {
  "joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6"};

std::string get_mock_urdf()
{
  std::string urdf = ros2_control_test_assets::valid_6d_robot_urdf;
  const std::string marker = "<ros2_control name=\"KukaSystemPositionOnlyHardware\"";
  const auto begin = urdf.find(marker);
  const auto end = urdf.find("</ros2_control>", begin);
  if (begin == std::string::npos || end == std::string::npos)
  {
    throw std::runtime_error("无法在 6D 测试 URDF 中找到硬件描述");
  }
  const std::string closing = "</ros2_control>";
  std::string replacement =
    "<ros2_control name=\"MockSystem\" type=\"system\">\n"
    "  <hardware><plugin>mock_components/GenericSystem</plugin></hardware>\n";
  for (const auto & joint : kJoints)
  {
    replacement +=
      "  <joint name=\"" + joint + "\">\n"
      "    <command_interface name=\"position\"/>\n"
      "    <state_interface name=\"position\"/>\n"
      "    <state_interface name=\"velocity\"/>\n"
      "  </joint>\n";
  }
  replacement +=
    "</ros2_control>\n"
    "<ros2_control name=\"MockFTS\" type=\"sensor\">\n"
    "  <hardware><plugin>admittance_controller_test/StandardFtsSensor</plugin></hardware>\n"
    "  <sensor name=\"tcp_fts_sensor\">\n"
    "    <state_interface name=\"force.x\"/>\n"
    "    <state_interface name=\"force.y\"/>\n"
    "    <state_interface name=\"force.z\"/>\n"
    "    <state_interface name=\"torque.x\"/>\n"
    "    <state_interface name=\"torque.y\"/>\n"
    "    <state_interface name=\"torque.z\"/>\n"
    "  </sensor>\n"
    "</ros2_control>\n";
  urdf.replace(begin, end + closing.size() - begin, replacement);
  return urdf;
}

bool call_trigger(
  const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
  const std::shared_ptr<rclcpp::Executor> & executor)
{
  for (int attempt = 0; attempt < 20 && !client->service_is_ready(); ++attempt)
  {
    executor->spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (!client->service_is_ready())
  {
    return false;
  }
  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = client->async_send_request(request);
  if (executor->spin_until_future_complete(future, std::chrono::milliseconds(500)) !=
      rclcpp::FutureReturnCode::SUCCESS)
  {
    return false;
  }
  return future.get()->success;
}
}  // namespace

TEST(TestManagerIntegration, stop_continues_across_control_updates)
{
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true);
  options.automatically_declare_parameters_from_overrides(true);

  controller_manager::ControllerManager cm(
    std::make_unique<hardware_interface::ResourceManager>(get_mock_urdf(), true, true), executor,
    "test_integration_manager", "", options);
  cm.set_parameter(
    {kControllerName + ".params_file",
     std::string(TEST_FILES_DIRECTORY) +
     "/test_legacy_admittance_manager_integration_params.yaml"});
  cm.set_parameter(
    {kControllerName + ".type", "admittance_controller/AdmittanceController"});

  auto controller = cm.load_controller(kControllerName);
  ASSERT_NE(controller, nullptr);
  ASSERT_EQ(cm.configure_controller(kControllerName), controller_interface::return_type::OK);

  const auto period = rclcpp::Duration::from_seconds(0.01);
  rclcpp::Time time(0, 0, RCL_ROS_TIME);
  // Humble 的 switch_controller 需要 update 循环调用 manage_switch 才能完成，
  // 这里模拟真实 controller_manager 的并发更新，而不是在单线程里直接等待。
  controller_interface::return_type switch_result = controller_interface::return_type::ERROR;
  std::atomic<bool> switch_done{false};
  std::thread switch_thread(
    [&]()
    {
      switch_result = cm.switch_controller(
        {kControllerName}, {},
        controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT, false,
        rclcpp::Duration::from_seconds(5.0));
      switch_done.store(true);
    });
  while (!switch_done.load())
  {
    cm.read(time, period);
    cm.update(time, period);
    cm.write(time, period);
    executor->spin_some();
    time = time + period;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  switch_thread.join();
  ASSERT_EQ(switch_result, controller_interface::return_type::OK);

  auto controller_node = controller->get_node();
  try
  {
    executor->add_node(controller_node->get_node_base_interface());
  }
  catch (const std::exception &)
  {
    // controller_manager 已把控制器节点加入同一个 executor。
  }

  auto start_client =
    controller_node->create_client<std_srvs::srv::Trigger>("~/start");
  auto stop_client = controller_node->create_client<std_srvs::srv::Trigger>("~/stop");

  // 参考发布器放在普通测试节点上，避免 lifecycle 节点的 publisher 尚未激活。
  auto driver_node = std::make_shared<rclcpp::Node>("integration_test_driver");
  executor->add_node(driver_node);
  std::string controller_namespace = controller_node->get_namespace();
  if (!controller_namespace.empty() && controller_namespace.back() == '/')
  {
    controller_namespace.pop_back();
  }
  const std::string reference_topic =
    controller_namespace + "/" + controller_node->get_name() + "/joint_references";
  auto reference_publisher =
    driver_node->create_publisher<trajectory_msgs::msg::JointTrajectoryPoint>(
      reference_topic, rclcpp::SystemDefaultsQoS());

  std::atomic<int32_t> last_state{-1};
  std::atomic<int> stopping_messages{0};
  auto state_subscription = controller_node->create_subscription<std_msgs::msg::Int32MultiArray>(
    "~/execution_state", rclcpp::SensorDataQoS(),
    [&](const std_msgs::msg::Int32MultiArray::SharedPtr msg)
    {
      if (!msg->data.empty())
      {
        last_state.store(msg->data[0]);
        if (msg->data[0] == 3)
        {
          ++stopping_messages;
        }
      }
    });

  // 等待 DDS 发现，避免在短测试里误判“没有状态消息”。
  for (int attempt = 0; attempt < 100 && state_subscription->get_publisher_count() == 0;
       ++attempt)
  {
    executor->spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  for (int attempt = 0; attempt < 100 && reference_publisher->get_subscription_count() == 0;
       ++attempt)
  {
    executor->spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  auto step = [&]() {
    cm.read(time, period);
    const auto result = cm.update(time, period);
    cm.write(time, period);
    executor->spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    time = time + period;
    return result;
  };

  // 建立基准进入 Hold，然后显式启动。
  for (int i = 0; i < 5; ++i)
  {
    ASSERT_NE(step(), controller_interface::return_type::ERROR);
  }
  bool started = false;
  for (int attempt = 0; attempt < 20 && !started; ++attempt)
  {
    started = call_trigger(start_client, executor);
    if (!started)
    {
      step();
    }
  }
  ASSERT_TRUE(started);
  for (int i = 0; i < 100 && last_state.load() != 2; ++i)
  {
    ASSERT_NE(step(), controller_interface::return_type::ERROR);
    executor->spin_some();
  }
  ASSERT_EQ(last_state.load(), 2);  // Running

  // 缓慢移动参考，使命令历史形成可观测的非零速度。
  for (int cycle = 0; cycle < 60; ++cycle)
  {
    trajectory_msgs::msg::JointTrajectoryPoint reference;
    reference.positions.resize(kJoints.size(), 0.001 * static_cast<double>(cycle + 1));
    reference.velocities.resize(kJoints.size(), 0.0);
    reference_publisher->publish(reference);
    ASSERT_NE(step(), controller_interface::return_type::ERROR);
  }

  bool stop_requested = false;
  for (int attempt = 0; attempt < 20 && !stop_requested; ++attempt)
  {
    stop_requested = call_trigger(stop_client, executor);
    if (!stop_requested)
    {
      step();
    }
  }
  ASSERT_TRUE(stop_requested);

  // 停止必须跨多个 controller_manager 更新周期继续推进，最终进入 Hold。
  bool reached_hold = false;
  for (int cycle = 0; cycle < 300; ++cycle)
  {
    ASSERT_NE(step(), controller_interface::return_type::ERROR);
    if (last_state.load() == 1)
    {
      reached_hold = true;
      break;
    }
  }
  EXPECT_TRUE(reached_hold);
  EXPECT_GE(stopping_messages.load(), 2);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  std::vector<std::string> args;
  for (int i = 0; i < argc; ++i)
  {
    args.push_back(argv[i]);
  }
  args.push_back("--ros-args");
  args.push_back("-p");
  args.push_back("robot_description:=" + get_mock_urdf());
  std::vector<char *> custom_argv;
  for (const auto & arg : args)
  {
    custom_argv.push_back(const_cast<char *>(arg.c_str()));
  }
  rclcpp::init(static_cast<int>(custom_argv.size()), custom_argv.data());
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

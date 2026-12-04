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

// JTAC 最小假硬件验收：真实 controller_manager + 真实 Action client/server。
// 覆盖：正常完成、非零速度取消后的多周期停止、故障锁存与生命周期恢复。

#include <gmock/gmock.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "controller_manager/controller_manager.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "jtac_test_hardware_state.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace
{
using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
const std::string kControllerName = "jtac_integration";
const std::string kActionName = "/jtac_integration/follow_joint_trajectory";

std::string get_test_urdf()
{
  return R"(
<robot name="jtac_manager_integration">
  <link name="base_link"/>
  <link name="link1"/>
  <link name="link2"/>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.0" upper="3.0" effort="100.0" velocity="10.0"/>
  </joint>
  <joint name="joint2" type="revolute">
    <parent link="link1"/>
    <child link="link2"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.0" upper="3.0" effort="100.0" velocity="10.0"/>
  </joint>
  <ros2_control name="JtacSimSystem" type="system">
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
  </ros2_control>
</robot>
)";
}

class JtacManagerIntegrationTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    jtac_test_hardware::set_feedback_mode(jtac_test_hardware::FeedbackMode::Normal);
    jtac_test_hardware::set_following_deviation(0.0);
    jtac_test_hardware::set_velocity_bias(0.0);

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);
    manager_ = std::make_unique<controller_manager::ControllerManager>(
      std::make_unique<hardware_interface::ResourceManager>(get_test_urdf(), true, true),
      executor_, "jtac_integration_manager", "", options);
    manager_->set_parameter(
      {kControllerName + ".params_file",
        std::string(TEST_FILES_DIRECTORY) + "/test_manager_integration_params.yaml"});
    manager_->set_parameter(
      {kControllerName + ".type", "moon_jtac_controller/MoonJtacController"});

    controller_ = manager_->load_controller(kControllerName);
    ASSERT_NE(controller_, nullptr);
    ASSERT_EQ(
      manager_->configure_controller(kControllerName),
      controller_interface::return_type::OK);

    driver_node_ = std::make_shared<rclcpp::Node>("jtac_manager_test_driver");
    executor_->add_node(driver_node_);
    // 启动时间判定使用控制器节点时间；用系统时间作为基准，才能既发送
    // “立即启动”（stamp=0）目标，也发送可覆盖等待/过期/接管失败的时间戳目标。
    time_ = driver_node_->now();
    client_ = rclcpp_action::create_client<FollowJointTrajectory>(
      driver_node_, kActionName);
    status_subscription_ = driver_node_->create_subscription<std_msgs::msg::String>(
      "/jtac_integration/jtac_status",
      rclcpp::QoS(10).reliable(),
      [this](const std_msgs::msg::String::SharedPtr message) {
        if (message->data.find("\"state\":\"Fault\"") != std::string::npos)
        {
          fault_status_seen_.store(true);
        }
        if (message->data.find("\"phase\":\"stopping\"") != std::string::npos)
        {
          ++stopping_messages_;
        }
      });

    ASSERT_TRUE(switch_controller(true));
    for (int cycle = 0; cycle < 100 && !client_->action_server_is_ready(); ++cycle)
    {
      step();
    }
    ASSERT_TRUE(client_->action_server_is_ready());
    // 激活后至少一个周期用于发布接管快照。
    for (int cycle = 0; cycle < 5; ++cycle)
    {
      step();
    }
  }

  void TearDown() override
  {
    stop_executor_thread();
    jtac_test_hardware::set_feedback_mode(jtac_test_hardware::FeedbackMode::Normal);
    jtac_test_hardware::set_following_deviation(0.0);
    jtac_test_hardware::set_velocity_bias(0.0);
    client_.reset();
    status_subscription_.reset();
    driver_node_.reset();
    controller_.reset();
    manager_.reset();
    executor_.reset();
  }

  controller_interface::return_type step()
  {
    manager_->read(time_, period_);
    const auto result = manager_->update(time_, period_);
    manager_->write(time_, period_);
    // 非并发模式由测试线程轮询执行器；并发模式下执行器有自己的线程，
    // 结果发送/回调与 read→update→write 真正同时运行。
    if (!executor_running_.load(std::memory_order_acquire))
    {
      executor_->spin_some();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    time_ = time_ + period_;
    ++total_steps_;
    if (track_stop_feedback_)
    {
      const double speed = std::max(
        std::abs(jtac_test_hardware::simulated_velocity(0)),
        std::abs(jtac_test_hardware::simulated_velocity(1)));
      double previous = max_stop_hardware_velocity_.load();
      while (speed > previous &&
        !max_stop_hardware_velocity_.compare_exchange_weak(previous, speed))
      {
      }
    }
    return result;
  }

  /// 让执行器在独立线程持续运行；此时 step() 不再自行 spin_some，
  /// 覆盖“更新线程与非实时结果发送线程同时访问目标槽位”的交错。
  void start_executor_thread()
  {
    if (executor_running_.exchange(true, std::memory_order_acq_rel))
    {
      return;
    }
    executor_thread_ = std::thread(
      [this]() {
        while (executor_running_.load(std::memory_order_acquire))
        {
          executor_->spin_some(std::chrono::milliseconds(1));
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      });
  }

  void stop_executor_thread()
  {
    if (!executor_running_.exchange(false, std::memory_order_acq_rel))
    {
      return;
    }
    if (executor_thread_.joinable())
    {
      executor_thread_.join();
    }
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

  GoalHandle::SharedPtr send_goal(
    double start1, double start2, double delta1, double delta2,
    double duration_s = 2.0, double start_stamp_s = 0.0)
  {
    FollowJointTrajectory::Goal goal;
    goal.trajectory.joint_names = {"joint1", "joint2"};
    if (start_stamp_s > 0.0)
    {
      const int64_t stamp_ns =
        static_cast<int64_t>(std::llround(start_stamp_s * 1e9));
      goal.trajectory.header.stamp = rclcpp::Time(stamp_ns, RCL_ROS_TIME);
    }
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

  std::optional<GoalHandle::WrappedResult>
  wait_result(const GoalHandle::SharedPtr & handle, int max_steps, int * elapsed_steps = nullptr)
  {
    auto future = client_->async_get_result(handle);
    int steps = 0;
    for (; steps < max_steps; ++steps)
    {
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
      {
        break;
      }
      step();
    }
    if (elapsed_steps != nullptr)
    {
      *elapsed_steps = steps;
    }
    if (future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready)
    {
      return std::nullopt;
    }
    return future.get();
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

  double max_velocity_over(int steps)
  {
    double maximum = 0.0;
    for (int cycle = 0; cycle < steps; ++cycle)
    {
      step();
      maximum = std::max(
        maximum,
        std::max(
          std::abs(jtac_test_hardware::simulated_velocity(0)),
          std::abs(jtac_test_hardware::simulated_velocity(1))));
    }
    return maximum;
  }

  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread executor_thread_;
  std::atomic<bool> executor_running_{false};
  std::unique_ptr<controller_manager::ControllerManager> manager_;
  rclcpp::Node::SharedPtr driver_node_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_subscription_;
  controller_interface::ControllerInterfaceBaseSharedPtr controller_;
  std::atomic<bool> fault_status_seen_{false};
  std::atomic<double> max_stop_hardware_velocity_{0.0};
  std::atomic<bool> track_stop_feedback_{false};
  std::atomic<int> stopping_messages_{0};
  int total_steps_ = 0;
  rclcpp::Time time_{0, 0, RCL_ROS_TIME};
  const rclcpp::Duration period_ = rclcpp::Duration::from_seconds(0.01);
};

TEST_F(JtacManagerIntegrationTest, execute_cancel_stop_confirm_then_next_trajectory)
{
  // ① 管理器加载/激活后正常完成第一条轨迹。
  const double start1 = jtac_test_hardware::simulated_position(0);
  const double start2 = jtac_test_hardware::simulated_position(1);
  auto first_goal = send_goal(start1, start2, 0.6, 0.4);
  ASSERT_NE(first_goal, nullptr);
  auto first_result = wait_result(first_goal, 500);
  ASSERT_TRUE(first_result.has_value());
  EXPECT_EQ(first_result->code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_NE(first_result->result, nullptr);
  EXPECT_EQ(first_result->result->error_code, 0);
  EXPECT_NEAR(jtac_test_hardware::simulated_position(0), start1 + 0.6, 0.05);
  EXPECT_NEAR(jtac_test_hardware::simulated_position(1), start2 + 0.4, 0.05);

  // ② 非零速度执行 -> 取消 -> 多周期停止 -> 反馈确认 -> 取消结果。
  const double second_start1 = jtac_test_hardware::simulated_position(0);
  const double second_start2 = jtac_test_hardware::simulated_position(1);
  auto second_goal = send_goal(second_start1, second_start2, 0.8, 0.6);
  ASSERT_NE(second_goal, nullptr);
  const double moving_velocity = max_velocity_over(60);
  ASSERT_GT(moving_velocity, 0.01);
  const double velocity_at_cancel = std::max(
    std::abs(jtac_test_hardware::simulated_velocity(0)),
    std::abs(jtac_test_hardware::simulated_velocity(1)));
  EXPECT_GT(velocity_at_cancel, 0.01);

  stopping_messages_.store(0);
  max_stop_hardware_velocity_.store(0.0);
  const int steps_before_cancel = total_steps_;
  track_stop_feedback_.store(true);
  ASSERT_TRUE(cancel_goal(second_goal));
  auto cancel_result = wait_result(second_goal, 400);
  track_stop_feedback_.store(false);
  const int stop_steps_total = total_steps_ - steps_before_cancel;
  ASSERT_TRUE(cancel_result.has_value());
  EXPECT_EQ(cancel_result->code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_NE(cancel_result->result, nullptr);
  EXPECT_EQ(cancel_result->result->error_code, 0);
  // 停止必须跨多个控制周期；共享硬件状态来自真实反馈路径，停止窗口内
  // 速度确实非零，最终才衰减到零。不能靠常数零速度伪造停止。
  EXPECT_GT(stop_steps_total, 1);
  EXPECT_GT(max_stop_hardware_velocity_.load(), 0.01);
  EXPECT_GE(stopping_messages_.load(), 1);
  EXPECT_LT(
    std::abs(jtac_test_hardware::simulated_velocity(0)), 0.02);

  // 取消后下一条轨迹仍从当前实际位置开始并正常完成。
  const double third_start1 = jtac_test_hardware::simulated_position(0);
  const double third_start2 = jtac_test_hardware::simulated_position(1);
  auto third_goal = send_goal(third_start1, third_start2, 0.3, 0.2);
  ASSERT_NE(third_goal, nullptr);
  auto third_result = wait_result(third_goal, 500);
  ASSERT_TRUE(third_result.has_value());
  EXPECT_EQ(third_result->code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_NEAR(jtac_test_hardware::simulated_position(0), third_start1 + 0.3, 0.05);
}

TEST_F(JtacManagerIntegrationTest, stop_service_delivers_terminal_before_unload)
{
  bool stopped = false;
  auto exit_subscription = driver_node_->create_subscription<std_msgs::msg::String>(
    "/jtac_integration/exit_status", rclcpp::QoS(1).reliable().transient_local(),
    [&stopped](const std_msgs::msg::String::SharedPtr message) {
      stopped = message->data.find("\"phase\":\"stopped\"") != std::string::npos;
    });
  auto stop_client = driver_node_->create_client<std_srvs::srv::Trigger>(
    "/jtac_integration/request_stop_and_exit");
  ASSERT_TRUE(stop_client->wait_for_service(std::chrono::seconds(2)));
  auto goal = send_goal(
    jtac_test_hardware::simulated_position(0),
    jtac_test_hardware::simulated_position(1), 0.8, 0.6);
  ASSERT_NE(goal, nullptr);
  ASSERT_GT(max_velocity_over(60), 0.01);
  // 请求宿主停止，刻意不发送 Action Cancel。
  auto response = stop_client->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>());
  for (int cycle = 0; cycle < 500 &&
    response.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready; ++cycle)
  {
    step();
  }
  ASSERT_EQ(response.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
  ASSERT_TRUE(response.get()->success);
  auto result = wait_result(goal, 500);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result->result->error_code, -1014);  // PROJECT_DEACTIVATED
  EXPECT_NE(result->result->error_string.find("stop confirmed"), std::string::npos);
  for (int cycle = 0; cycle < 500 && !stopped; ++cycle)
  {
    step();
  }
  ASSERT_TRUE(stopped);
  EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(0)), 0.02);
  ASSERT_TRUE(switch_controller(false));
  // 管理器卸载等待 RT 控制器列表切换，测试仍需推进 read/update/write。
  std::atomic<bool> unloaded{false};
  auto unload_result = controller_interface::return_type::ERROR;
  std::thread unloader([&]() {
    unload_result = manager_->unload_controller(kControllerName);
    unloaded.store(true, std::memory_order_release);
  });
  while (!unloaded.load(std::memory_order_acquire))
  {
    step();
  }
  unloader.join();
  EXPECT_EQ(unload_result, controller_interface::return_type::OK);
}

TEST_F(JtacManagerIntegrationTest, fault_latches_then_lifecycle_recovery_runs_next_trajectory)
{
  const double start1 = jtac_test_hardware::simulated_position(0);
  const double start2 = jtac_test_hardware::simulated_position(1);
  auto goal = send_goal(start1, start2, 0.8, 0.6);
  ASSERT_NE(goal, nullptr);
  max_velocity_over(60);

  // 注入持续跟随偏差：控制器应触发受控停止；偏差使停止无法确认，最终锁存 Fault。
  jtac_test_hardware::set_following_deviation(0.08);
  jtac_test_hardware::set_feedback_mode(jtac_test_hardware::FeedbackMode::Deviation);
  auto fault_result = wait_result(goal, 500);
  ASSERT_TRUE(fault_result.has_value());
  EXPECT_EQ(fault_result->code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(fault_result->result, nullptr);
  EXPECT_EQ(fault_result->result->error_code, -1010);  // stop not confirmed
  EXPECT_NE(
    fault_result->result->error_string.find("stop not confirmed"),
    std::string::npos);
  EXPECT_TRUE(fault_status_seen_.load());

  // Fault 状态下新目标必须被拒绝。
  EXPECT_EQ(send_goal(start1, start2, 0.1, 0.1), nullptr);

  // 解除故障，再通过 controller_manager 的显式停用/激活流程恢复。
  jtac_test_hardware::set_following_deviation(0.0);
  jtac_test_hardware::set_feedback_mode(jtac_test_hardware::FeedbackMode::Normal);
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }
  ASSERT_TRUE(switch_controller(false));
  ASSERT_TRUE(switch_controller(true));
  for (int cycle = 0; cycle < 10; ++cycle)
  {
    step();
  }

  // 旧目标不得继续运行；新轨迹从恢复后的实际位置开始并能完成。
  const double recovered_start1 = jtac_test_hardware::simulated_position(0);
  const double recovered_start2 = jtac_test_hardware::simulated_position(1);
  auto next_goal = send_goal(recovered_start1, recovered_start2, 0.3, 0.2);
  ASSERT_NE(next_goal, nullptr);
  auto next_result = wait_result(next_goal, 500);
  ASSERT_TRUE(next_result.has_value());
  EXPECT_EQ(next_result->code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_NEAR(
    jtac_test_hardware::simulated_position(0), recovered_start1 + 0.3, 0.05);
}

TEST_F(JtacManagerIntegrationTest, pending_cancel_releases_slot_under_concurrent_delivery)
{
  // 执行器独立线程运行：结果发送/槽位回收与 read→update→write 同时发生。
  start_executor_thread();
  const double start1 = jtac_test_hardware::simulated_position(0);
  const double start2 = jtac_test_hardware::simulated_position(1);

  // 账本只有 8 个槽位。连续 9 个“接收后、启动前取消”的目标如果不能在
  // 结果发送后（且实时访问已退出时）立即回收，第 9 个将无法预留。
  for (int iteration = 0; iteration < 9; ++iteration)
  {
    auto goal = send_goal(
      start1, start2, 0.2, 0.2, 2.0, time_.seconds() + 5.0);
    ASSERT_NE(goal, nullptr) << "iteration " << iteration;
    // handle_accepted 与取消请求都在执行器线程；处理完之前取消会被拒绝。
    bool canceled = false;
    for (int attempt = 0; attempt < 200 && !canceled; ++attempt)
    {
      step();
      canceled = cancel_goal(goal);
    }
    ASSERT_TRUE(canceled) << "iteration " << iteration;
    auto result = wait_result(goal, 300);
    ASSERT_TRUE(result.has_value()) << "iteration " << iteration;
    EXPECT_EQ(result->code, rclcpp_action::ResultCode::CANCELED);
    ASSERT_NE(result->result, nullptr);
    EXPECT_EQ(result->result->error_code, 0);
    // 启动前取消不产生任何运动。
    EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(0)), 0.02);
    EXPECT_NEAR(jtac_test_hardware::simulated_position(0), start1, 0.02);
  }

  // 槽位回收后仍能正常接收并完成下一条轨迹。
  const double resume1 = jtac_test_hardware::simulated_position(0);
  const double resume2 = jtac_test_hardware::simulated_position(1);
  auto goal = send_goal(resume1, resume2, 0.2, 0.1);
  ASSERT_NE(goal, nullptr);
  auto result = wait_result(goal, 500);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_NEAR(jtac_test_hardware::simulated_position(0), resume1 + 0.2, 0.05);
  stop_executor_thread();
}

TEST_F(JtacManagerIntegrationTest, expired_pending_goal_aborts_and_reuses_slot)
{
  start_executor_thread();
  const double start1 = jtac_test_hardware::simulated_position(0);
  const double start2 = jtac_test_hardware::simulated_position(1);
  const double stamp = time_.seconds() + 2.0;

  auto goal = send_goal(start1, start2, 0.2, 0.2, 2.0, stamp);
  ASSERT_NE(goal, nullptr);
  // 目标已被接收但尚未到启动时刻；让 handle_accepted 完成入账。
  for (int cycle = 0; cycle < 5; ++cycle)
  {
    step();
  }
  // 直接跳到启动时刻之后超过允许迟到窗口：更新线程按过期目标拒绝，
  // 不截去轨迹前半段。
  time_ = rclcpp::Time(
    static_cast<int64_t>(std::llround((stamp + 0.5) * 1e9)), RCL_ROS_TIME);
  auto result = wait_result(goal, 300);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(result->result, nullptr);
  EXPECT_NE(result->result->error_code, 0);
  EXPECT_LT(std::abs(jtac_test_hardware::simulated_velocity(0)), 0.02);

  // 过期目标的结果发送后槽位仍可复用。
  const double resume1 = jtac_test_hardware::simulated_position(0);
  const double resume2 = jtac_test_hardware::simulated_position(1);
  auto next = send_goal(resume1, resume2, 0.2, 0.1);
  ASSERT_NE(next, nullptr);
  auto next_result = wait_result(next, 500);
  ASSERT_TRUE(next_result.has_value());
  EXPECT_EQ(next_result->code, rclcpp_action::ResultCode::SUCCEEDED);
  stop_executor_thread();
}

TEST_F(JtacManagerIntegrationTest, takeover_rejection_under_concurrent_delivery_reuses_slot)
{
  start_executor_thread();
  const double start1 = jtac_test_hardware::simulated_position(0);
  const double start2 = jtac_test_hardware::simulated_position(1);

  // 目标已接收（接收时静止快照有效），但在接管前实际速度变为非零：
  // 接管检查必须拒绝，不能按静止起点直接启动。
  auto goal = send_goal(
    start1, start2, 0.6, 0.4, 2.0, time_.seconds() + 1.0);
  ASSERT_NE(goal, nullptr);
  jtac_test_hardware::set_velocity_bias(0.5);
  auto result = wait_result(goal, 300);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(result->result, nullptr);
  EXPECT_EQ(
    result->result->error_code,
    FollowJointTrajectory::Result::INVALID_GOAL);
  EXPECT_NE(
    result->result->error_string.find("StartRejected"), std::string::npos);
  // 速度偏置仍叠加在反馈上，不能用它判断运动；按命令/位置确认没有启动。
  EXPECT_NEAR(jtac_test_hardware::simulated_position(0), start1, 0.02);
  EXPECT_NEAR(jtac_test_hardware::simulated_position(1), start2, 0.02);

  // 解除速度偏置后重新确认静止，再发送下一条轨迹。
  jtac_test_hardware::set_velocity_bias(0.0);
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }
  const double resume1 = jtac_test_hardware::simulated_position(0);
  const double resume2 = jtac_test_hardware::simulated_position(1);
  auto next = send_goal(resume1, resume2, 0.3, 0.2);
  ASSERT_NE(next, nullptr);
  auto next_result = wait_result(next, 500);
  ASSERT_TRUE(next_result.has_value());
  EXPECT_EQ(next_result->code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_NEAR(jtac_test_hardware::simulated_position(0), resume1 + 0.3, 0.05);
  stop_executor_thread();
}

TEST_F(JtacManagerIntegrationTest, hardware_read_error_never_reports_successful_stop)
{
  const double start1 = jtac_test_hardware::simulated_position(0);
  const double start2 = jtac_test_hardware::simulated_position(1);
  auto goal = send_goal(start1, start2, 0.8, 0.6);
  ASSERT_NE(goal, nullptr);
  max_velocity_over(40);

  // 驱动反馈掉线：read() 返回 ERROR，状态接口不再更新。
  jtac_test_hardware::set_feedback_mode(
    jtac_test_hardware::FeedbackMode::ReadError);
  for (int cycle = 0; cycle < 20; ++cycle)
  {
    step();
  }

  // 恢复 read 只是为了让生命周期切换本身可执行；控制器只能看到不再更新的
  // 旧状态，不能据此宣称已减速。直接触发控制器停用，结果必须是
  // “停止未确认”，而不是 SUCCEEDED。
  jtac_test_hardware::set_feedback_mode(
    jtac_test_hardware::FeedbackMode::Normal);
  const auto transition = controller_->get_node()->deactivate();
  ASSERT_EQ(
    transition.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  auto result_future = client_->async_get_result(goal);
  for (int cycle = 0; cycle < 500 &&
    result_future.wait_for(std::chrono::milliseconds(0)) !=
    std::future_status::ready; ++cycle)
  {
    executor_->spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_EQ(
    result_future.wait_for(std::chrono::milliseconds(0)),
    std::future_status::ready);
  const auto result = result_future.get();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(result.result, nullptr);
  EXPECT_NE(result.result->error_code, 0);
  EXPECT_EQ(
    result.result->error_code,
    -1014);  // PROJECT_DEACTIVATED，stop_unconfirmed
  EXPECT_NE(
    result.result->error_string.find("stop not confirmed"),
    std::string::npos);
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

// 安装消费者：只通过 find_package(MoonJtac CONFIG REQUIRED) 使用核心。
#include <iostream>
#include <vector>

#include "moon_jtac_controller/jtac_core.hpp"
#include "moon_jtac_controller/types/jtac_configuration.hpp"

int main()
{
  moon_jtac_controller::JtacConfigurationInput input;
  input.joints = {"joint_1"};
  input.command_interfaces = {"position"};
  input.state_interfaces = {"position"};
  input.action_name = "follow_joint_trajectory";
  input.enable_admittance = false;
  input.admittance_parameters_external = false;
  input.max_trajectory_points = 10;
  input.max_trajectory_duration = 10.0;
  input.control_period_min = 0.0;
  input.control_period_max = 0.0;
  input.goal_completion_timeout = 1.0;
  input.stop_settle_duration = 0.0;
  input.stop_timeout = 1.0;

  moon_jtac_controller::JtacConfiguration configuration;
  moon_jtac_controller::ConfigurationError error;
  if (!moon_jtac_controller::build_jtac_configuration(
        input, configuration, error))
  {
    std::cerr << "configuration failed: " << error.field << ": " << error.reason
              << std::endl;
    return 1;
  }

  moon_jtac_controller::JtacCore core;
  if (!core.configure(configuration).ok())
  {
    std::cerr << "core configure failed" << std::endl;
    return 2;
  }
  std::cout << "installed core consumer ok: " << core.joint_names_.size()
            << " joint(s)" << std::endl;
  return 0;
}

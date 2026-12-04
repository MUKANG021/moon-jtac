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

#include "moon_jtac_controller/configuration_adapter_ros.hpp"

namespace moon_jtac_controller
{
JtacConfigurationInput configuration_input_from_params(
  const Params & jtac, const admittance_controller::Params * admittance,
  const ParameterVersions & versions, const std::string & model_digest,
  bool admittance_parameters_external)
{
  JtacConfigurationInput input;
  input.joints = jtac.joints;
  input.command_interfaces = jtac.command_interfaces;
  input.state_interfaces = jtac.state_interfaces;
  input.action_name = jtac.action_name;
  input.enable_admittance = jtac.enable_admittance;
  input.fixed_configuration = jtac.fixed_configuration;
  input.alpha = jtac.alpha;

  input.position_min = jtac.position_min;
  input.position_max = jtac.position_max;
  input.max_velocity = jtac.max_velocity;
  input.max_acceleration = jtac.max_acceleration;
  input.max_trajectory_points = jtac.max_trajectory_points;
  input.max_trajectory_duration = jtac.max_trajectory_duration;
  input.endpoint_velocity_tolerance = jtac.endpoint_velocity_tolerance;

  input.start_position_tolerance = jtac.start_position_tolerance;
  input.start_velocity_tolerance = jtac.start_velocity_tolerance;
  input.goal_start_lateness_tolerance = jtac.goal_start_lateness_tolerance;
  input.control_period_min = jtac.control_period.min;
  input.control_period_max = jtac.control_period.max;
  input.goal_completion_timeout = jtac.goal_completion_timeout;
  input.feedback_rate_hz = jtac.feedback_rate_hz;
  input.diagnostic_rate_hz = jtac.diagnostic_rate_hz;

  input.default_path_position_tolerance =
    jtac.default_path_position_tolerance;
  input.default_path_position_tolerance_per_joint =
    jtac.default_path_position_tolerance_per_joint;
  input.default_goal_position_tolerance =
    jtac.default_goal_position_tolerance;
  input.default_goal_position_tolerance_per_joint =
    jtac.default_goal_position_tolerance_per_joint;
  input.default_goal_velocity_tolerance =
    jtac.default_goal_velocity_tolerance;
  input.default_goal_velocity_tolerance_per_joint =
    jtac.default_goal_velocity_tolerance_per_joint;
  input.following_position_tolerance =
    jtac.following_position_tolerance;
  input.following_position_tolerance_per_joint =
    jtac.following_position_tolerance_per_joint;
  input.completion_position_tolerance =
    jtac.completion_position_tolerance;
  input.completion_position_tolerance_per_joint =
    jtac.completion_position_tolerance_per_joint;
  input.completion_velocity_tolerance =
    jtac.completion_velocity_tolerance;
  input.completion_velocity_tolerance_per_joint =
    jtac.completion_velocity_tolerance_per_joint;

  input.stop_deceleration = jtac.stop.stop_deceleration;
  input.stopped_velocity_tolerance = jtac.stop.stopped_velocity_tolerance;
  input.stop_position_tolerance = jtac.stop.stop_position_tolerance;
  input.stop_following_error = jtac.stop.stop_following_error;
  input.stop_position_margin = jtac.stop.stop_position_margin;
  input.stop_settle_duration = jtac.stop.stop_settle_duration;
  input.stop_timeout = jtac.stop.stop_timeout;

  input.ft_freshness_max_age = jtac.ft_freshness_max_age;
  input.force_exit_enabled = jtac.force_exit.enabled;
  input.force_exit_max_force = jtac.force_exit.max_force;
  input.force_exit_max_torque = jtac.force_exit.max_torque;

  if (admittance != nullptr)
  {
    input.admittance_selected_axes = admittance->admittance.selected_axes;
    input.admittance_mass = admittance->admittance.mass;
    input.admittance_damping_ratio = admittance->admittance.damping_ratio;
    input.admittance_stiffness = admittance->admittance.stiffness;
    input.admittance_joint_damping = admittance->admittance.joint_damping;

    input.position_offset_limit_enabled =
      admittance->admittance.enable_joint_position_offset_limit;
    input.max_joint_position_offset =
      admittance->admittance.max_joint_position_offset;
    input.max_joint_position_offset_array =
      admittance->admittance.max_joint_position_offset_array;
    input.velocity_offset_limit_enabled =
      admittance->admittance.enable_joint_velocity_offset_limit;
    input.max_joint_velocity_offset =
      admittance->admittance.max_joint_velocity_offset;
    input.max_joint_velocity_offset_array =
      admittance->admittance.max_joint_velocity_offset_array;
    input.acceleration_offset_limit_enabled =
      admittance->admittance.enable_joint_acceleration_offset_limit;
    input.max_joint_acceleration_offset =
      admittance->admittance.max_joint_acceleration_offset;
    input.max_joint_acceleration_offset_array =
      admittance->admittance.max_joint_acceleration_offset_array;
    input.position_step_limit_enabled =
      admittance->admittance.enable_joint_position_step_limit;
    input.max_joint_position_step = admittance->admittance.max_joint_position_step;
    input.max_joint_position_step_array =
      admittance->admittance.max_joint_position_step_array;
    input.velocity_step_limit_enabled =
      admittance->admittance.enable_joint_velocity_step_limit;
    input.max_joint_velocity_step = admittance->admittance.max_joint_velocity_step;
    input.max_joint_velocity_step_array =
      admittance->admittance.max_joint_velocity_step_array;

    input.admittance_position_limit_enabled =
      admittance->admittance.enable_joint_position_limit;
    input.admittance_velocity_limit_enabled =
      admittance->admittance.enable_joint_velocity_limit;
    input.admittance_acceleration_limit_enabled =
      admittance->admittance.enable_joint_acceleration_limit;
    input.admittance_position_margin = admittance->admittance.joint_position_margin;
    input.admittance_max_velocity = admittance->admittance.max_joint_velocity;
    input.admittance_max_acceleration =
      admittance->admittance.max_joint_acceleration;

    input.kinematics_plugin_package = admittance->kinematics.plugin_package;
    input.kinematics_plugin_name = admittance->kinematics.plugin_name;
    input.kinematics_base_frame = admittance->kinematics.base;
    input.kinematics_tip_frame = admittance->kinematics.tip;
    input.ft_frame = admittance->ft_sensor.frame.id;
    input.control_frame = admittance->control.frame.id;
    input.world_frame = admittance->fixed_world_frame.frame.id;
    input.cog_frame = admittance->gravity_compensation.frame.id;
    input.kinematics_alpha = jtac.alpha;
    input.cog_position = admittance->gravity_compensation.CoG.pos;
    input.cog_force = admittance->gravity_compensation.CoG.force;
  }
  input.model_digest = model_digest;
  input.admittance_parameters_external = admittance_parameters_external;
  input.versions = versions;
  return input;
}

bool load_jtac_configuration(
  const Params & jtac, const admittance_controller::Params * admittance,
  const ParameterVersions & versions, JtacConfiguration & configuration,
  ConfigurationError & error, const std::string & model_digest,
  bool admittance_parameters_external)
{
  const JtacConfigurationInput input = configuration_input_from_params(
    jtac, admittance, versions, model_digest, admittance_parameters_external);
  return build_jtac_configuration(input, configuration, error);
}

}  // namespace moon_jtac_controller

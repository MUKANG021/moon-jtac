// 安装消费者：只链接 MoonJtac::admittance，复用纯导纳模块。
#include <iostream>

#include <Eigen/Core>

#include "admittance_controller/admittance_core.hpp"

namespace
{
class ZeroKinematics final : public admittance_controller::DifferentialKinematics
{
public:
  bool cartesian_to_joint(
    const Eigen::VectorXd & joint_positions,
    const admittance_controller::Vector6d & /*cartesian_deltas*/,
    Eigen::VectorXd & joint_deltas) override
  {
    joint_deltas.setZero(joint_positions.size());
    return true;
  }

  bool joint_to_cartesian(
    const Eigen::VectorXd & /*joint_positions*/,
    const Eigen::VectorXd & /*joint_deltas*/,
    admittance_controller::Vector6d & cartesian_deltas) override
  {
    cartesian_deltas.setZero();
    return true;
  }
};
}  // namespace

int main()
{
  admittance_controller::AdmittanceParameters parameters;
  parameters.mass_inv.setOnes();
  parameters.selected_axes.setOnes();

  admittance_controller::AdmittanceInput input;
  input.current_joint_positions = Eigen::VectorXd::Zero(6);
  input.reference_ft_transform.setIdentity();
  input.current_ft_transform.setIdentity();
  input.rot_base_control.setIdentity();
  input.wrench_base.setZero();

  admittance_controller::AdmittanceMemory previous(6);
  admittance_controller::AdmittanceMemory next(6);
  admittance_controller::AdmittanceOutput output(6);
  admittance_controller::AdmittanceWorkspace workspace(6);
  ZeroKinematics kinematics;

  const auto status = admittance_controller::AdmittanceCore::step(
    parameters, input, previous, kinematics, 0.01, next, output, workspace);
  if (status != admittance_controller::CoreStatus::Ok)
  {
    std::cerr << "admittance step failed: " << static_cast<int>(status)
              << std::endl;
    return 1;
  }
  std::cout << "installed admittance consumer ok" << std::endl;
  return 0;
}

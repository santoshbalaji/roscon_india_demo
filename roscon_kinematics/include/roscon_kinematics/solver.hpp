#pragma once
#include "roscon_kinematics/kinematics.hpp"

// IPOPT-only API. Kept at this path for existing planner clients.
namespace roscon_kinematics
{
// This smooth equality is equivalent to a lower bound on all singular values:
// J_scaled J_scaled^T - sigma_safe^2 I = L L^T.
// L is lower triangular, adding 21 variables and 21 equality constraints.
Eigen::Matrix<double, 6, 6> unpack_factor(const Eigen::VectorXd & x, int dof);
Eigen::VectorXd factor_residual(
  const Eigen::MatrixXd & jacobian,
  const Eigen::Matrix<double, 6, 6> & factor,
  double minimum_singular_value);
Result solve(
  const Robot & robot, const Target & target, const Eigen::VectorXd & seed,
  const Settings & settings);
} // namespace roscon_kinematics

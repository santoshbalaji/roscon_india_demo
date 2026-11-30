#include "roscon_kinematics/mdn_solver.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace roscon_kinematics
{
namespace
{
// KDL's geometric Jacobian and this rotation error both use the base frame.
Eigen::Matrix<double, 6, 1> pose_error(
  const Target & target, const Target & actual,
  double length)
{
  Eigen::Matrix<double, 6, 1> error;
  const Eigen::AngleAxisd rotation(target.rotation * actual.rotation.transpose());
  error.head<3>() = (target.position - actual.position) / length;
  error.tail<3>() = rotation.angle() * rotation.axis();
  return error;
}
} // namespace

Result refine(
  const Robot & robot, const Target & target, const Eigen::VectorXd & seed,
  const Settings & settings)
{
  if (seed.size() != robot.lower.size() || !seed.allFinite() ||
    (seed.array() < robot.lower.array()).any() ||
    (seed.array() > robot.upper.array()).any() ||
    !target.position.allFinite() || !target.rotation.allFinite() ||
    (target.rotation.transpose() * target.rotation - Eigen::Matrix3d::Identity()).norm() > 1e-6 ||
    std::abs(target.rotation.determinant() - 1.0) > 1e-6 ||
    !std::isfinite(settings.characteristic_length) || settings.characteristic_length <= 0 ||
    !std::isfinite(settings.position_tolerance) || settings.position_tolerance <= 0 ||
    !std::isfinite(settings.orientation_tolerance) || settings.orientation_tolerance <= 0 ||
    !std::isfinite(settings.minimum_singular_value) || settings.minimum_singular_value < 0 ||
    settings.max_iterations <= 0)
  {
    throw std::runtime_error("Invalid MDN correction input");
  }
  Eigen::VectorXd q = seed;
  const double length = settings.characteristic_length;
  // A fixed budget keeps a poor proposal from spending IPOPT-scale time in search.
  for (int iteration = 0; iteration < std::min(settings.max_iterations, 80); ++iteration) {
    const auto error = pose_error(target, robot.pose(q), length);
    if (error.head<3>().norm() * length <= settings.position_tolerance &&
      error.tail<3>().norm() <= settings.orientation_tolerance) {break;}
    const Eigen::MatrixXd jacobian = robot.jacobian(q, length);
    Eigen::Matrix<double, 6, 6> normal = jacobian * jacobian.transpose();
    normal.diagonal().array() += 1e-4; // Damping stabilizes steps near singularities.
    Eigen::VectorXd step = jacobian.transpose() * normal.ldlt().solve(error);
    if (!step.allFinite()) {break;}
    double scale = 1.0;
    for (int joint = 0; joint < step.size(); ++joint) {
      const double limit = robot.prismatic[joint] ? 0.05 : 0.25;
      scale = std::max(scale, std::abs(step[joint]) / limit);
    }
    step /= scale;
    bool improved = false;
    // Accept only a lower pose error, and never leave the robot's joint limits.
    for (int trial = 0; trial < 6; ++trial) {
      const Eigen::VectorXd candidate = (q + step).cwiseMax(robot.lower).cwiseMin(robot.upper);
      if (pose_error(target, robot.pose(candidate), length).squaredNorm() < error.squaredNorm()) {
        q = candidate;
        improved = true;
        break;
      }
      step *= 0.5;
    }
    if (!improved) {break;}
  }
  // Pose convergence alone is insufficient: retain the shared singularity screening.
  return evaluate(robot, target, q, settings);
}
} // namespace roscon_kinematics

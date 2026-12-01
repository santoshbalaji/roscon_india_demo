#include "roscon_planner/dual_planner.hpp"
#include "roscon_planner/joint_sampling.hpp"
#include <roscon_kinematics/multi_seed.hpp>
#include <Eigen/SVD>
#include <algorithm>
#include <chrono>

namespace roscon_planner
{
DualPlanner::DualPlanner(
  const std::string & arm_xml, const std::string & cell_xml,
  const std::string & environment, const roscon_kinematics::Settings & ik,
  const PointToPointSettings & point, const SurfaceSettings & surface,
  const std::string & tip)
: robot_(arm_xml, "base_link", tip, ik.joint_margin), ik_(ik), point_(point),
  surface_(surface), scene_(cell_xml, environment, 0.06, point.collision_device)
{
  if (robot_.names.size() != 6 || scene_.frame() != "world") {
    throw std::runtime_error("DualPlanner requires two six-joint IRB1300 arms rooted at world");
  }
  lower.resize(12);
  upper.resize(12);
  for (int arm = 0; arm < 2; ++arm) {
    lower.segment(6 * arm, 6) = robot_.lower;
    upper.segment(6 * arm, 6) = robot_.upper;
    for (const auto & name : robot_.names) {
      names.push_back("robot_" + std::to_string(arm + 1) + "_" + name);
    }
  }
}

roscon_kinematics::Result DualPlanner::solveIk(
  const roscon_kinematics::Target & target, const Eigen::VectorXd & seed, bool tracking) const
{
  return ik_solver_ ? ik_solver_(target, seed, tracking) :
    roscon_kinematics::solve(robot_, target, seed, ik_);
}

bool DualPlanner::validState(
  const Eigen::VectorXd & q, const std::string & backend,
  std::string & reason)
{
  if (!StateValidator::knownBackend(backend) || q.size() != 12 || !q.allFinite()) {
    reason = "Expected 12 finite joints and fcl, spheres or sdf";
    return false;
  }
  if ((q.array() < lower.array()).any() || (q.array() > upper.array()).any()) {
    reason = "Joint limit exceeded";
    return false;
  }
  for (int arm = 0; arm < 2; ++arm) {
    const double sigma = robot_.jacobian(q.segment(arm * 6, 6), ik_.characteristic_length)
      .jacobiSvd().singularValues().minCoeff();
    if (!std::isfinite(sigma) || sigma < ik_.minimum_singular_value) {
      reason = "Robot " + std::to_string(arm + 1) + " singularity margin violated";
      return false;
    }
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  const auto report = scene_.check(names, std::vector<double>(q.data(), q.data() + 12), backend);
  if (!report.collision_free()) {
    reason = report.pairs.empty() ? "Collision" : report.pairs.front();
    return false;
  }
  return true;
}

Validation DualPlanner::validate(const Path & path, const std::string & backend)
{
  return validatePath(path, std::min(point_.joint_step, surface_.validation_joint_step),
           [&](const Eigen::VectorXd & q, std::string & why) {return validState(q, backend, why);});
}

PointToPointResult DualPlanner::plan(
  const Eigen::VectorXd & start, const PosePair & targets,
  const std::string & backend, const std::string & algorithm, const std::string & optimizer)
{
  PointToPointResult result;
  const auto goal_begin = std::chrono::steady_clock::now();
  if (!PointToPointPlanner::knownAlgorithm(algorithm) ||
    !PointToPointPlanner::knownOptimizer(optimizer)) {
    result.message = "Unknown OMPL planner or optimizer";
    return result;
  }
  if (!validState(start, backend, result.message)) {return result;}
  std::array<Path, 2> arm_goals;
  for (int arm = 0; arm < 2; ++arm) {
    const auto & target = targets[arm];
    if (!target.position.allFinite() || !target.rotation.allFinite() ||
      !(target.rotation.transpose() * target.rotation).isApprox(Eigen::Matrix3d::Identity(),
        1e-6) ||
      std::abs(target.rotation.determinant() - 1.0) > 1e-6)
    {
      result.message = "Invalid target pose";
      return result;
    }
    // Try the current branch first, then a bounded set of global seeds.
    const Path seeds = ik_solver_ ? Path{start.segment(arm * 6, 6)} :
      roscon_kinematics::predefined_seeds(robot_, start.segment(arm * 6, 6));
    for (const auto & seed : seeds)
    {
      const auto solved = solveIk(target, seed, false);
      if (!solved.accepted || !solved.target_reached) {continue;}
      const bool duplicate = std::any_of(arm_goals[arm].begin(), arm_goals[arm].end(),
          [&](const auto & q) {return roscon_kinematics::same_configuration(q, solved.joints);});
      if (!duplicate) {arm_goals[arm].push_back(solved.joints);}
      if (arm_goals[arm].size() == 3) {break;}
    }
  }
  Path goals;
  for (const auto & first : arm_goals[0]) {
    for (const auto & second : arm_goals[1]) {
      Eigen::VectorXd q(12);
      q << first, second;
      std::string reason;
      if (validState(q, backend, reason)) {goals.push_back(q);}
    }
  }
  result.goal_ik_seconds = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - goal_begin).count();
  if (goals.empty()) {
    result.message = "No jointly collision-free IK goal pair found";
    return result;
  }
  std::sort(goals.begin(), goals.end(), [&](const auto & a, const auto & b) {
      return (a - start).squaredNorm() < (b - start).squaredNorm();
    });
  const double goal_seconds = result.goal_ik_seconds;
  result = sampleJointPath(start, goals, lower, upper,
      [&](const Eigen::VectorXd & q, std::string & why) {return validState(q, backend, why);},
      [&](const Eigen::VectorXd & q) {
        const std::lock_guard<std::mutex> lock(mutex_);
        return scene_.clearance(names, std::vector<double>(q.data(), q.data() + 12), backend);
    }, point_, algorithm, optimizer);
  result.goal_ik_seconds = goal_seconds;
  if (result.success) {result.message = "Coordinated 12-DOF; " + result.message;}
  return result;
}
} // namespace roscon_planner

#include "roscon_planner/joint_sampling.hpp"
#include "roscon_planner/point_to_point_planner.hpp"
#include <algorithm>
#include <cmath>
#include <roscon_kinematics/multi_seed.hpp>
#include <stdexcept>

namespace roscon_planner
{
PointToPointPlanner::PointToPointPlanner(
  const std::string & xml, const std::string & environment, const std::string & base,
  const std::string & tip, const roscon_kinematics::Settings & ik_settings,
  const PointToPointSettings & settings)
: ik_settings_(ik_settings), settings_(settings),
  validator_(xml, environment, base, tip, ik_settings, settings.collision_device)
{
  if (settings_.chomp_iterations < 1 || settings_.chomp_iterations > 30 ||
    !std::isfinite(settings_.clearance_margin) || settings_.clearance_margin <= 0.0 ||
    settings_.clearance_margin > 0.3 || !std::isfinite(settings_.joint_step) ||
    settings_.joint_step < 0.001 || settings_.joint_step > 0.1 ||
    !std::isfinite(settings_.planning_seconds) || settings_.planning_seconds <= 0.0 ||
    settings_.planning_seconds > 30.0 || settings_.stomp_iterations < 1 ||
    settings_.stomp_iterations > 100 || settings_.stomp_rollouts < 2 ||
    settings_.stomp_rollouts > 30 || !std::isfinite(settings_.noise_stddev) ||
    settings_.noise_stddev <= 0.0 || settings_.noise_stddev > 0.5)
  {
    throw std::runtime_error("Invalid planner settings");
  }
}
bool PointToPointPlanner::knownAlgorithm(const std::string & algorithm)
{
  return algorithm == "rrt_connect" || algorithm == "rrt_star" || algorithm == "prm";
}
bool PointToPointPlanner::knownOptimizer(const std::string & optimizer)
{
  return optimizer == "none" || optimizer == "stomp" || optimizer == "chomp";
}
Validation PointToPointPlanner::validate(const Path & path, const std::string & backend)
{
  return validatePath(path, settings_.joint_step,
           [&](const Eigen::VectorXd & q, std::string & reason) {
             return validState(q, backend, reason);
                      });
}
Path PointToPointPlanner::findGoalConfigurations(
  const Eigen::VectorXd & start,
  const roscon_kinematics::Target & target,
  const std::string & backend)
{
  std::string reason;
  // Nearby seeds help retain the current wrist/elbow branch. Global seeds
  // alone can find only a disconnected branch even for a reachable target.
  Path seeds{start};
  for (double offset : {-0.5, 0.5, -1.0, 1.0}) {
    for (Eigen::Index joint = 0; joint < start.size(); ++joint) {
      Eigen::VectorXd seed = start;
      seed[joint] += offset;
      if (seed[joint] >= robot().lower[joint] && seed[joint] <= robot().upper[joint]) {
        seeds.push_back(seed);
      }
    }
  }
  const auto global_seeds = roscon_kinematics::predefined_seeds(robot(), start);
  seeds.insert(seeds.end(), global_seeds.begin() + 1, global_seeds.end());
  Path goals;
  for (const auto & seed : seeds) {
    const auto solution = roscon_kinematics::solve(robot(), target, seed, ik_settings_);
    if (!solution.accepted || !solution.target_reached ||
      !validState(solution.joints, backend, reason))
    {
      continue;
    }
    bool duplicate = false;
    for (const auto & existing : goals) {
      if (roscon_kinematics::same_configuration(existing, solution.joints)) {
        duplicate = true;
        break;
      }
    }
    if (!duplicate) {
      goals.push_back(solution.joints);
    }
  }
  // Try nearby IK branches first. A wrist-flipped goal may be in a different
  // connected component when the singularity margin is enforced.
  std::sort(goals.begin(), goals.end(), [&](const Eigen::VectorXd & a, const Eigen::VectorXd & b) {
      return (a - start).squaredNorm() < (b - start).squaredNorm();
  });
  return goals;
}

PointToPointResult PointToPointPlanner::plan(
  const Eigen::VectorXd & start, const roscon_kinematics::Target & target,
  const std::string & backend, const std::string & algorithm,
  const std::string & optimizer)
{
  PointToPointResult result;
  if (!knownAlgorithm(algorithm) || !knownOptimizer(optimizer)) {
    result.message = "Unknown OMPL planner or optimizer";
    return result;
  }
  std::string reason;
  if (!validState(start, backend, reason)) {
    result.message = "Invalid start: " + reason;
    return result;
  }
  if (!target.position.allFinite() || !target.rotation.allFinite() ||
    !(target.rotation.transpose() * target.rotation)
    .isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
    std::abs(target.rotation.determinant() - 1.0) > 1e-6)
  {
    result.message = "Invalid target pose";
    return result;
  }
  const Path goals = findGoalConfigurations(start, target, backend);
  if (goals.empty()) {
    result.message = "No collision-free IK goal found for this pose";
    return result;
  }
  result = sampleJointPath(start, goals, robot().lower, robot().upper,
      [&](const Eigen::VectorXd & q, std::string & why) {return validState(q, backend, why);},
      [&](const Eigen::VectorXd & q) {return validator_.clearance(q, backend);},
    settings_, algorithm, optimizer);
  if (!result.success) {return result;}
  const auto achieved = robot().pose(result.path.back());
  if ((achieved.position - target.position).norm() > ik_settings_.position_tolerance ||
    Eigen::AngleAxisd(target.rotation.transpose() * achieved.rotation).angle() >
    ik_settings_.orientation_tolerance)
  {
    result.path.clear();
    result.success = false;
    result.message = "Final endpoint failed pose tolerance";
    return result;
  }
  result.success = true;
  result.message += "; " + backend;
  return result;
}
} // namespace roscon_planner

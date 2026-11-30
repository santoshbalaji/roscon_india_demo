#include "roscon_planner/validation.hpp"
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace roscon_planner
{
Validation validatePath(const Path & path, double joint_step, const StateCheck & check)
{
  Validation result;
  if (path.size() < 2 || path.size() > 10000 || !std::isfinite(joint_step) || joint_step <= 0.0) {
    result.message = "Need 2..10000 path points and a positive finite validation step";
    return result;
  }
  const auto dimensions = path.front().size();
  for (const auto & q : path) {
    if (dimensions == 0 || q.size() != dimensions || !q.allFinite()) {
      result.message = "Path contains inconsistent or nonfinite joint positions";
      return result;
    }
  }
  for (size_t edge = 1; edge < path.size(); ++edge) {
    const double delta = (path[edge] - path[edge - 1]).cwiseAbs().maxCoeff();
    const double required_steps = std::max(1.0, std::ceil(delta / joint_step));
    if (required_steps > 100000 || result.checked_states + required_steps > 1000000) {
      result.message = "Path exceeds validation sample limit";
      return result;
    }
    const size_t steps = static_cast<size_t>(required_steps);
    for (size_t i = (edge == 1 ? 0 : 1); i <= steps; ++i) {
      const double fraction = static_cast<double>(i) / steps;
      const Eigen::VectorXd q = (1.0 - fraction) * path[edge - 1] + fraction * path[edge];
      std::string reason;
      ++result.checked_states;
      if (!check(q, reason)) {
        result.message =
          "Edge " + std::to_string(edge - 1) + ", sample " + std::to_string(i) + ": " + reason;
        return result;
      }
    }
  }
  result.valid = true;
  result.message = "Valid: " + std::to_string(result.checked_states) + " sampled states";
  return result;
}

StateValidator::StateValidator(
  const std::string & xml, const std::string & environment,
  const std::string & base, const std::string & tip,
  const roscon_kinematics::Settings & settings,
  const std::string & device)
: ik_settings_(settings), robot_(xml, base, tip, settings.joint_margin),
  scene_(xml, environment, 0.06, device)
{
  if (base != scene_.frame()) {
    throw std::runtime_error("PointToPointPlanner base must equal the URDF root/environment frame");
  }
}
bool StateValidator::knownBackend(const std::string & backend)
{
  return backend == "fcl" || backend == "spheres" || backend == "sdf";
}
bool StateValidator::validState(
  const Eigen::VectorXd & q, const std::string & backend,
  std::string & reason)
{
  if (!knownBackend(backend)) {
    reason = "Unknown collision backend";
    return false;
  }
  if (q.size() != robot_.lower.size() || !q.allFinite()) {
    reason = "Invalid joint vector";
    return false;
  }
  if ((q.array() < robot_.lower.array()).any() || (q.array() > robot_.upper.array()).any()) {
    reason = "Joint limit exceeded";
    return false;
  }
  const double sigma = robot_.jacobian(q, ik_settings_.characteristic_length)
    .jacobiSvd()
    .singularValues()
    .minCoeff();
  if (!std::isfinite(sigma) || sigma < ik_settings_.minimum_singular_value) {
    reason = "Singularity margin violated";
    return false;
  }
  const std::vector<double> positions(q.data(), q.data() + q.size());
  // OMPL validity callbacks must be thread-safe. The scene keeps temporary FK
  // transforms, so serialize access even when a planner uses internal threads.
  const std::lock_guard<std::mutex> lock(collision_mutex_);
  const auto collision = scene_.check(robot_.names, positions, backend);
  if (!collision.collision_free()) {
    reason = collision.pairs.empty() ? "Collision" : collision.pairs.front();
    return false;
  }
  return true;
}
double StateValidator::clearance(const Eigen::VectorXd & q, const std::string & backend)
{
  const std::lock_guard<std::mutex> lock(collision_mutex_);
  return scene_.clearance(robot_.names, std::vector<double>(q.data(), q.data() + q.size()),
      backend);
}
} // namespace roscon_planner

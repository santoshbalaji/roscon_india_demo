#include <roscon_kinematics/solver.hpp>
#include "roscon_planner/surface_planner.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace roscon_planner
{
namespace
{
using Target = roscon_kinematics::Target;
Target interpolate(const Target & a, const Target & b, double t)
{
  return {(1.0 - t) * a.position + t * b.position,
    Eigen::Quaterniond(a.rotation).slerp(t, Eigen::Quaterniond(b.rotation)).toRotationMatrix()};
}
double angle(const Target & a, const Target & b)
{
  return Eigen::AngleAxisd(a.rotation.transpose() * b.rotation).angle();
}
bool validTarget(const Target & p)
{
  return p.position.allFinite() && p.rotation.allFinite() &&
         (p.rotation.transpose() * p.rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-6) &&
         std::abs(p.rotation.determinant() - 1.0) <= 1e-6;
}
} // namespace

SurfacePlanner::SurfacePlanner(
  const std::string & xml, const std::string & environment,
  const std::string & base, const std::string & tip,
  const roscon_kinematics::Settings & ik,
  const SurfaceSettings & settings)
: ik_(ik), settings_(settings),
  validator_(xml, environment, base, tip, ik, settings.collision_device)
{
  for (double value : {settings.translation_step, settings.rotation_step, settings.max_joint_step,
      settings.validation_joint_step, settings.max_velocity,
      settings.max_acceleration, settings.sample_period})
  {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::runtime_error("Surface settings must be finite and positive");
    }
  }
  for (double value : {ik.position_scale, ik.position_weight, ik.orientation_weight,
      ik.characteristic_length, ik.minimum_singular_value,
      ik.position_tolerance, ik.orientation_tolerance, ik.difference_step})
  {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::runtime_error("IK settings must be finite and positive");
    }
  }
  if (!std::isfinite(ik.posture_weight) || ik.posture_weight < 0.0 || ik.max_iterations < 1) {
    throw std::runtime_error("Invalid IK posture weight or iteration limit");
  }
  if (settings.sample_period < 1e-6) {
    throw std::runtime_error("sample_period must be at least one microsecond");
  }
  if (settings.max_subdivisions < 0 || settings.max_subdivisions > 12 ||
    settings.max_ik_calls < 1 || settings.max_ik_calls > 100000 ||
    settings.max_output_points < 2 || settings.max_output_points > 1000000)
  {
    throw std::runtime_error("Invalid Surface planning budget");
  }
}

SurfaceResult SurfacePlanner::plan(
  const Eigen::VectorXd & start,
  const std::vector<Target> & waypoints,
  const std::string & backend, const SurfaceIkMethod & method)
{
  SurfaceResult result;
  std::string reason;
  if (!validator_.validState(start, backend, reason)) {
    result.message = "Invalid start: " + reason;
    return result;
  }
  if (waypoints.empty() || waypoints.size() > 1000) {
    result.message = "Provide 1..1000 Surface waypoints";
    return result;
  }
  for (size_t i = 0; i < waypoints.size(); ++i) {
    if (!validTarget(waypoints[i])) {
      result.failed_waypoint = static_cast<int>(i);
      result.message = "Invalid waypoint pose";
      return result;
    }
  }
  Progress progress;
  progress.method = method;
  progress.path.push_back(start);
  progress.backend = backend;
  Target from = robot().pose(start);
  for (size_t index = 0; index < waypoints.size(); ++index) {
    const auto & to = waypoints[index];
    const double required = std::max({1.0,
          std::ceil((to.position - from.position).norm() / settings_.translation_step),
          std::ceil(angle(from, to) / settings_.rotation_step)});
    if (!std::isfinite(required) || required > settings_.max_ik_calls) {
      result.failed_waypoint = static_cast<int>(index);
      result.message = "Waypoint exceeds Surface sampling budget";
      return result;
    }
    const int steps = static_cast<int>(required);
    Target previous = from;
    for (int step = 1; step <= steps; ++step) {
      const auto next = interpolate(from, to, static_cast<double>(step) / steps);
      if (!advance(previous, next, 0, progress)) {
        result.failed_waypoint = static_cast<int>(index);
        result.message = progress.reason +
          "; no continuous local IK path found (no branch jump inserted)";
        result.ik_calls = progress.ik_calls;
        return result; // Never expose a partial trajectory as executable output.
      }
      previous = next;
    }
    from = to;
  }

  result.ik_calls = progress.ik_calls;
  addTiming(progress.path, backend, result);
  return result;
}

// Check a candidate edge before adding it to the accepted path.
bool SurfacePlanner::validEdge(
  const Eigen::VectorXd & from, const Eigen::VectorXd & to,
  const Target & a, const Target & b, Progress & progress)
{
  const double delta = (to - from).cwiseAbs().maxCoeff();
  if (delta > settings_.max_joint_step) {
    progress.reason = "IK joint jump exceeds max_joint_step";
    return false;
  }
  const double required = std::max(4.0, std::ceil(delta / settings_.validation_joint_step));
  if (required > 100000) {
    progress.reason = "Edge validation sample limit exceeded";
    return false;
  }
  const int count = static_cast<int>(required);
  for (int i = 1; i <= count; ++i) {
    const double t = static_cast<double>(i) / count;
    const Eigen::VectorXd q = (1.0 - t) * from + t * to;
    if (!validator_.validState(q, progress.backend, progress.reason)) {return false;}
    const auto expected = interpolate(a, b, t);
    const auto actual = robot().pose(q);
    if ((expected.position - actual.position).norm() > ik_.position_tolerance ||
      angle(expected, actual) > ik_.orientation_tolerance)
    {
      progress.reason = "Joint interpolation leaves Cartesian pose tolerance";
      return false;
    }
  }
  return true;
}

bool SurfacePlanner::solveFromSeed(
  const Target & target, const Eigen::VectorXd & seed,
  const Eigen::VectorXd & previous, const Target & a,
  Eigen::VectorXd & candidate, Progress & progress)
{
  if (progress.ik_calls >= static_cast<size_t>(settings_.max_ik_calls)) {
    progress.reason = "IK call budget exhausted";
    return false;
  }
  ++progress.ik_calls;
  const auto solved = progress.method.solve ? progress.method.solve(target, seed) :
    roscon_kinematics::solve(robot(), target, seed, ik_);
  if (!solved.accepted || !solved.target_reached) {
    progress.reason = "IK did not reach pose with valid constraints";
    return false;
  }
  if (!validEdge(previous, solved.joints, a, target, progress)) {return false;}
  candidate = solved.joints;
  return true;
}

// Always try the previous accepted joints first, then smaller Surface steps.
bool SurfacePlanner::advance(const Target & a, const Target & b, int depth, Progress & progress)
{
  const Eigen::VectorXd previous = progress.path.back();
  Eigen::VectorXd candidate;
  if (solveFromSeed(b, previous, previous, a, candidate, progress)) {
    progress.path.push_back(candidate);
    return true;
  }
  if (progress.ik_calls >= static_cast<size_t>(settings_.max_ik_calls)) {return false;}
  if (depth < settings_.max_subdivisions) {
    const auto midpoint = interpolate(a, b, 0.5);
    return advance(a, midpoint, depth + 1, progress) && advance(midpoint, b, depth + 1, progress);
  }
  // Local retries only after subdivision fails. Rank valid results by physical
  // distance from the previous accepted state, not distance from the retry seed.
  double best = std::numeric_limits<double>::infinity();
  Eigen::VectorXd nearest;
  Path seeds;
  if (progress.method.proposals) {
    seeds = progress.method.proposals(b, previous);
  } else {
    for (Eigen::Index joint = 0; joint < previous.size(); ++joint) {
      for (double sign : {-1.0, 1.0}) {
        Eigen::VectorXd seed = previous;
        seed[joint] = std::clamp(seed[joint] + sign * settings_.max_joint_step * 0.5,
                                 robot().lower[joint], robot().upper[joint]);
        seeds.push_back(seed);
      }
    }
  }
  for (const auto & seed : seeds) {
    if (progress.ik_calls >= static_cast<size_t>(settings_.max_ik_calls)) {break;}
    if (solveFromSeed(b, seed, previous, a, candidate, progress)) {
      const double distance = (candidate - previous).squaredNorm();
      if (distance < best) {
        best = distance;
        nearest = candidate;
      }
    }
  }
  if (std::isfinite(best)) {
    progress.path.push_back(nearest);
    return true;
  }
  return false;
}

void SurfacePlanner::addTiming(
  const Path & path, const std::string & backend,
  SurfaceResult & result)
{
  timeSurfacePath(path, settings_, [&](const Eigen::VectorXd & q, std::string & reason) {
      return validator_.validState(q, backend, reason);
    }, result);
}
} // namespace roscon_planner

#include "roscon_planner/cartesian_planner.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace roscon_planner {
namespace {
using Target = roscon_kinematics::Target;
Target interpolate(const Target &a, const Target &b, double t) {
  return {(1.0 - t) * a.position + t * b.position,
          Eigen::Quaterniond(a.rotation).slerp(t, Eigen::Quaterniond(b.rotation)).toRotationMatrix()};
}
double angle(const Target &a, const Target &b) {
  return Eigen::AngleAxisd(a.rotation.transpose() * b.rotation).angle();
}
bool validTarget(const Target &p) {
  return p.position.allFinite() && p.rotation.allFinite() &&
         (p.rotation.transpose() * p.rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-6) &&
         std::abs(p.rotation.determinant() - 1.0) <= 1e-6;
}
} // namespace

CartesianPlanner::CartesianPlanner(const std::string &xml, const std::string &environment,
                                   const std::string &base, const std::string &tip,
                                   const roscon_kinematics::Settings &ik,
                                   const CartesianSettings &settings)
    : ik_(ik), settings_(settings), validator_(xml, environment, base, tip, ik, PlanSettings{}) {
  for (double value : {settings.translation_step, settings.rotation_step, settings.max_joint_step,
                       settings.validation_joint_step, settings.max_velocity,
                       settings.max_acceleration, settings.sample_period}) {
    if (!std::isfinite(value) || value <= 0.0)
      throw std::runtime_error("Cartesian settings must be finite and positive");
  }
  for (double value : {ik.position_scale, ik.position_weight, ik.orientation_weight,
                       ik.characteristic_length, ik.minimum_singular_value,
                       ik.position_tolerance, ik.orientation_tolerance, ik.difference_step}) {
    if (!std::isfinite(value) || value <= 0.0)
      throw std::runtime_error("IK settings must be finite and positive");
  }
  if (!std::isfinite(ik.posture_weight) || ik.posture_weight < 0.0 || ik.max_iterations < 1)
    throw std::runtime_error("Invalid IK posture weight or iteration limit");
  if (settings.sample_period < 1e-6)
    throw std::runtime_error("sample_period must be at least one microsecond");
  if (settings.max_subdivisions < 0 || settings.max_subdivisions > 12 ||
      settings.max_ik_calls < 1 || settings.max_ik_calls > 100000 ||
      settings.max_output_points < 2 || settings.max_output_points > 1000000)
    throw std::runtime_error("Invalid Cartesian planning budget");
}

CartesianResult CartesianPlanner::plan(const Eigen::VectorXd &start,
                                       const std::vector<Target> &waypoints,
                                       const std::string &backend) {
  CartesianResult result;
  std::string reason;
  if (!validator_.validState(start, backend, reason)) {
    result.message = "Invalid start: " + reason;
    return result;
  }
  if (waypoints.empty() || waypoints.size() > 1000) {
    result.message = "Provide 1..1000 Cartesian waypoints";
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
  progress.path.push_back(start);
  progress.backend = backend;
  Target from = robot().pose(start);
  for (size_t index = 0; index < waypoints.size(); ++index) {
    const auto &to = waypoints[index];
    const double required = std::max({1.0,
        std::ceil((to.position - from.position).norm() / settings_.translation_step),
        std::ceil(angle(from, to) / settings_.rotation_step)});
    if (!std::isfinite(required) || required > settings_.max_ik_calls) {
      result.failed_waypoint = static_cast<int>(index);
      result.message = "Waypoint exceeds Cartesian sampling budget";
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
bool CartesianPlanner::validEdge(const Eigen::VectorXd &from, const Eigen::VectorXd &to,
                                 const Target &a, const Target &b, Progress &progress) {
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
    if (!validator_.validState(q, progress.backend, progress.reason)) return false;
    const auto expected = interpolate(a, b, t);
    const auto actual = robot().pose(q);
    if ((expected.position - actual.position).norm() > ik_.position_tolerance ||
        angle(expected, actual) > ik_.orientation_tolerance) {
      progress.reason = "Joint interpolation leaves Cartesian pose tolerance";
      return false;
    }
  }
  return true;
}

bool CartesianPlanner::solveFromSeed(const Target &target, const Eigen::VectorXd &seed,
                                     const Eigen::VectorXd &previous, const Target &a,
                                     Eigen::VectorXd &candidate, Progress &progress) {
  if (progress.ik_calls >= static_cast<size_t>(settings_.max_ik_calls)) {
    progress.reason = "IK call budget exhausted";
    return false;
  }
  ++progress.ik_calls;
  const auto solved = roscon_kinematics::solve(robot(), target, seed, ik_);
  if (!solved.accepted || !solved.target_reached) {
    progress.reason = "IK did not reach pose with valid constraints";
    return false;
  }
  if (!validEdge(previous, solved.joints, a, target, progress)) return false;
  candidate = solved.joints;
  return true;
}

// Always try the previous accepted joints first, then smaller Cartesian steps.
bool CartesianPlanner::advance(const Target &a, const Target &b, int depth, Progress &progress) {
  const Eigen::VectorXd previous = progress.path.back();
  Eigen::VectorXd candidate;
  if (solveFromSeed(b, previous, previous, a, candidate, progress)) {
    progress.path.push_back(candidate);
    return true;
  }
  if (progress.ik_calls >= static_cast<size_t>(settings_.max_ik_calls)) return false;
  if (depth < settings_.max_subdivisions) {
    const auto midpoint = interpolate(a, b, 0.5);
    return advance(a, midpoint, depth + 1, progress) && advance(midpoint, b, depth + 1, progress);
  }
  // Local retries only after subdivision fails. Rank valid results by physical
  // distance from the previous accepted state, not distance from the retry seed.
  double best = std::numeric_limits<double>::infinity();
  Eigen::VectorXd nearest;
  for (Eigen::Index joint = 0; joint < previous.size(); ++joint) {
    for (double sign : {-1.0, 1.0}) {
      Eigen::VectorXd seed = previous;
      seed[joint] = std::clamp(seed[joint] + sign * settings_.max_joint_step * 0.5,
                               robot().lower[joint], robot().upper[joint]);
      if (solveFromSeed(b, seed, previous, a, candidate, progress)) {
        const double distance = (candidate - previous).squaredNorm();
        if (distance < best) {
          best = distance;
          nearest = candidate;
        }
      }
    }
  }
  if (std::isfinite(best)) {
    progress.path.push_back(nearest);
    return true;
  }
  return false;
}

void CartesianPlanner::addTiming(const Path &path, const std::string &backend,
                                  CartesianResult &result) {
  const auto &start = path.front();
  std::string reason;
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(start.size());
  result.trajectory.push_back({0.0, start, zero, zero});
  double elapsed = 0.0;
  for (size_t edge = 1; edge < path.size(); ++edge) {
    const Eigen::VectorXd delta = path[edge] - path[edge - 1];
    const double distance = delta.cwiseAbs().maxCoeff();
    // Quintic s(u)=10u^3-15u^4+6u^5 has max s'=1.875 and max |s''|=10/sqrt(3).
    const double duration = std::max({settings_.sample_period,
        1.875 * distance / settings_.max_velocity,
        std::sqrt((10.0 / std::sqrt(3.0)) * distance / settings_.max_acceleration)});
    const double required = std::max(1.0, std::ceil(duration / settings_.sample_period));
    if (!std::isfinite(required) || required + result.trajectory.size() > settings_.max_output_points ||
        elapsed + duration >= 2147483647.0) {
      result.trajectory.clear();
      result.message = "Timed trajectory exceeds output budget";
      return;
    }
    const int steps = static_cast<int>(required);
    for (int i = 1; i <= steps; ++i) {
      const double u = static_cast<double>(i) / steps;
      const double s = u*u*u * (10.0 + u * (-15.0 + 6.0*u));
      const double v = 30.0*u*u*(1.0-u)*(1.0-u) / duration;
      const double a = 60.0*u*(1.0-u)*(1.0-2.0*u) / (duration*duration);
      const Eigen::VectorXd q = path[edge - 1] + s * delta;
      if (!validator_.validState(q, backend, reason)) {
        result.trajectory.clear();
        result.message = "Timed trajectory validation failed: " + reason;
        return;
      }
      result.trajectory.push_back({elapsed + u*duration, q, v*delta, a*delta});
    }
    elapsed += duration;
  }
  result.success = true;
  result.message = "Surface trajectory validated; " + std::to_string(result.ik_calls) +
                   " IK calls; C2 timing with stops at IK samples";
  return;
}
} // namespace roscon_planner

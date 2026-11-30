#include "roscon_planner/dual_planner.hpp"
#include <algorithm>
#include <cmath>

namespace roscon_planner
{
namespace
{
PosePair interpolate(const PosePair & a, const PosePair & b, double t)
{
  PosePair result;
  for (int arm = 0; arm < 2; ++arm) {
    result[arm] = {(1.0 - t) * a[arm].position + t * b[arm].position,
      Eigen::Quaterniond(a[arm].rotation).slerp(t,
            Eigen::Quaterniond(b[arm].rotation)).toRotationMatrix()};
  }
  return result;
}
double angle(const roscon_kinematics::Target & a, const roscon_kinematics::Target & b)
{
  return Eigen::AngleAxisd(a.rotation.transpose() * b.rotation).angle();
}
}

SurfaceResult DualPlanner::surface(
  const Eigen::VectorXd & start,
  const std::vector<PosePair> & waypoints, const std::string & backend,
  const SurfaceIkMethod & method)
{
  SurfaceResult result;
  if (!validState(start, backend, result.message)) {return result;}
  if (waypoints.empty() || waypoints.size() > 1000) {
    result.message = "Provide 1..1000 paired surface waypoints";
    return result;
  }
  for (const auto & pair : waypoints) {
    for (const auto & pose : pair) {
      if (!pose.position.allFinite() || !pose.rotation.allFinite() ||
        !(pose.rotation.transpose() * pose.rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
        std::abs(pose.rotation.determinant() - 1.0) > 1e-6)
      {
        result.message = "Invalid surface pose";
        return result;
      }
    }
  }
  Path path{start};
  PosePair from{robot_.pose(start.head(6)), robot_.pose(start.tail(6))};
  // Both arms advance through the same Cartesian fraction. Check their combined
  // state at every edge sample, never each arm against a frozen copy of the other.
  auto valid_edge = [&](const Eigen::VectorXd & a, const Eigen::VectorXd & b,
    const PosePair & first, const PosePair & last) {
      const double delta = (b - a).cwiseAbs().maxCoeff();
      if (delta > surface_.max_joint_step) {
        result.message = "IK joint jump exceeds max_joint_step";
        return false;
      }
      const int steps = std::max(4,
        static_cast<int>(std::ceil(delta / surface_.validation_joint_step)));
      for (int i = 1; i <= steps; ++i) {
        const double t = static_cast<double>(i) / steps;
        const Eigen::VectorXd q = (1.0 - t) * a + t * b;
        if (!validState(q, backend, result.message)) {return false;}
        const auto expected = interpolate(first, last, t);
        for (int arm = 0; arm < 2; ++arm) {
          const auto actual = robot_.pose(q.segment(arm * 6, 6));
          if ((actual.position - expected[arm].position).norm() > ik_.position_tolerance ||
            angle(actual, expected[arm]) > ik_.orientation_tolerance)
          {
            result.message = "Combined edge leaves Cartesian tolerance";
            return false;
          }
        }
      }
      return true;
    };
  std::function<bool(const PosePair &, const PosePair &, int)> advance;
  advance = [&](const PosePair & a, const PosePair & b, int depth) {
      const Eigen::VectorXd previous = path.back();
      Eigen::VectorXd next = previous;
      bool reached = true;
      for (int arm = 0; arm < 2; ++arm) {
        const Eigen::VectorXd seed = previous.segment(arm * 6, 6);
        auto solve = [&](const Eigen::VectorXd & guess) {
            if (result.ik_calls >= static_cast<size_t>(surface_.max_ik_calls)) {return false;}
            ++result.ik_calls;
            const auto solved = method.solve ? method.solve(b[arm], guess) :
              roscon_kinematics::solve(robot_, b[arm], guess, ik_);
            if (!solved.accepted || !solved.target_reached ||
              (solved.joints - seed).cwiseAbs().maxCoeff() > surface_.max_joint_step)
            {
              return false;
            }
            next.segment(arm * 6, 6) = solved.joints;
            return true;
          };
        bool accepted = solve(seed);
        // MDN recovery is only needed when local DLS continuation fails.
        if (!accepted && method.proposals) {
          for (const auto & guess : method.proposals(b[arm], seed)) {
            if (solve(guess)) {accepted = true; break;}
          }
        }
        reached = reached && accepted;
      }
      if (reached && valid_edge(previous, next, a, b)) {
        path.push_back(next);
        return true;
      }
      if (depth >= surface_.max_subdivisions ||
        result.ik_calls >= static_cast<size_t>(surface_.max_ik_calls))
      {
        if (result.message.empty()) {
          result.message = "No continuous paired IK solution within budget";
        }
        return false;
      }
      const auto middle = interpolate(a, b, 0.5);
      return advance(a, middle, depth + 1) && advance(middle, b, depth + 1);
    };
  for (size_t index = 0; index < waypoints.size(); ++index) {
    const auto & to = waypoints[index];
    double required = 1.0;
    for (int arm = 0; arm < 2; ++arm) {
      required = std::max({required,
            std::ceil((to[arm].position - from[arm].position).norm() / surface_.translation_step),
            std::ceil(angle(from[arm], to[arm]) / surface_.rotation_step)});
    }
    result.failed_waypoint = static_cast<int>(index);
    if (!std::isfinite(required) || required > surface_.max_ik_calls) {
      result.message = "Paired waypoint exceeds sampling budget";
      return result;
    }
    PosePair previous = from;
    for (int step = 1; step <= static_cast<int>(required); ++step) {
      const auto next = interpolate(from, to, step / required);
      if (!advance(previous, next, 0)) {return result;} // Never return partial executable paths.
      previous = next;
    }
    from = to;
  }
  timeSurfacePath(path, surface_, [&](const Eigen::VectorXd & q, std::string & reason) {
      return validState(q, backend, reason);
    }, result);
  if (result.success) {
    const auto validation = validatePath(path, surface_.validation_joint_step,
        [&](const Eigen::VectorXd & q, std::string & why) {return validState(q, backend, why);});
    result.success = validation.valid;
    if (!result.success) {result.trajectory.clear(); result.message = validation.message;} else {
      result.failed_waypoint = -1; result.message = "Coordinated 12-DOF; " + result.message;
    }
  }
  return result;
}
} // namespace roscon_planner

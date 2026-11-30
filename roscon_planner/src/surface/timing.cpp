#include "roscon_planner/surface_planner.hpp"
#include <algorithm>
#include <cmath>
namespace roscon_planner
{
void timeSurfacePath(
  const Path & path, const SurfaceSettings & settings,
  const StateCheck & check, SurfaceResult & result)
{
  const auto & start = path.front();
  std::string reason;
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(start.size());
  result.trajectory.push_back({0.0, start, zero, zero});
  double elapsed = 0.0;
  for (size_t edge = 1; edge < path.size(); ++edge) {
    const Eigen::VectorXd delta = path[edge] - path[edge - 1];
    const double distance = delta.cwiseAbs().maxCoeff();
    // Quintic s(u)=10u^3-15u^4+6u^5 has max s'=1.875 and max |s''|=10/sqrt(3).
    const double duration = std::max({settings.sample_period,
          1.875 * distance / settings.max_velocity,
          std::sqrt((10.0 / std::sqrt(3.0)) * distance / settings.max_acceleration)});
    const double required = std::max(1.0, std::ceil(duration / settings.sample_period));
    if (!std::isfinite(required) ||
      required + result.trajectory.size() > settings.max_output_points ||
      elapsed + duration >= 2147483647.0)
    {
      result.trajectory.clear();
      result.message = "Timed trajectory exceeds output budget";
      return;
    }
    const int steps = static_cast<int>(required);
    for (int i = 1; i <= steps; ++i) {
      const double u = static_cast<double>(i) / steps;
      const double s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
      const double v = 30.0 * u * u * (1.0 - u) * (1.0 - u) / duration;
      const double a = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / (duration * duration);
      const Eigen::VectorXd q = path[edge - 1] + s * delta;
      if (!check(q, reason)) {
        result.trajectory.clear();
        result.message = "Timed trajectory validation failed: " + reason;
        return;
      }
      result.trajectory.push_back({elapsed + u * duration, q, v * delta, a * delta});
    }
    elapsed += duration;
  }
  result.success = true;
  result.message = "Surface trajectory validated; " + std::to_string(result.ik_calls) +
    " IK calls; C2 timing with stops at IK samples";
  return;
}
}

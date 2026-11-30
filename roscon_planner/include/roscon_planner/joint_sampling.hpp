#pragma once
#include "roscon_planner/point_to_point_planner.hpp"
namespace roscon_planner
{
// Shared OMPL search and refinement for a bounded joint space of any dimension.
// Callers supply valid start/goals and a checker for the complete robot state.
PointToPointResult sampleJointPath(
  const Eigen::VectorXd & start, const Path & goals,
  const Eigen::VectorXd & lower, const Eigen::VectorXd & upper,
  const StateCheck & check, const std::function<double(const Eigen::VectorXd &)> & clearance,
  const PointToPointSettings & settings, const std::string & algorithm,
  const std::string & optimizer);
}

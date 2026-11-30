#include "roscon_planner/point_to_point_planner.hpp"
#include <algorithm>
#include <cmath>
#include <ompl/base/goals/GoalStates.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/prm/PRM.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>

#include <stdexcept>

#include "roscon_planner/joint_sampling.hpp"
namespace roscon_planner
{
PointToPointResult sampleJointPath(
  const Eigen::VectorXd & start, const Path & goals,
  const Eigen::VectorXd & lower, const Eigen::VectorXd & upper,
  const StateCheck & check, const std::function<double(const Eigen::VectorXd &)> & clearance,
  const PointToPointSettings & settings, const std::string & algorithm,
  const std::string & optimizer)
{
  PointToPointResult result;
  if (!PointToPointPlanner::knownAlgorithm(algorithm) ||
    !PointToPointPlanner::knownOptimizer(optimizer))
  {
    result.message = "Unknown OMPL planner or optimizer";
    return result;
  }
  const bool refine = optimizer != "none";
  namespace ob = ompl::base;
  namespace og = ompl::geometric;
  auto space = std::make_shared<ob::RealVectorStateSpace>(start.size());
  ob::RealVectorBounds bounds(start.size());
  for (Eigen::Index i = 0; i < start.size(); ++i) {
    bounds.setLow(i, lower[i]);
    bounds.setHigh(i, upper[i]);
  }
  space->setBounds(bounds);
  og::SimpleSetup setup(space);
  setup.setStateValidityChecker([&](const ob::State *state) {
      const Eigen::Map<const Eigen::VectorXd> q(
        state->as<ob::RealVectorStateSpace::StateType>()->values, start.size());
      std::string state_reason;
      return check(q, state_reason);
  });
  // OMPL uses Euclidean edge length; this bound is at least as fine as the
  // per-joint bound used by our independent final validator.
  setup.getSpaceInformation()->setStateValidityCheckingResolution(settings.joint_step /
                                                                  space->getMaximumExtent());
  ob::ScopedState<> start_state(space);
  for (Eigen::Index i = 0; i < start.size(); ++i) {
    start_state[i] = start[i];
  }
  setup.setStartState(start_state);
  auto goal_states = std::make_shared<ob::GoalStates>(setup.getSpaceInformation());
  goal_states->setThreshold(1e-8);
  for (const auto & q : goals) {
    ob::ScopedState<> goal(space);
    for (Eigen::Index i = 0; i < q.size(); ++i) {
      goal[i] = q[i];
    }
    goal_states->addState(goal);
  }
  setup.setGoal(goal_states);
  setup.getProblemDefinition()->setOptimizationObjective(
      std::make_shared<ob::PathLengthOptimizationObjective>(setup.getSpaceInformation()));
  if (algorithm == "rrt_connect") {
    auto search = std::make_shared<og::RRTConnect>(setup.getSpaceInformation());
    search->setRange(0.4);
    setup.setPlanner(search);
  } else if (algorithm == "rrt_star") {
    auto search = std::make_shared<og::RRTstar>(setup.getSpaceInformation());
    search->setRange(0.4);
    setup.setPlanner(search);
  } else {
    setup.setPlanner(std::make_shared<og::PRM>(setup.getSpaceInformation()));
  }
  setup.solve(settings.planning_seconds);
  if (!setup.haveExactSolutionPath()) {
    result.message = "OMPL did not find an exact path within its time budget";
    return result;
  }
  setup.simplifySolution(0.15);
  auto & geometric = setup.getSolutionPath();
  geometric.interpolate(std::max<size_t>(40, geometric.getStateCount()));
  for (const auto *state : geometric.getStates()) {
    result.path.emplace_back(Eigen::Map<const Eigen::VectorXd>(
        state->as<ob::RealVectorStateSpace::StateType>()->values, start.size()));
  }
  auto validation = validatePath(result.path, settings.joint_step, check);
  if (!validation.valid) {
    result.path.clear();
    result.message = "OMPL final validation failed: " + validation.message;
    return result;
  }
  std::string refinement = "OMPL only";
  if (refine && result.path.size() <= 200) {
    Path refined;
    std::string refinement_error;
    try {
      if (optimizer == "stomp") {
        refined = refineWithStomp(result.path, check, settings, clearance);
      } else {
        refined = refineWithChomp(
            result.path, check,
          clearance,
            settings);
      }
    } catch (const std::exception & error) {
      refinement_error = error.what();
    }
    if (!refined.empty() && refined.front().isApprox(start, 1e-8) &&
      refined.back().isApprox(result.path.back(), 1e-8))
    {
      const auto refined_validation = validatePath(refined, settings.joint_step, check);
      if (refined_validation.valid) {
        result.path = refined;
        validation = refined_validation;
        result.refined = true;
      }
    }
    refinement = result.refined ?
      "OMPL + " + optimizer :
      "OMPL retained: " + optimizer + " did not produce a valid refinement";
    if (!refinement_error.empty()) {
      refinement += ": " + refinement_error;
    }
  } else if (refine) {
    refinement = "OMPL retained: path exceeds optimizer point limit";
  }
  result.success = true;
  result.checked_states = validation.checked_states;
  result.message = algorithm + "; " + refinement + "; " + validation.message;
  return result;
}
}

#include "roscon_planner/point_to_point_planner.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ompl/base/goals/GoalStates.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/prm/PRM.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>

#include <stdexcept>
#include <iomanip>
#include <sstream>

#include "roscon_planner/joint_sampling.hpp"
namespace roscon_planner
{
namespace {
// Count search draws without changing the underlying sampling distribution.
class CountingSampler : public ompl::base::StateSampler {
public:
  CountingSampler(const ompl::base::StateSpace *space, ompl::base::StateSamplerPtr sampler,
    std::shared_ptr<size_t> count)
  : StateSampler(space), sampler_(std::move(sampler)), count_(std::move(count)) {}
  void sampleUniform(ompl::base::State *state) override {
    ++*count_; sampler_->sampleUniform(state);
  }
  void sampleUniformNear(ompl::base::State *state, const ompl::base::State *near, double distance) override {
    ++*count_; sampler_->sampleUniformNear(state, near, distance);
  }
  void sampleGaussian(ompl::base::State *state, const ompl::base::State *mean, double deviation) override {
    ++*count_; sampler_->sampleGaussian(state, mean, deviation);
  }
private:
  ompl::base::StateSamplerPtr sampler_;
  std::shared_ptr<size_t> count_;
};
} // namespace

PointToPointResult sampleJointPath(
  const Eigen::VectorXd & start, const Path & goals,
  const Eigen::VectorXd & lower, const Eigen::VectorXd & upper,
  const StateCheck & check_impl, const std::function<double(const Eigen::VectorXd &)> & clearance_impl,
  const PointToPointSettings & settings, const std::string & algorithm,
  const std::string & optimizer)
{
  PointToPointResult result;
  using Clock = std::chrono::steady_clock;
  const auto elapsed = [](const auto & start) {
      return std::chrono::duration<double>(Clock::now() - start).count();
    };
  const StateCheck check = [&](const Eigen::VectorXd & q, std::string & why) {
      const auto begin = Clock::now();
      const bool valid = check_impl(q, why);
      result.validity_seconds += elapsed(begin);
      ++result.validity_calls;
      return valid;
    };
  const std::function<double(const Eigen::VectorXd &)> clearance = clearance_impl ?
    std::function<double(const Eigen::VectorXd &)>([&](const Eigen::VectorXd & q) {
        const auto begin = Clock::now();
        const double distance = clearance_impl(q);
        result.clearance_seconds += elapsed(begin);
        ++result.clearance_calls;
        return distance;
      }) : std::function<double(const Eigen::VectorXd &)>{};
  if (!PointToPointPlanner::knownAlgorithm(algorithm) ||
    !PointToPointPlanner::knownOptimizer(optimizer))
  {
    result.message = "Unknown OMPL planner or optimizer";
    return result;
  }
  if (!std::isfinite(settings.rrt_connect_seconds) || settings.rrt_connect_seconds < 0.0 ||
      settings.rrt_connect_seconds > 30.0) {
    result.message = "rrt_connect_seconds must be finite and between 0 and 30";
    return result;
  }
  result.search_budget_seconds = algorithm == "rrt_connect" && settings.rrt_connect_seconds > 0.0 ?
    settings.rrt_connect_seconds : settings.planning_seconds;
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
  auto sample_count = std::make_shared<size_t>(0);
  space->setStateSamplerAllocator([sample_count](const ob::StateSpace *space) {
      return std::make_shared<CountingSampler>(space, space->allocDefaultStateSampler(), sample_count);
    });
  og::SimpleSetup setup(space);
  bool simplifying = false;
  auto simplify_deadline = Clock::time_point::max();
  setup.setStateValidityChecker([&](const ob::State *state) {
      // OMPL's time limit is checked between simplification operations, not inside
      // long edge checks. Reject unfinished shortcuts after the budget expires;
      // the already validated search path remains available.
      if (simplifying && Clock::now() >= simplify_deadline) {return false;}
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
  auto stage = Clock::now();
  setup.solve(result.search_budget_seconds);
  result.search_seconds = elapsed(stage);
  // Snapshot before simplification, which can request its own samples.
  result.sampled_states = *sample_count;
  result.samples_per_second = result.search_seconds > 0 ? result.sampled_states / result.search_seconds : 0;
  std::ostringstream metrics;
  metrics << result.sampled_states << " search draws, " << std::fixed << std::setprecision(1)
          << result.samples_per_second << " draws/s, budget " << result.search_budget_seconds << " s";
  if (!setup.haveExactSolutionPath()) {
    result.message = "OMPL did not find an exact path within its time budget; " + metrics.str();
    return result;
  }
  stage = Clock::now();
  simplifying = true;
  simplify_deadline = Clock::now() + std::chrono::milliseconds(150);
  auto & geometric = setup.getSolutionPath();
  // A few checked shortcuts avoid the default spline smoothing/repair passes,
  // which can greatly exceed the nominal time limit with expensive collision checks.
  setup.getPathSimplifier()->reduceVertices(geometric, 8, 2);
  simplifying = false; // Final validation always runs without a deadline.
  geometric.interpolate(std::max<size_t>(40, geometric.getStateCount()));
  for (const auto *state : geometric.getStates()) {
    result.path.emplace_back(Eigen::Map<const Eigen::VectorXd>(
        state->as<ob::RealVectorStateSpace::StateType>()->values, start.size()));
  }
  result.simplify_seconds = elapsed(stage);
  stage = Clock::now();
  auto validation = validatePath(result.path, settings.joint_step, check);
  result.validation_seconds = elapsed(stage);
  if (!validation.valid) {
    result.path.clear();
    result.message = "OMPL final validation failed: " + validation.message;
    return result;
  }
  std::string refinement = "OMPL only";
  if (refine && result.path.size() <= 200) {
    stage = Clock::now();
    Path refined;
    std::string refinement_error;
    try {
      refined = refineWithChomp(result.path, check, clearance, settings);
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
    result.refinement_seconds = elapsed(stage);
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
  result.message = algorithm + "; " + refinement + "; " + validation.message + "; " + metrics.str();
  return result;
}
}

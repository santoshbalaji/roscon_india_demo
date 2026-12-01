#pragma once
#include "roscon_planner/validation.hpp"
#include <roscon_kinematics/solver.hpp>

namespace roscon_planner
{
struct PointToPointSettings
{
  std::string collision_device = "cpu"; // ROS nodes explicitly default to CUDA.
  double planning_seconds = 3.0;
  double rrt_connect_seconds = 0.0; // Zero uses planning_seconds; maximum 30 seconds.
  double joint_step = 0.03;
  int chomp_iterations = 5;
  double clearance_margin = 0.03;
};
struct PointToPointResult
{
  size_t sampled_states = 0; // Search sampler draws, not collision checks or tree nodes.
  double samples_per_second = 0.0;
  double search_budget_seconds = 0.0;
  bool success = false;
  bool refined = false;
  Path path;
  std::string message;
  size_t checked_states = 0;
  // Wall seconds; validity/clearance are nested costs within sampling stages.
  double goal_ik_seconds = 0.0;
  double search_seconds = 0.0;
  double simplify_seconds = 0.0;
  double refinement_seconds = 0.0;
  double validation_seconds = 0.0;
  double validity_seconds = 0.0;
  double clearance_seconds = 0.0;
  size_t validity_calls = 0;
  size_t clearance_calls = 0;
};
class PointToPointPlanner {
public:
  PointToPointPlanner(
    const std::string & xml, const std::string & environment, const std::string & base,
    const std::string & tip, const roscon_kinematics::Settings & ik_settings,
    const PointToPointSettings & settings);
  bool validState(const Eigen::VectorXd & q, const std::string & backend, std::string & reason)
  {
    return validator_.validState(q, backend, reason);
  }
  Validation validate(const Path & path, const std::string & backend);
  PointToPointResult plan(
    const Eigen::VectorXd & start, const roscon_kinematics::Target & target,
    const std::string & backend, const std::string & algorithm = "rrt_connect",
    const std::string & optimizer = "chomp");
  void setCollisionDevice(const std::string & device) {validator_.setCollisionDevice(device);}
  const roscon_kinematics::Robot & robot() const
  {
    return validator_.robot();
  }
  visualization_msgs::msg::MarkerArray environmentMarkers() const
  {
    return validator_.environmentMarkers();
  }
  static bool knownAlgorithm(const std::string & algorithm);
  static bool knownOptimizer(const std::string & optimizer);
  static bool knownBackend(const std::string & backend)
  {
    return StateValidator::knownBackend(backend);
  }

private:
  Path findGoalConfigurations(
    const Eigen::VectorXd & start, const roscon_kinematics::Target & target,
    const std::string & backend);
  roscon_kinematics::Settings ik_settings_;
  PointToPointSettings settings_;
  StateValidator validator_;
};
Path refineWithChomp(
  const Path & initial, const StateCheck & check,
  const std::function<double(const Eigen::VectorXd &)> & clearance,
  const PointToPointSettings & settings);
} // namespace roscon_planner

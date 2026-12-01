#pragma once
#include "roscon_planner/point_to_point_planner.hpp"
#include "roscon_planner/surface_planner.hpp"
#include <array>

namespace roscon_planner
{
using PosePair = std::array<roscon_kinematics::Target, 2>;
// Two identical six-joint arms. IK stays in each arm's local base frame; only
// collision checking and OMPL see the full, prefixed 12-joint world model.
class DualPlanner {
public:
  DualPlanner(
    const std::string & arm_xml, const std::string & cell_xml,
    const std::string & environment, const roscon_kinematics::Settings & ik,
    const PointToPointSettings & point, const SurfaceSettings & surface,
    const std::string & tip = "flange");
  using IkSolver = std::function<roscon_kinematics::Result(
    const roscon_kinematics::Target &, const Eigen::VectorXd &, bool tracking)>;
  void setIkSolver(IkSolver solver) {ik_solver_ = std::move(solver);}
  bool validState(const Eigen::VectorXd & q, const std::string & backend, std::string & reason);
  Validation validate(const Path & path, const std::string & backend);
  PointToPointResult plan(
    const Eigen::VectorXd & start, const PosePair & targets,
    const std::string & backend, const std::string & algorithm, const std::string & optimizer);
  SurfaceResult surface(
    const Eigen::VectorXd & start, const std::vector<PosePair> & waypoints,
    const std::string & backend);
  void setCollisionDevice(const std::string & device) {
    const std::lock_guard<std::mutex> lock(mutex_);
    scene_.setDevice(device);
  }
  const roscon_kinematics::Robot & robot() const {return robot_;}
  visualization_msgs::msg::MarkerArray environmentMarkers() const
  {
    return scene_.environmentMarkers();
  }
  std::vector<std::string> names;
  Eigen::VectorXd lower, upper;

private:
  roscon_kinematics::Result solveIk(const roscon_kinematics::Target & target,
    const Eigen::VectorXd & seed, bool tracking) const;
  IkSolver ik_solver_;
  roscon_kinematics::Robot robot_;
  roscon_kinematics::Settings ik_;
  PointToPointSettings point_;
  SurfaceSettings surface_;
  roscon_collision::SceneChecker scene_;
  std::mutex mutex_;
};
} // namespace roscon_planner

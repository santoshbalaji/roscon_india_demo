#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <kdl/chain.hpp>
#include <string>
#include <vector>

// Shared robot model and acceptance rules; no dependency on either solver or ROS messages.
namespace roscon_kinematics
{
struct Settings
{
  // Objective weights and finite-difference step are used only by IPOPT.
  double position_scale = 0.1;
  double position_weight = 1.0;
  double orientation_weight = 1.0;
  double posture_weight = 0.0001;
  // Shared validation uses metres for position and radians for orientation.
  double characteristic_length = 1.0;
  double minimum_singular_value = 0.05;
  double joint_margin = 0.01;
  double position_tolerance = 0.005;
  double orientation_tolerance = 0.02;
  double difference_step = 1e-6;
  int max_iterations = 250;
};
struct Target
{
  Eigen::Vector3d position;
  Eigen::Matrix3d rotation;
};
struct Result
{
  Eigen::VectorXd joints;
  bool accepted = false;
  bool target_reached = false;
  int solver_status = -999; // IPOPT exit code; -999 means IPOPT was not run.
  double position_error = 0.0;
  double orientation_error = 0.0;
  double minimum_singular_value = 0.0;
};
class Robot
{
public:
  Robot(
    const std::string & xml, const std::string & base, const std::string & tip,
    double joint_margin);
  Target pose(const Eigen::VectorXd & q) const;
  Eigen::MatrixXd jacobian(const Eigen::VectorXd & q, double length) const;
  std::vector<std::string> names;
  // Linear joints use metres; rotary joints use radians.
  std::vector<bool> prismatic;
  Eigen::VectorXd lower, upper;

private:
  KDL::Chain chain_;
};
// Check a joint configuration without running an optimizer. Collision checks are separate.
Result evaluate(
  const Robot & robot, const Target & target, const Eigen::VectorXd & joints,
  const Settings & settings);
// Mixed chains compare track displacement in metres, without angular wrapping.
bool same_configuration(
  const Robot & robot, const Eigen::VectorXd & left,
  const Eigen::VectorXd & right);
// Revolute angles separated by full turns represent the same geometric posture.
bool same_configuration(
  const Eigen::VectorXd & left, const Eigen::VectorXd & right,
  double tolerance = 0.05);
} // namespace roscon_kinematics

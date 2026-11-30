#include "roscon_kinematics/kinematics.hpp"
#include <Eigen/SVD>
#include <cmath>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <stdexcept>
#include <urdf/model.h>

namespace roscon_kinematics
{
Robot::Robot(
  const std::string & xml, const std::string & base, const std::string & tip,
  double margin)
{
  urdf::Model model;
  KDL::Tree tree;
  if (!std::isfinite(margin) || margin < 0.0 || !model.initString(xml) ||
    !kdl_parser::treeFromUrdfModel(model, tree) || !tree.getChain(base, tip, chain_))
  {
    throw std::runtime_error("Invalid URDF, chain, or joint margin");
  }
  for (const auto & segment : chain_.segments) {
    if (segment.getJoint().getType() == KDL::Joint::Fixed) {
      continue;
    }
    const auto joint = model.getJoint(segment.getJoint().getName());
    if (!joint || joint->mimic ||
      (joint->type != urdf::Joint::REVOLUTE && joint->type != urdf::Joint::PRISMATIC) ||
      !joint->limits)
    {
      throw std::runtime_error(
          "This example supports independent bounded revolute and prismatic joints");
    }
    names.push_back(joint->name);
    prismatic.push_back(joint->type == urdf::Joint::PRISMATIC);
  }
  if (names.size() < 6) {
    throw std::runtime_error("Full-pose singularity constraint requires at least six joints");
  }
  lower.resize(names.size());
  upper.resize(names.size());
  for (size_t i = 0; i < names.size(); ++i) {
    auto limits = model.getJoint(names[i])->limits;
    lower[i] = limits->lower + margin;
    upper[i] = limits->upper - margin;
    if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) || lower[i] >= upper[i]) {
      throw std::runtime_error("Invalid or empty joint interval");
    }
  }
}
Target Robot::pose(const Eigen::VectorXd & q) const
{
  if (q.size() != lower.size() || !q.allFinite()) {
    throw std::runtime_error("Invalid joint vector");
  }
  KDL::JntArray joints(q.size());
  joints.data = q;
  KDL::Frame frame;
  KDL::ChainFkSolverPos_recursive fk(chain_);
  if (fk.JntToCart(joints, frame) < 0) {
    throw std::runtime_error("Forward kinematics failed");
  }
  Target output;
  for (int row = 0; row < 3; ++row) {
    output.position[row] = frame.p[row];
    for (int col = 0; col < 3; ++col) {
      output.rotation(row, col) = frame.M(row, col);
    }
  }
  return output;
}
Eigen::MatrixXd Robot::jacobian(const Eigen::VectorXd & q, double length) const
{
  if (q.size() != lower.size() || !q.allFinite() || !std::isfinite(length) || length <= 0) {
    throw std::runtime_error("Invalid Jacobian input");
  }
  KDL::JntArray joints(q.size());
  joints.data = q;
  KDL::Jacobian jac(q.size());
  KDL::ChainJntToJacSolver solver(chain_);
  if (solver.JntToJac(joints, jac) < 0) {
    throw std::runtime_error("Jacobian failed");
  }
  Eigen::MatrixXd scaled = jac.data;
  scaled.topRows(3) /= length;
  return scaled;
}
// Shared acceptance rules for direct MDN predictions and optimized configurations.
Result evaluate(
  const Robot & robot, const Target & target, const Eigen::VectorXd & joints,
  const Settings & s)
{
  Result result;
  result.joints = joints;
  if (joints.size() != robot.lower.size() || !joints.allFinite() ||
    (joints.array() < robot.lower.array()).any() ||
    (joints.array() > robot.upper.array()).any() ||
    !target.position.allFinite() || !target.rotation.allFinite() ||
    (target.rotation.transpose() * target.rotation - Eigen::Matrix3d::Identity()).norm() > 1e-6 ||
    std::abs(target.rotation.determinant() - 1.0) > 1e-6) {return result;}
  const Target actual = robot.pose(joints);
  result.position_error = (actual.position - target.position).norm();
  result.orientation_error =
    Eigen::AngleAxisd(target.rotation.transpose() * actual.rotation).angle();
  result.minimum_singular_value = robot.jacobian(joints, s.characteristic_length)
    .jacobiSvd().singularValues().minCoeff();
  result.accepted = std::isfinite(result.minimum_singular_value) &&
    result.minimum_singular_value >= s.minimum_singular_value;
  result.target_reached = result.accepted && result.position_error <= s.position_tolerance &&
    result.orientation_error <= s.orientation_tolerance;
  return result;
}
} // namespace roscon_kinematics

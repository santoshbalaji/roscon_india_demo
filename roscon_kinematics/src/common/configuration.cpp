#include "roscon_kinematics/kinematics.hpp"
#include <cmath>

namespace roscon_kinematics
{
bool same_configuration(
  const Robot & robot, const Eigen::VectorXd & left,
  const Eigen::VectorXd & right)
{
  if (left.size() != robot.lower.size() || right.size() != left.size() ||
    !left.allFinite() || !right.allFinite()) {return false;}
  for (Eigen::Index joint = 0; joint < left.size(); ++joint) {
    const double difference = left[joint] - right[joint];
    if (robot.prismatic[joint]) {
      if (std::abs(difference) > 0.01) {return false;}
    } else if (std::abs(std::remainder(difference, 6.283185307179586)) > 0.05) {return false;}
  }
  return true;
}
bool same_configuration(
  const Eigen::VectorXd & left, const Eigen::VectorXd & right,
  double tolerance)
{
  if (left.size() != right.size() || !left.allFinite() || !right.allFinite()) {
    return false;
  }
  constexpr double full_turn = 6.283185307179586;
  for (Eigen::Index joint = 0; joint < left.size(); ++joint) {
    if (std::abs(std::remainder(left[joint] - right[joint], full_turn)) > tolerance) {
      return false;
    }
  }
  return true;
}
} // namespace roscon_kinematics

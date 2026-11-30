#pragma once
#include "roscon_kinematics/learned_seeds.hpp"

namespace roscon_kinematics
{
// Correct an MDN proposal locally with DLS; no IPOPT fallback.
Result refine(
  const Robot & robot, const Target & target, const Eigen::VectorXd & seed,
  const Settings & settings);
} // namespace roscon_kinematics

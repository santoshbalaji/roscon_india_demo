#pragma once
#include "roscon_kinematics/kinematics.hpp"
#include "roscon_kinematics/gpu_mdn.hpp"
#include <memory>
#include <cstdint>

namespace roscon_kinematics
{
// Pose features: XYZ followed by the first two rotation-matrix columns.
Eigen::VectorXd pose_features(const Target & target);
// Kinematic chain identity only; collision geometry is always checked separately.
std::string chain_signature(
  const std::string & xml, const std::string & base,
  const std::string & tip);

// A small, trained mixture-density network. It proposes seeds, never final IK.
class LearnedSeeds
{
public:
  LearnedSeeds(
    const std::string & file, const Robot & robot, const std::string & signature,
    const std::string & device = "cpu");
  std::vector<Eigen::VectorXd> generate(
    const Target & target, size_t count,
    uint32_t random_seed) const;

private:
  std::unique_ptr<GpuMdn> gpu_;
  Eigen::VectorXd lower_, upper_, input_mean_, input_scale_, hidden_bias_, output_bias_;
  Eigen::MatrixXd hidden_weights_, output_weights_;
  int components_ = 0;
};
} // namespace roscon_kinematics

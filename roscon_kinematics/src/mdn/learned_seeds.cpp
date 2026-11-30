#include "roscon_kinematics/learned_seeds.hpp"
#include <yaml-cpp/yaml.h>
#include <urdf/model.h>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>

namespace roscon_kinematics
{
Eigen::VectorXd pose_features(const Target & target)
{
  Eigen::VectorXd features(9);
  features << target.position, target.rotation.col(0), target.rotation.col(1);
  return features;
}
// Record geometry as well as joint names: weights cannot be reused for a different chain.
std::string chain_signature(
  const std::string & xml, const std::string & base,
  const std::string & tip)
{
  urdf::Model model;
  if (!model.initString(xml)) {throw std::runtime_error("Invalid training URDF");}
  std::ostringstream out;
  out << std::setprecision(17) << base << ":" << tip;
  auto link = model.getLink(tip);
  while (link && link->name != base) {
    const auto joint = link->parent_joint;
    if (!joint) {break;}
    const auto & origin = joint->parent_to_joint_origin_transform;
    out << "|" << joint->name << ":" << joint->type << ":"
        << origin.position.x << "," << origin.position.y << "," << origin.position.z << ":"
        << origin.rotation.x << "," << origin.rotation.y << "," << origin.rotation.z << "," <<
      origin.rotation.w
        << ":" << joint->axis.x << "," << joint->axis.y << "," << joint->axis.z;
    link = link->getParent();
  }
  if (!link || link->name != base) {throw std::runtime_error("Training chain not found");}
  return out.str();
}
namespace
{
Eigen::VectorXd vector(const YAML::Node & node, int size)
{
  if (!node.IsSequence() || node.size() != static_cast<size_t>(size)) {
    throw std::runtime_error("Wrong model vector dimension");
  }
  Eigen::VectorXd result(size);
  for (int i = 0; i < size; ++i) {
    result[i] = node[i].as<double>();
  }
  if (!result.allFinite()) {throw std::runtime_error("Nonfinite model values");}
  return result;
}
Eigen::MatrixXd matrix(const YAML::Node & node, int rows, int columns)
{
  if (!node.IsSequence() || node.size() != static_cast<size_t>(rows)) {
    throw std::runtime_error("Wrong model matrix dimension");
  }
  Eigen::MatrixXd result(rows, columns);
  for (int row = 0; row < rows; ++row) {
    result.row(row) = vector(node[row], columns).transpose();
  }
  return result;
}
} // namespace
LearnedSeeds::LearnedSeeds(
  const std::string & file, const Robot & robot,
  const std::string & signature, const std::string & device)
: lower_(robot.lower), upper_(robot.upper)
{
  if (device != "cpu" && device != "cuda") {
    throw std::runtime_error("MDN device must be cpu or cuda");
  }
  const auto model = YAML::LoadFile(file);
  if (model["format"].as<std::string>() != "roscon_mdn_v1" ||
    model["chain_signature"].as<std::string>() != signature ||
    model["joint_names"].as<std::vector<std::string>>() != robot.names)
  {
    throw std::runtime_error("Learned model is incompatible with this robot/chain");
  }
  const int dof = lower_.size();
  if (!vector(model["lower"], dof).isApprox(lower_, 1e-10) ||
    !vector(model["upper"], dof).isApprox(upper_, 1e-10))
  {
    throw std::runtime_error("Learned model joint bounds/margin do not match");
  }
  components_ = model["components"].as<int>();
  const int hidden = model["hidden_size"].as<int>();
  if (components_ < 1 || components_ > 32 || hidden < 1 || hidden > 512) {
    throw std::runtime_error("Invalid learned model architecture");
  }
  input_mean_ = vector(model["input_mean"], 9);
  input_scale_ = vector(model["input_scale"], 9);
  if ((input_scale_.array() <= 0.0).any()) {throw std::runtime_error("Invalid input scale");}
  hidden_weights_ = matrix(model["hidden_weights"], hidden, 9);
  hidden_bias_ = vector(model["hidden_bias"], hidden);
  const int outputs = components_ * (1 + 2 * dof);
  output_weights_ = matrix(model["output_weights"], outputs, hidden);
  output_bias_ = vector(model["output_bias"], outputs);
  if (device == "cuda") {
    std::vector<double> parameters;
    auto append = [&](const auto & values) {
        for (int row = 0; row < values.rows(); ++row) {
          for (int col = 0; col < values.cols(); ++col) {
            parameters.push_back(values(row, col));
          }
        }
      };
    append(hidden_weights_);
    append(hidden_bias_);
    append(output_weights_);
    append(output_bias_);
    gpu_ = std::make_unique<GpuMdn>();
    gpu_->initialize(hidden_bias_.size(), outputs, parameters);
  }
}
std::vector<Eigen::VectorXd> LearnedSeeds::generate(
  const Target & target, size_t count,
  uint32_t random_seed) const
{
  if (count < 1 || count > 128 || !target.position.allFinite() || !target.rotation.allFinite() ||
    !(target.rotation.transpose() * target.rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
    std::abs(target.rotation.determinant() - 1.0) > 1e-6)
  {
    throw std::runtime_error("Invalid learned IK target or candidate count (1..128)");
  }
  const Eigen::VectorXd input = (pose_features(target) - input_mean_).cwiseQuotient(input_scale_);
  Eigen::VectorXd output;
  if (gpu_) {
    const auto values = gpu_->infer(std::vector<double>(input.data(), input.data() + input.size()));
    output = Eigen::Map<const Eigen::VectorXd>(values.data(), values.size());
  } else {
    const Eigen::VectorXd hidden = (hidden_weights_ * input + hidden_bias_).array().tanh();
    output = output_weights_ * hidden + output_bias_;
  }
  if (!output.allFinite()) {throw std::runtime_error("Nonfinite learned inference output");}
  const int dof = lower_.size();
  const auto logits = output.head(components_);
  std::vector<double> weights(components_);
  for (int i = 0; i < components_; ++i) {
    weights[i] = std::exp(logits[i] - logits.maxCoeff());
  }
  std::vector<int> order(components_);
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {return weights[a] > weights[b];});
  std::mt19937 random(random_seed);
  std::discrete_distribution<int> choose(weights.begin(), weights.end());
  std::normal_distribution<double> noise(0.0, 1.0);
  std::vector<Eigen::VectorXd> seeds;
  for (size_t sample = 0; sample < count; ++sample) {
    // Try component means first, then sample the learned conditional distribution.
    const int component = sample < order.size() ? order[sample] : choose(random);
    Eigen::VectorXd joints(dof);
    for (int joint = 0; joint < dof; ++joint) {
      const int index = component * dof + joint;
      double value = std::tanh(output[components_ + index]);
      if (sample >= order.size()) {
        const double log_std = std::clamp(output[components_ + components_ * dof + index], -4.0,
            0.5);
        value += std::exp(log_std) * noise(random);
      }
      // Projection bounds only the proposal; kinematic and collision validation
      // are still required before it can be displayed.
      value = std::clamp(value, -0.999, 0.999);
      joints[joint] = lower_[joint] + 0.5 * (value + 1.0) * (upper_[joint] - lower_[joint]);
    }
    seeds.push_back(joints);
  }
  return seeds;
}
} // namespace roscon_kinematics

#include "roscon_planner/point_to_point_planner.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <random>
#include <stomp/stomp.h>

namespace roscon_planner
{
// The upstream STOMP library computes rollout probabilities and updates.
// This task supplies correlated noise, costs, and validated descent filtering.
class CollisionTask : public stomp::Task {
public:
  CollisionTask(
    const StateCheck & check,
    const std::function<double(const Eigen::VectorXd &)> & clearance,
    int points, const PointToPointSettings & settings)
  : check_(check), clearance_(clearance), settings_(settings), random_(42)
  {
    Eigen::MatrixXd acceleration = Eigen::MatrixXd::Zero(points - 2, points - 2);
    for (int i = 0; i < points - 2; ++i) {
      acceleration(i, i) = 2.0;
      if (i > 0) {
        acceleration(i, i - 1) = -1.0;
      }
      if (i + 1 < points - 2) {
        acceleration(i, i + 1) = -1.0;
      }
    }
    Eigen::MatrixXd precision = acceleration.transpose() * acceleration;
    precision.diagonal().array() += 1e-6;
    Eigen::MatrixXd covariance =
      precision.ldlt().solve(Eigen::MatrixXd::Identity(points - 2, points - 2));
    covariance /= covariance.diagonal().maxCoeff();
    Eigen::LLT<Eigen::MatrixXd> factor(covariance);
    if (factor.info() != Eigen::Success) {
      throw std::runtime_error("Cannot construct STOMP noise covariance");
    }
    noise_factor_ = factor.matrixL();
    // Normalize each column so filtering cannot amplify a constant update.
    update_filter_ = covariance;
    for (Eigen::Index i = 0; i < covariance.cols(); ++i) {
      update_filter_.col(i) /= covariance.col(i).sum();
    }
  }
  bool generateNoisyParameters(
    const Eigen::MatrixXd & parameters, std::size_t, std::size_t, int,
    int rollout, Eigen::MatrixXd & parameters_noise,
    Eigen::MatrixXd & noise) override
  {
    noise = Eigen::MatrixXd::Zero(parameters.rows(), parameters.cols());
    // Antithetic pairs avoid a random drift when all rollouts have similar cost.
    if (rollout % 2 == 1) {
      noise = -previous_noise_;
      parameters_noise = parameters + noise;
      return true;
    }
    std::normal_distribution<double> normal(0.0, 1.0);
    for (Eigen::Index joint = 0; joint < parameters.rows(); ++joint) {
      Eigen::VectorXd white(parameters.cols() - 2);
      for (Eigen::Index i = 0; i < white.size(); ++i) {
        white[i] = normal(random_);
      }
      noise.row(joint).segment(1, white.size()) =
        (settings_.noise_stddev * noise_factor_ * white).transpose();
    }
    previous_noise_ = noise;
    parameters_noise = parameters + noise;
    return true;
  }
  bool computeNoisyCosts(
    const Eigen::MatrixXd & parameters, std::size_t start, std::size_t count,
    int iteration, int, Eigen::VectorXd & costs, bool & valid) override
  {
    return computeCosts(parameters, start, count, iteration, costs, valid);
  }
  bool computeCosts(
    const Eigen::MatrixXd & parameters, std::size_t, std::size_t, int,
    Eigen::VectorXd & costs, bool & valid) override
  {
    if (!parameters.allFinite()) {
      return false;
    }
    costs = Eigen::VectorXd::Zero(parameters.cols());
    valid = true;
    for (Eigen::Index i = 0; i < parameters.cols(); ++i) {
      std::string reason;
      if (!check_(parameters.col(i), reason)) {
        costs[i] = 1000.0;
        valid = false;
      } else if (clearance_) {
        const double distance = clearance_(parameters.col(i));
        if (std::isnan(distance) || (std::isinf(distance) && distance < 0.0)) {
          throw std::runtime_error("Invalid clearance value");
        }
        const double deficit =
          std::max(0.0, settings_.clearance_margin - distance) / settings_.clearance_margin;
        costs[i] += 0.5 * deficit * deficit;
      }
      if (i > 0 && i + 1 < parameters.cols()) {
        costs[i] += 0.05 * (parameters.col(i - 1) - 2.0 * parameters.col(i) +
          parameters.col(i + 1)).squaredNorm();
      }
    }
    return true;
  }
  bool filterParameterUpdates(
    std::size_t, std::size_t, int, const Eigen::MatrixXd & parameters,
    Eigen::MatrixXd & updates) override
  {
    updates.col(0).setZero();
    updates.col(updates.cols() - 1).setZero();
    updates.middleCols(1, updates.cols() - 2) =
      (updates.middleCols(1, updates.cols() - 2) * update_filter_).eval();
    if (!updates.allFinite()) {
      return false;
    }
    const double largest = updates.cwiseAbs().maxCoeff();
    if (largest > 0.1) {
      updates *= 0.1 / largest;
    }
    Eigen::VectorXd costs;
    bool valid;
    if (!computeCosts(parameters, 0, parameters.cols(), 0, costs, valid)) {
      return false;
    }
    const double previous_cost = costs.sum();
    for (double step = 1.0; step >= 0.03125; step *= 0.5) {
      const Eigen::MatrixXd candidate = parameters + step * updates;
      if (!computeCosts(candidate, 0, candidate.cols(), 0, costs, valid)) {
        return false;
      }
      if (!valid || costs.sum() >= previous_cost - 1e-10) {
        continue;
      }
      Path path;
      for (Eigen::Index i = 0; i < candidate.cols(); ++i) {
        path.push_back(candidate.col(i));
      }
      if (validatePath(path, settings_.joint_step, check_).valid) {
        updates *= step;
        return true;
      }
    }
    updates.setZero();
    return true;
  }

private:
  StateCheck check_;
  std::function<double(const Eigen::VectorXd &)> clearance_;
  PointToPointSettings settings_;
  Eigen::MatrixXd update_filter_;
  Eigen::MatrixXd previous_noise_;
  Eigen::MatrixXd noise_factor_;
  std::mt19937 random_;
};
Path refineWithStomp(
  const Path & initial, const StateCheck & check,
  const PointToPointSettings & settings,
  const std::function<double(const Eigen::VectorXd &)> & clearance)
{
  if (!validatePath(initial, settings.joint_step, check).valid) {
    return {};
  }
  if (initial.size() < 3) {
    return initial;
  }
  stomp::StompConfiguration config{};
  config.num_iterations = settings.stomp_iterations;
  config.num_iterations_after_valid = settings.stomp_iterations;
  config.num_timesteps = initial.size();
  config.num_dimensions = initial.front().size();
  config.delta_t = 0.1;
  config.initialization_method = stomp::TrajectoryInitializations::LINEAR_INTERPOLATION;
  config.exponentiated_cost_sensitivity = 10.0;
  config.num_rollouts = settings.stomp_rollouts;
  config.max_rollouts = settings.stomp_rollouts;
  // Use the same discrete acceleration objective as CHOMP and the acceptance
  // filter, rather than adding the library's differently scaled control cost.
  config.control_cost_weight = 0.0;
  auto task = std::make_shared<CollisionTask>(check, clearance, config.num_timesteps, settings);
  stomp::Stomp optimizer(config, task);
  Eigen::MatrixXd seed(config.num_dimensions, config.num_timesteps);
  for (size_t i = 0; i < initial.size(); ++i) {
    seed.col(i) = initial[i];
  }
  Eigen::MatrixXd optimized;
  if (!optimizer.solve(seed, optimized) || !optimized.allFinite()) {
    return {};
  }
  Path result;
  for (Eigen::Index i = 0; i < optimized.cols(); ++i) {
    result.push_back(optimized.col(i));
  }
  return result;
}
} // namespace roscon_planner

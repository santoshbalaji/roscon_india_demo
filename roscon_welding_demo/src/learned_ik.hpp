#pragma once
#include <roscon_kinematics/mdn_solver.hpp>
#include <algorithm>
#include <limits>

// Reuse the trained flange model; convert requested TCP poses through the fixed tool transform.
class WeldingLearnedIk {
public:
  WeldingLearnedIk(const std::string & xml, const std::string & model,
    const roscon_kinematics::Robot & tcp, const Eigen::VectorXd & home)
  : tcp_(tcp), flange_(xml, "base_link", "flange", .01),
    learned_(model, flange_, roscon_kinematics::chain_signature(xml, "base_link", "flange"), "cuda") {
    const auto flange_pose = flange_.pose(home), tcp_pose = tcp_.pose(home);
    tool_rotation_ = flange_pose.rotation.transpose() * tcp_pose.rotation;
    tool_offset_ = flange_pose.rotation.transpose() * (tcp_pose.position - flange_pose.position);
    settings_.position_tolerance = .0001;
    settings_.orientation_tolerance = .001;
  }
  roscon_kinematics::Result solve(const roscon_kinematics::Target & target,
    const Eigen::VectorXd & current, bool tracking) {
    if (tracking) {
      ++tracking_calls;
      const auto result = roscon_kinematics::refine(tcp_, target, current, settings_);
      if (result.accepted && result.target_reached) {return result;}
    }
    roscon_kinematics::Target flange_target;
    flange_target.rotation = target.rotation * tool_rotation_.transpose();
    flange_target.position = target.position - flange_target.rotation * tool_offset_;
    ++inference_calls;
    auto seeds = learned_.generate(flange_target, 32, 42);
    std::sort(seeds.begin(), seeds.end(), [&](const auto & a, const auto & b) {
      return (a-current).squaredNorm() < (b-current).squaredNorm();
    });
    roscon_kinematics::Result best;
    double distance = std::numeric_limits<double>::infinity();
    for (const auto & seed : seeds) {
      const auto result = roscon_kinematics::refine(tcp_, target, seed, settings_);
      if (result.accepted && result.target_reached && (result.joints-current).squaredNorm() < distance) {
        best = result;
        distance = (result.joints-current).squaredNorm();
      }
    }
    return best; // No IPOPT or non-learned goal fallback.
  }
  size_t inference_calls = 0, tracking_calls = 0;
private:
  const roscon_kinematics::Robot & tcp_;
  roscon_kinematics::Robot flange_;
  roscon_kinematics::LearnedSeeds learned_;
  roscon_kinematics::Settings settings_;
  Eigen::Matrix3d tool_rotation_;
  Eigen::Vector3d tool_offset_;
};

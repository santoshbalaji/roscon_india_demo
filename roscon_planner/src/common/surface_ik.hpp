#pragma once
#include "roscon_planner/surface_planner.hpp"
#include <roscon_kinematics/mdn_solver.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>

namespace roscon_planner
{
// Node-side method selection. Solver libraries remain independent of each other.
class SurfaceIk {
public:
  SurfaceIk(
    rclcpp::Node & node, const std::string & xml, const std::string & base,
    const std::string & tip, const roscon_kinematics::Robot & robot,
    const roscon_kinematics::Settings & settings)
  : node_(node), robot_(robot), settings_(settings),
    signature_(roscon_kinematics::chain_signature(xml, base, tip))
  {
    default_method_ = node.declare_parameter<std::string>("surface_ik_method", "ipopt");
    model_file_ = node.declare_parameter<std::string>("learned_model", "");
    device_ = node.declare_parameter<std::string>("mdn_device", "cuda");
    if (default_method_ != "ipopt" && default_method_ != "mdn") {
      throw std::runtime_error("surface_ik_method must be ipopt or mdn");
    }
    if (device_ != "cpu" && device_ != "cuda") {
      throw std::runtime_error("mdn_device must be cpu or cuda");
    }
  }

  SurfaceIkMethod method(const std::string & requested)
  {
    const auto name = requested.empty() ? default_method_ : requested;
    if (name == "ipopt") {
      RCLCPP_INFO(node_.get_logger(), "[Surface IK] IPOPT, previous accepted joints first");
      return {};
    }
    if (name != "mdn") {throw std::runtime_error("Choose ipopt or mdn for surface IK");}
    // Lazy loading keeps IPOPT available if the MDN model or CUDA device is unavailable.
    if (!model_) {
      if (model_file_.empty()) {throw std::runtime_error("MDN requires learned_model");}
      model_ = std::make_unique<roscon_kinematics::LearnedSeeds>(
          model_file_, robot_, signature_, device_);
    }
    RCLCPP_INFO(node_.get_logger(),
        "[Surface IK] MDN (%s) + CPU DLS; local continuation first, no IPOPT fallback",
        device_.c_str());
    SurfaceIkMethod method;
    method.solve = [this](const auto & target, const auto & seed) {
        return roscon_kinematics::refine(robot_, target, seed, settings_);
      };
    method.proposals = [this](const auto & target, const auto & previous) {
        auto seeds = model_->generate(target, 24, 42);
      // Physical distance, without wrapping bounded joints, preserves branch preference.
        std::stable_sort(seeds.begin(), seeds.end(), [&](const auto & a, const auto & b) {
            return (a - previous).squaredNorm() < (b - previous).squaredNorm();
      });
        RCLCPP_INFO(node_.get_logger(), "[Surface MDN] Generated %zu recovery proposals",
          seeds.size());
        return seeds;
      };
    return method;
  }

private:
  rclcpp::Node & node_;
  const roscon_kinematics::Robot & robot_;
  roscon_kinematics::Settings settings_;
  std::string signature_, default_method_, model_file_, device_;
  std::unique_ptr<roscon_kinematics::LearnedSeeds> model_;
};
} // namespace roscon_planner

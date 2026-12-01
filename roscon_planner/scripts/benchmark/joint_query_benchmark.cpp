// One seeded query per process: for reproducible traditional-planner benchmarks.
#include <chrono>
#include <fstream>
#include <iostream>
#include <ompl/util/Console.h>
#include <ompl/util/RandomNumbers.h>
#include <roscon_planner/dual_planner.hpp>
#include <roscon_planner/joint_sampling.hpp>
#include <yaml-cpp/yaml.h>

std::string read(const std::string &file) {
  std::ifstream input(file);
  if (!input) {
    throw std::runtime_error("Cannot read " + file);
  }
  return {std::istreambuf_iterator<char>(input), {}};
}
Eigen::VectorXd vector(const YAML::Node &entry) {
  const auto values = entry.as<std::vector<double>>();
  return Eigen::Map<const Eigen::VectorXd>(values.data(), values.size());
}
int main(int argc, char **argv) {
  if (argc != 3) {
    return 2;
  }
  try {
    const auto job = YAML::LoadFile(argv[1]);
    ompl::RNG::setSeed(job["seed"].as<int>());
    ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);
    const auto arm = read(job["arm"].as<std::string>());
    const auto cell = read(job["cell"].as<std::string>());
    const auto environment = job["environment"].as<std::string>();
    const std::string backend = job["backend"].as<std::string>("fcl");
    roscon_planner::PointToPointSettings settings;
    settings.planning_seconds = job["budget"].as<double>(2.0);
    settings.joint_step = .01;
    settings.collision_device = job["device"].as<std::string>("cpu");
    roscon_planner::SurfaceSettings surface;
    surface.validation_joint_step = .01;
    roscon_planner::DualPlanner planner(arm, cell, environment, {}, settings, surface);
    const auto start = vector(job["start"]), goal = vector(job["goal"]);
    std::string why;
    const bool endpoints =
        planner.validState(start, backend, why) && planner.validState(goal, backend, why);
    const bool direct = endpoints && planner.validate({start, goal}, backend).valid;
    const auto begin = std::chrono::steady_clock::now();
    roscon_planner::PointToPointResult result;
    if (endpoints) {
      result = roscon_planner::sampleJointPath(
          start, {goal}, planner.lower, planner.upper,
          [&](const auto &q, auto &reason) { return planner.validState(q, backend, reason); }, {},
          settings, "rrt_connect", "none");
    } else {
      result.message = why;
    }
    const bool valid = result.success && planner.validate(result.path, "fcl").valid;
    YAML::Node output;
    output["success"] = valid;
    output["direct_valid"] = direct;
    output["message"] = result.message;
    output["seconds"] =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    output["sampled_states"] = result.sampled_states;
    output["samples_per_second"] = result.samples_per_second;
    output["search_seconds"] = result.search_seconds;
    output["search_budget_seconds"] = result.search_budget_seconds;
    output["lower"] = std::vector<double>(planner.lower.data(), planner.lower.data() + 12);
    output["upper"] = std::vector<double>(planner.upper.data(), planner.upper.data() + 12);
    output["path"] = YAML::Node(YAML::NodeType::Sequence);
    if (valid) {
      for (const auto &q : result.path) {
        output["path"].push_back(std::vector<double>(q.data(), q.data() + 12));
      }
    }
    std::ofstream file(argv[2]);
    file << output;
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}

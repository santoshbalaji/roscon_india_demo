#include "roscon_kinematics/learned_seeds.hpp"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>

int main(int argc, char **argv)
{
  if (argc != 7 && argc != 8) {
    std::cerr <<
      "Usage: generate_ik_data URDF BASE TIP OUTPUT_PREFIX SAMPLES RANDOM_SEED [JOINT_MARGIN]\n";
    return 1;
  }
  try {
    const int samples = std::stoi(argv[5]);
    if (samples < 100 || samples > 2000000) {
      throw std::runtime_error("Samples must be 100..2000000");
    }
    std::ifstream input(argv[1]);
    if (!input) {throw std::runtime_error("Cannot open URDF");}
    const std::string xml{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    roscon_kinematics::Robot robot(xml, argv[2], argv[3], argc == 8 ? std::stod(argv[7]) : 0.01);
    YAML::Node metadata;
    metadata["chain_signature"] = roscon_kinematics::chain_signature(xml, argv[2], argv[3]);
    metadata["joint_names"] = robot.names;
    metadata["lower"] = std::vector<double>(robot.lower.data(),
      robot.lower.data() + robot.lower.size());
    metadata["upper"] = std::vector<double>(robot.upper.data(),
      robot.upper.data() + robot.upper.size());
    metadata["data_seed"] = std::stoul(argv[6]);
    metadata["samples"] = samples;
    std::ofstream meta(std::string(argv[4]) + ".yaml");
    meta << metadata;
    std::ofstream data(std::string(argv[4]) + ".csv");
    if (!data || !meta) {throw std::runtime_error("Cannot write dataset prefix");}
    data << std::setprecision(17);
    std::mt19937 random(std::stoul(argv[6]));
    std::uniform_real_distribution<double> uniform(-0.999, 0.999);
    for (int row = 0; row < samples; ++row) {
      Eigen::VectorXd normalized(robot.lower.size()), joints(robot.lower.size());
      for (int j = 0; j < joints.size(); ++j) {
        normalized[j] = uniform(random);
        joints[j] = robot.lower[j] + 0.5 * (normalized[j] + 1.0) *
          (robot.upper[j] - robot.lower[j]);
      }
      const auto features = roscon_kinematics::pose_features(robot.pose(joints));
      for (int j = 0; j < features.size(); ++j) {
        data << features[j] << ',';
      }
      for (int j = 0; j < joints.size(); ++j) {
        data << normalized[j] << (j + 1 == joints.size() ? '\n' : ',');
      }
    }
    std::cout << "Generated " << samples <<
      " FK training pairs. Collision checks belong after IK refinement.\n";
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}

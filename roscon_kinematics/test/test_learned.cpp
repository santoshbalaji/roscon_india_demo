#include "roscon_kinematics/mdn_solver.hpp"
#include "roscon_kinematics/learned_seeds.hpp"
#include "roscon_collision/scene_checker.hpp"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <gtest/gtest.h>
#include <limits>

namespace
{
std::string xml()
{
  std::ifstream file(ABB_TEST_URDF);
  if (!file) {throw std::runtime_error("Missing robot fixture");}
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}
}
TEST(LearnedIK, MatchesTrainingInferenceAndSamplesReproducibly) {
  const auto description = xml();
  roscon_kinematics::Robot robot(description, "base_link", "flange", 0.01);
  roscon_kinematics::LearnedSeeds model(MDN_MODEL, robot,
    roscon_kinematics::chain_signature(description, "base_link", "flange"));
  const auto fixture = YAML::LoadFile(MDN_MODEL);
  roscon_kinematics::Target target;
  auto feature = fixture["reference_features"].as<std::vector<double>>();
  target.position = Eigen::Vector3d(feature[0], feature[1], feature[2]);
  target.rotation.col(0) = Eigen::Vector3d(feature[3], feature[4], feature[5]);
  target.rotation.col(1) = Eigen::Vector3d(feature[6], feature[7], feature[8]);
  target.rotation.col(2) = target.rotation.col(0).cross(target.rotation.col(1));
  const auto first = model.generate(target, 24, 42);
  const auto repeated = model.generate(target, 24, 42);
  const auto different = model.generate(target, 24, 43);
  ASSERT_EQ(first.size(), 24u);
  for (size_t i = 0; i < first.size(); ++i) {
    EXPECT_TRUE(first[i].isApprox(repeated[i], 1e-14));
    EXPECT_TRUE((first[i].array() >= robot.lower.array()).all());
    EXPECT_TRUE((first[i].array() <= robot.upper.array()).all());
    if (i < fixture["reference_seeds"].size()) {
      const auto expected = fixture["reference_seeds"][i].as<std::vector<double>>();
      EXPECT_TRUE(first[i].isApprox(Eigen::Map<const Eigen::VectorXd>(expected.data(),
        expected.size()), 1e-10));
    }
  }
  EXPECT_FALSE(first.back().isApprox(different.back()));
  EXPECT_THROW(model.generate(target, 0, 42), std::runtime_error);
  target.position.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(model.generate(target, 24, 42), std::runtime_error);
  EXPECT_THROW(roscon_kinematics::LearnedSeeds(MDN_MODEL, robot, "wrong chain"),
    std::runtime_error);
  roscon_kinematics::Robot wrong_margin(description, "base_link", "flange", 0.02);
  EXPECT_THROW(roscon_kinematics::LearnedSeeds(MDN_MODEL, wrong_margin,
      roscon_kinematics::chain_signature(description, "base_link", "flange")), std::runtime_error);
}
TEST(LearnedIK, RefinesDiverseSolutionsBeforeCollisionFiltering) {
  const auto description = xml();
  roscon_kinematics::Robot robot(description, "base_link", "flange", 0.01);
  roscon_kinematics::LearnedSeeds model(MDN_MODEL, robot,
    roscon_kinematics::chain_signature(description, "base_link", "flange"));
  roscon_collision::SceneChecker scene(description, ABB_SCENE, 0.06);
  Eigen::VectorXd start(6); start << 0.0, -0.2, -0.6, -1.0, 1.0, 0.0;
  const auto target = robot.pose(start);
  std::vector<Eigen::VectorXd> distinct;
  size_t valid_fcl = 0, valid_spheres = 0, valid_sdf = 0;
  for (const auto & seed : model.generate(target, 32, 42)) {
    const auto result = roscon_kinematics::refine(robot, target, seed, {});
    if (!result.accepted || !result.target_reached) {continue;}
    bool duplicate = false;
    for (const auto & q : distinct) {
      duplicate |= roscon_kinematics::same_configuration(q, result.joints);
    }
    if (duplicate) {continue;}
    distinct.push_back(result.joints);
    const std::vector<double> q(result.joints.data(), result.joints.data() + result.joints.size());
    valid_fcl += scene.check(robot.names, q, "fcl").collision_free();
    valid_spheres += scene.check(robot.names, q, "spheres").collision_free();
    valid_sdf += scene.check(robot.names, q, "sdf").collision_free();
    EXPECT_LE(result.position_error, 0.005);
    EXPECT_LE(result.orientation_error, 0.02);
  }
  std::cout << "Learned: " << distinct.size() << " distinct refined; collision-free: "
            << valid_fcl << " FCL / " << valid_spheres << " spheres / " << valid_sdf << " SDF\n";
  EXPECT_GE(distinct.size(), 2u);
  EXPECT_GE(valid_fcl, 2u);
  EXPECT_GE(valid_spheres, 1u);
  EXPECT_GE(valid_sdf, 1u);
}

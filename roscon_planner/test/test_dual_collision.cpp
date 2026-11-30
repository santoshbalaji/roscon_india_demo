#include <roscon_collision/scene_checker.hpp>
#include <roscon_kinematics/learned_seeds.hpp>
#include <fstream>
#include <gtest/gtest.h>
#include <cstdlib>

namespace {
std::string read(const std::string &name) {
  std::ifstream input(std::string(DUAL_FIXTURES) + "/" + name);
  if (!input) throw std::runtime_error("Missing dual fixture");
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}
}
TEST(DualCollision, FrozenOtherArmMatchesFullRobotCollisionChecks) {
  const std::string device = std::getenv("ROSCON_TEST_DEVICE") ? std::getenv("ROSCON_TEST_DEVICE") : "cpu";
  roscon_collision::SceneChecker full(read("world.urdf"), std::string(DUAL_FIXTURES)+"/world.yaml", .06, device);
  std::vector<std::string> names;
  for (int robot = 1; robot <= 2; ++robot)
    for (int joint = 1; joint <= 6; ++joint)
      names.push_back("robot_"+std::to_string(robot)+"_joint_"+std::to_string(joint));
  const std::vector<std::vector<double>> states{{0.,0.,0.,0.,0.,0.}, {.7,-.3,.5,-.8,.6,.4}, {1.5707963267948966,0.,0.,0.,0.,0.}};
  bool saw_inter_robot_collision = false;
  bool saw_environment_collision = false;
  for (int state = 0; state < 3; ++state) {
    auto left = states[state], right = states[state]; right[0] *= -1;
    for (int active = 0; active < 2; ++active) {
      const auto stem = "arm"+std::to_string(active)+"_"+std::to_string(state);
      const auto xml = read(stem+".urdf");
      roscon_kinematics::Robot robot(xml, "base_link", "flange", .01);
      // The fixed other robot does not change the active chain's learned model identity.
      roscon_kinematics::LearnedSeeds mdn(MDN_MODEL, robot,
        roscon_kinematics::chain_signature(xml, "base_link", "flange"), "cpu");
      roscon_collision::SceneChecker snapshot(xml, std::string(DUAL_FIXTURES)+"/"+stem+".yaml", .06, device);
      for (double offset : {0., -.3, .3}) {
        auto a = active == 0 ? left : right; a[0] += offset;
        auto all = active == 0 ? a : left;
        const auto b = active == 1 ? a : right;
        all.insert(all.end(), b.begin(), b.end());
        for (const std::string backend : {"fcl", "spheres", "sdf"}) {
          const auto expected = full.check(names, all, backend);
          const auto actual = snapshot.check(robot.names, a, backend);
          saw_environment_collision |= expected.environment_collision;
          EXPECT_EQ(actual.self_collision, expected.self_collision) << stem << backend << offset;
          EXPECT_EQ(actual.environment_collision, expected.environment_collision);
          for (const auto &pair : expected.pairs) {
            if (pair.find("robot_1_") != std::string::npos && pair.find("robot_2_") != std::string::npos) {
              saw_inter_robot_collision = true;
              EXPECT_TRUE(actual.self_collision);
            }
          }
        }
      }
    }
  }
  EXPECT_TRUE(saw_environment_collision);
  EXPECT_TRUE(saw_inter_robot_collision) << "Fixture must exercise a collision between the two arms";
}

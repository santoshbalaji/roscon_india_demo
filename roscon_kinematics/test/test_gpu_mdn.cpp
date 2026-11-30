#include "roscon_kinematics/learned_seeds.hpp"
#include <cstdlib>
#include <fstream>
#include <gtest/gtest.h>

TEST(GpuMdn, MatchesCpuForBothRobots)
{
  if (!std::getenv("ROSCON_TEST_CUDA")) {GTEST_SKIP() << "Set ROSCON_TEST_CUDA=1 to exercise CUDA";}
  for (bool track : {false, true}) {
    std::ifstream input(track ? TRACK_URDF : ABB_TEST_URDF);
    const std::string xml{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    const std::string base = track ? "track_base" : "base_link";
    roscon_kinematics::Robot robot(xml, base, "flange", 0.01);
    const auto signature = roscon_kinematics::chain_signature(xml, base, "flange");
    roscon_kinematics::LearnedSeeds cpu(track ? TRACK_MODEL : MDN_MODEL, robot, signature, "cpu");
    roscon_kinematics::LearnedSeeds gpu(track ? TRACK_MODEL : MDN_MODEL, robot, signature, "cuda");
    for (double offset : {-0.2, 0.0, 0.2}) {
      auto joints = Eigen::VectorXd::Zero(robot.names.size()).eval();
      joints[0] = offset;
      const auto target = robot.pose(joints);
      const auto expected = cpu.generate(target, 24, 42);
      const auto actual = gpu.generate(target, 24, 42);
      ASSERT_EQ(actual.size(), expected.size());
      for (size_t i = 0; i < actual.size(); ++i) {
        EXPECT_LT((actual[i] - expected[i]).norm(), 1e-10);
      }
    }
  }
}

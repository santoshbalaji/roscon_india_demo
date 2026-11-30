#include "roscon_kinematics/multi_seed.hpp"
#include "roscon_kinematics/learned_seeds.hpp"
#include <gtest/gtest.h>
#include <fstream>
#include <iterator>

TEST(Track, LinearJointChangesPositionWithoutChangingOrientation)
{
  std::ifstream stream(TRACK_URDF);
  const std::string xml{std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
  roscon_kinematics::Settings settings;
  roscon_kinematics::Robot robot(xml, "track_base", "flange", settings.joint_margin);
  ASSERT_EQ(robot.names.size(), 7u);
  EXPECT_EQ(robot.names.front(), "track_joint");
  EXPECT_TRUE(robot.prismatic.front());
  Eigen::VectorXd q = Eigen::VectorXd::Zero(7);
  const auto start = robot.pose(q);
  q[0] = 0.3;
  const auto moved = robot.pose(q);
  EXPECT_NEAR(moved.position.y() - start.position.y(), 0.3, 1e-10);
  EXPECT_NEAR((moved.rotation - start.rotation).norm(), 0.0, 1e-10);
  const auto jacobian = robot.jacobian(q, 1.0);
  EXPECT_NEAR(jacobian(1, 0), 1.0, 1e-10);
  EXPECT_NEAR(jacobian.bottomRows(3).col(0).norm(), 0.0, 1e-10);
  auto other = q;
  other[0] += 0.02;
  EXPECT_FALSE(roscon_kinematics::same_configuration(robot, q, other));
  other = q;
  other[1] += 6.283185307179586;
  EXPECT_TRUE(roscon_kinematics::same_configuration(robot, q, other));
  const auto result = roscon_kinematics::solve(robot, moved, Eigen::VectorXd::Zero(7), settings);
  EXPECT_TRUE(result.target_reached);
  roscon_kinematics::LearnedSeeds model(TRACK_MODEL, robot,
    roscon_kinematics::chain_signature(xml, "track_base", "flange"));
  const auto candidates = model.generate(moved, 24, 42);
  ASSERT_EQ(candidates.size(), 24u);
  for (const auto & candidate : candidates) {
    EXPECT_EQ(candidate.size(), 7);
    EXPECT_TRUE((candidate.array() >= robot.lower.array()).all());
    EXPECT_TRUE((candidate.array() <= robot.upper.array()).all());
  }
}

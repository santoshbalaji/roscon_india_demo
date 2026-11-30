#include "roscon_kinematics/mdn_solver.hpp"
#include "robot_fixture.hpp"
#include <gtest/gtest.h>
#include <limits>

TEST(MdnCorrection, ValidatesConvergenceAndRejectsInvalidResults) {
  using namespace roscon_kinematics;
  Settings settings;
  Robot robot(test_robot(), "base", "link5", settings.joint_margin);
  auto q = seed();
  auto target = robot.pose(q);
  EXPECT_EQ(refine(robot, target, q, settings).joints, q);
  q[0] += 0.2;
  q[2] -= 0.2;
  auto result = refine(robot, target, q, settings);
  ASSERT_TRUE(result.target_reached);
  EXPECT_LE(result.position_error, settings.position_tolerance);
  EXPECT_LE(result.orientation_error, settings.orientation_tolerance);
  EXPECT_TRUE((result.joints.array() >= robot.lower.array()).all());
  EXPECT_TRUE((result.joints.array() <= robot.upper.array()).all());
  settings.minimum_singular_value = 10.0;
  EXPECT_FALSE(refine(robot, target, q, settings).target_reached);
  settings.minimum_singular_value = 0.05;
  target.position.x() = 10.0;
  EXPECT_FALSE(refine(robot, target, q, settings).target_reached);
  q[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(refine(robot, target, q, settings), std::runtime_error);
}

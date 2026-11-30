#include "roscon_kinematics/solver.hpp"
#include <gtest/gtest.h>
#include <limits>

#include "robot_fixture.hpp"

TEST(Singularity, MatrixFactorMatchesSingularValueBound) {
  Eigen::MatrixXd jac = Eigen::MatrixXd::Identity(6, 6);
  Eigen::Matrix<double, 6, 6> factor =
    std::sqrt(1.0 - 0.04) * Eigen::Matrix<double, 6, 6>::Identity();
  EXPECT_LT(roscon_kinematics::factor_residual(jac, factor, 0.2).norm(), 1e-12);
  jac(5, 5) = 0.0;
  // A negative diagonal cannot equal a diagonal of L L^T.
  EXPECT_LT(roscon_kinematics::factor_residual(jac, Eigen::Matrix<double, 6, 6>::Zero(), 0.2)[20],
            0.0);
}
TEST(Solver, ReachesNearbyPoseAndHonorsConstraints) {
  roscon_kinematics::Settings settings;
  roscon_kinematics::Robot robot(test_robot(), "base", "link5", settings.joint_margin);
  Eigen::VectorXd desired = seed();
  desired[0] += 0.15;
  desired[2] -= 0.1;
  auto result = roscon_kinematics::solve(robot, robot.pose(desired), seed(), settings);
  ASSERT_TRUE(result.accepted) << result.solver_status;
  EXPECT_TRUE(result.target_reached);
  EXPECT_LT(result.position_error, settings.position_tolerance);
  EXPECT_LT(result.orientation_error, settings.orientation_tolerance);
  EXPECT_GE(result.minimum_singular_value, settings.minimum_singular_value);
  EXPECT_TRUE((result.joints.array() >= robot.lower.array()).all());
  EXPECT_TRUE((result.joints.array() <= robot.upper.array()).all());
}
TEST(Solver, UnreachableTargetIsNotReportedReached) {
  roscon_kinematics::Settings settings;
  roscon_kinematics::Robot robot(test_robot(), "base", "link5", settings.joint_margin);
  auto target = robot.pose(seed());
  target.position.x() = 10.0;
  auto result = roscon_kinematics::solve(robot, target, seed(), settings);
  EXPECT_FALSE(result.target_reached);
  if (result.accepted) {
    EXPECT_GE(result.minimum_singular_value, settings.minimum_singular_value);
  }
}
TEST(Solver, ImpossibleSingularityMarginIsRejected) {
  roscon_kinematics::Settings settings;
  settings.minimum_singular_value = 10.0;
  settings.max_iterations = 30;
  roscon_kinematics::Robot robot(test_robot(), "base", "link5", settings.joint_margin);
  auto result = roscon_kinematics::solve(robot, robot.pose(seed()), seed(), settings);
  EXPECT_FALSE(result.accepted);
}
TEST(Solver, InvalidInputIsRejected) {
  roscon_kinematics::Settings settings;
  roscon_kinematics::Robot robot(test_robot(), "base", "link5", settings.joint_margin);
  auto target = robot.pose(seed());
  auto bad = seed();
  bad[0] = 4;
  EXPECT_THROW(roscon_kinematics::solve(robot, target, bad, settings), std::runtime_error);
  target.rotation.setZero();
  EXPECT_THROW(roscon_kinematics::solve(robot, target, seed(), settings), std::runtime_error);
  EXPECT_THROW(roscon_kinematics::Robot(test_robot(), "missing", "link5", 0.01),
               std::runtime_error);
}

TEST(Solver, DirectCandidateValidation) {
  using namespace roscon_kinematics;
  Settings settings;
  Robot robot(test_robot(), "base", "link5", settings.joint_margin);
  const auto q = seed();
  auto target = robot.pose(q);
  auto result = evaluate(robot, target, q, settings);
  ASSERT_TRUE(result.target_reached);
  EXPECT_EQ(result.solver_status, -999); // No optimizer was called.
  EXPECT_EQ(result.joints, q);
  target.position.x() += 0.1;
  EXPECT_FALSE(evaluate(robot, target, q, settings).target_reached);
  target = robot.pose(q);
  settings.minimum_singular_value = 10.0;
  EXPECT_FALSE(evaluate(robot, target, q, settings).accepted);
  settings.minimum_singular_value = 0.05;
  auto invalid = q;
  invalid[0] = robot.upper[0] + 0.01;
  EXPECT_FALSE(evaluate(robot, target, invalid, settings).accepted);
  invalid[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(evaluate(robot, target, invalid, settings).accepted);
  EXPECT_FALSE(evaluate(robot, target, Eigen::VectorXd::Zero(2), settings).accepted);
}

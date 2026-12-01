#include <gtest/gtest.h>
#include <roscon_planner/joint_sampling.hpp>
#include <limits>
#include <thread>
#include <chrono>

TEST(JointSampling, RejectsPathAcrossCollisionBarrier)
{
  Eigen::VectorXd start = Eigen::VectorXd::Constant(1, -.5),
                  goal = Eigen::VectorXd::Constant(1, .5);
  auto low = Eigen::VectorXd::Constant(1, -1), high = Eigen::VectorXd::Constant(1, 1);
  roscon_planner::PointToPointSettings settings;
  settings.planning_seconds = .05;
  settings.joint_step = .01;
  auto result = roscon_planner::sampleJointPath(
    start, {goal}, low, high,
    [](const Eigen::VectorXd & q, std::string & why) {
      why = "Wall";
      return std::abs(q[0]) > .1;
    },
    {}, settings, "rrt_connect", "none");
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.path.empty());
}
TEST(JointSampling, RrtConnectBudgetOverrideAndSearchCounters) {
  Eigen::VectorXd start = Eigen::VectorXd::Constant(1, -.5), goal = Eigen::VectorXd::Constant(1, .5);
  auto low = Eigen::VectorXd::Constant(1, -1), high = Eigen::VectorXd::Constant(1, 1);
  roscon_planner::PointToPointSettings settings;
  settings.planning_seconds = .1;
  settings.rrt_connect_seconds = .2;
  auto check = [](const Eigen::VectorXd &, std::string &) {return true;};
  auto result = roscon_planner::sampleJointPath(start, {goal}, low, high, check, {}, settings, "rrt_connect", "none");
  EXPECT_TRUE(result.success);
  EXPECT_DOUBLE_EQ(result.search_budget_seconds, .2);
  EXPECT_GT(result.sampled_states, 0u);
  EXPECT_GT(result.samples_per_second, 0.0);
  settings.rrt_connect_seconds = 0;
  result = roscon_planner::sampleJointPath(start, {goal}, low, high, check, {}, settings, "rrt_connect", "none");
  EXPECT_DOUBLE_EQ(result.search_budget_seconds, .1);
  settings.rrt_connect_seconds = std::numeric_limits<double>::quiet_NaN();
  result = roscon_planner::sampleJointPath(start, {goal}, low, high, check, {}, settings, "rrt_connect", "none");
  EXPECT_FALSE(result.success);
}

TEST(JointSampling, SlowChecksDoNotOverrunSimplificationBudget) {
  const Eigen::VectorXd start = Eigen::VectorXd::Constant(1, -.5);
  const Eigen::VectorXd goal = Eigen::VectorXd::Constant(1, .5);
  const Eigen::VectorXd low = Eigen::VectorXd::Constant(1, -1);
  const Eigen::VectorXd high = Eigen::VectorXd::Constant(1, 1);
  roscon_planner::PointToPointSettings settings;
  settings.rrt_connect_seconds = 3;
  settings.joint_step = .01;
  const auto result = roscon_planner::sampleJointPath(start, {goal}, low, high,
    [](const Eigen::VectorXd &, std::string &) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      return true;
    }, {}, settings, "rrt_connect", "none");
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_LT(result.simplify_seconds, .5);
  EXPECT_TRUE(result.path.front().isApprox(start));
  EXPECT_TRUE(result.path.back().isApprox(goal));
  EXPECT_GT(result.checked_states, 40u);
}

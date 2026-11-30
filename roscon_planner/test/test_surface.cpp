#include "roscon_planner/surface_planner.hpp"
#include <fstream>
#include <gtest/gtest.h>
#include <limits>

namespace
{
std::string xml()
{
  std::ifstream input(ABB_URDF);
  if (!input) {throw std::runtime_error("Missing test URDF");}
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}
Eigen::VectorXd initial()
{
  Eigen::VectorXd q(6);
  q << 0.0, -0.2, -0.6, -1.0, 1.0, 0.0;
  return q;
}
roscon_planner::SurfacePlanner planner(const roscon_planner::SurfaceSettings & settings = {})
{
  return {xml(), TEST_ENVIRONMENT, "base_link", "flange", {}, settings};
}
}
TEST(SurfacePlanner, FollowsOrderedPosesWithContinuousSeedsAndBoundedSmoothTiming) {
  auto p = planner();
  const auto start = initial();
  std::vector<roscon_kinematics::Target> targets;
  for (double offset : {0.06, 0.12, 0.18}) {
    auto q = start;
    q[0] += offset;
    q[5] += offset * 0.5;
    targets.push_back(p.robot().pose(q));
  }
  const auto result = p.plan(start, targets);
  ASSERT_TRUE(result.success) << result.message;
  ASSERT_GT(result.trajectory.size(), 3u);
  EXPECT_TRUE(result.trajectory.front().positions.isApprox(start));
  EXPECT_DOUBLE_EQ(result.trajectory.front().time, 0.0);
  EXPECT_TRUE(result.trajectory.front().velocities.isZero());
  EXPECT_TRUE(result.trajectory.back().velocities.isZero());
  EXPECT_TRUE(result.trajectory.back().accelerations.isZero());
  roscon_planner::StateValidator validator(xml(), TEST_ENVIRONMENT, "base_link", "flange", {},
    "cpu");
  for (size_t i = 1; i < result.trajectory.size(); ++i) {
    const auto & sample = result.trajectory[i];
    const auto & before = result.trajectory[i - 1];
    EXPECT_GT(sample.time, before.time);
    EXPECT_LE(sample.time - before.time, 0.02000001);
    EXPECT_LE(sample.velocities.cwiseAbs().maxCoeff(), 0.50000001);
    EXPECT_LE(sample.accelerations.cwiseAbs().maxCoeff(), 1.00000001);
    EXPECT_LE((sample.positions - before.positions).cwiseAbs().maxCoeff(), 0.2);
    // Stay on the same nearby branch, including wrist joints.
    EXPECT_LT((sample.positions - start).norm(), 0.35);
    std::string reason;
    EXPECT_TRUE(validator.validState(sample.positions, "fcl", reason)) << reason;
  }
  size_t cursor = 0;
  for (const auto & target : targets) {
    bool found = false;
    for (; cursor < result.trajectory.size(); ++cursor) {
      const auto pose = p.robot().pose(result.trajectory[cursor].positions);
      if ((pose.position - target.position).norm() <= 0.005 &&
        Eigen::AngleAxisd(target.rotation.transpose() * pose.rotation).angle() <= 0.02)
      {
        found = true;
        break;
      }
    }
    EXPECT_TRUE(found) << "Missing ordered waypoint";
  }
  // A later request starts from its explicit state, never the last planned endpoint.
  const auto repeat = p.plan(start, {p.robot().pose(start)});
  ASSERT_TRUE(repeat.success) << repeat.message;
  EXPECT_TRUE(repeat.trajectory.front().positions.isApprox(start));
}
TEST(SurfacePlanner, HandlesOrientationOnlyAndDuplicateWaypoints) {
  auto p = planner();
  auto goal = initial();
  goal[5] += 0.15;
  const auto target = p.robot().pose(goal);
  const auto result = p.plan(initial(), {target, target});
  ASSERT_TRUE(result.success) << result.message;
  const auto actual = p.robot().pose(result.trajectory.back().positions);
  EXPECT_LT(Eigen::AngleAxisd(actual.rotation.transpose() * target.rotation).angle(), 0.02);
  for (size_t i = 1; i < result.trajectory.size(); ++i) {
    EXPECT_GT(result.trajectory[i].time, result.trajectory[i - 1].time);
}
}
TEST(SurfacePlanner, RejectsUnreachableWaypointWithoutPartialOutput) {
  auto p = planner();
  auto good = p.robot().pose(initial());
  auto bad = good;
  bad.position.x() = 100.0;
  const auto result = p.plan(initial(), {good, bad});
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failed_waypoint, 1);
  EXPECT_TRUE(result.trajectory.empty());
}
TEST(SurfacePlanner, RejectsJointJumpRatherThanSwitchingBranch) {
  roscon_planner::SurfaceSettings settings;
  settings.max_joint_step = 0.00001;
  settings.max_subdivisions = 0;
  auto p = planner(settings);
  auto q = initial();
  q[0] += 0.1;
  const auto result = p.plan(initial(), {p.robot().pose(q)});
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failed_waypoint, 0);
  EXPECT_TRUE(result.trajectory.empty());
  EXPECT_NE(result.message.find("joint jump"), std::string::npos);
}
TEST(SurfacePlanner, EnforcesBudgetsAndRejectsMalformedInput) {
  roscon_planner::SurfaceSettings settings;
  settings.max_output_points = 2;
  auto p = planner(settings);
  auto q = initial(); q[0] += 0.1;
  auto result = p.plan(initial(), {p.robot().pose(q)});
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.trajectory.empty());
  EXPECT_FALSE(p.plan(initial(), {}).success);
  EXPECT_FALSE(p.plan(Eigen::VectorXd::Zero(2), {p.robot().pose(q)}).success);
  auto bad = p.robot().pose(q); bad.rotation.setZero();
  EXPECT_FALSE(p.plan(initial(), {bad}).success);
  bad = p.robot().pose(q); bad.position.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(p.plan(initial(), {bad}).success);
  settings.max_velocity = 0;
  EXPECT_THROW(planner(settings), std::runtime_error);
}
TEST(SurfacePlanner, RejectsCollidingStart) {
  roscon_planner::SurfacePlanner p(xml(), BLOCKED_ENVIRONMENT, "base_link", "flange");
  const auto result = p.plan(initial(), {p.robot().pose(initial())});
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.trajectory.empty());
}

TEST(SurfacePlanner, SubdividesBeforeAcceptingLargerJointChanges) {
  roscon_planner::SurfaceSettings settings;
  settings.translation_step = 1.0;
  settings.rotation_step = 1.0;
  settings.max_joint_step = 0.015;
  auto p = planner(settings);
  auto q = initial(); q[0] += 0.12;
  const auto result = p.plan(initial(), {p.robot().pose(q)});
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_GT(result.ik_calls, 1u);
  for (size_t i = 1; i < result.trajectory.size(); ++i) {
    EXPECT_LE((result.trajectory[i].positions -
      result.trajectory[i - 1].positions).cwiseAbs().maxCoeff(),
              settings.max_joint_step);
}
}

TEST(SurfacePlanner, UsesSelectedMethodAndRecoveryWithoutIpoptFallback) {
  roscon_planner::SurfaceSettings settings;
  settings.max_subdivisions = 0;
  auto p = planner(settings);
  const auto start = initial();
  roscon_planner::SurfaceIkMethod method;
  size_t corrections = 0, proposals = 0;
  method.solve = [&](const auto & target, const auto & seed) {
      ++corrections;
    // Reject the continuation seed to force the supplied proposal generator.
      if (corrections == 1) {
        return roscon_kinematics::Result{};
      }
      return roscon_kinematics::evaluate(p.robot(), target, seed, {});
    };
  method.proposals = [&](const auto &, const auto & previous) {
      ++proposals;
      EXPECT_TRUE(previous.isApprox(start));
      return roscon_planner::Path{start};
    };
  const auto result = p.plan(start, {p.robot().pose(start)}, "fcl", method);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_EQ(proposals, 1u);
  EXPECT_EQ(corrections, 2u);
  EXPECT_EQ(result.ik_calls, corrections);
  // No hidden IPOPT recovery when the selected method rejects every proposal.
  method.solve = [](const auto &, const auto &) {return roscon_kinematics::Result{};};
  const auto failed = p.plan(start, {p.robot().pose(start)}, "fcl", method);
  EXPECT_FALSE(failed.success);
  EXPECT_TRUE(failed.trajectory.empty());
}

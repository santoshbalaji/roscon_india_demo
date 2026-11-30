#include "roscon_planner/dual_planner.hpp"
#include <gtest/gtest.h>
#include <fstream>
#include <cstdlib>

namespace
{
std::string read(const std::string & name)
{
  std::ifstream stream(std::string(DUAL_FIXTURES) + "/" + name);
  return {std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
}
}
TEST(DualPlanner, ChecksInterArmCollisionThroughoutTwelveJointEdges)
{
  roscon_planner::PointToPointSettings settings;
  settings.collision_device =
    std::getenv("ROSCON_TEST_DEVICE") ? std::getenv("ROSCON_TEST_DEVICE") : "cpu";
  roscon_planner::DualPlanner planner(read("arm.urdf"), read("world.urdf"),
    std::string(DUAL_FIXTURES) + "/clear_world.yaml", {}, settings, {});
  Eigen::VectorXd start = Eigen::VectorXd::Zero(12), goal = start, middle = start;
  goal[0] = 2.8; goal[6] = -2.8;
  middle[0] = 1.5707963267948966; middle[6] = -middle[0];
  for (const std::string backend : {"fcl", "spheres", "sdf"}) {
    std::string reason;
    ASSERT_TRUE(planner.validState(start, backend, reason)) << reason;
    ASSERT_TRUE(planner.validState(goal, backend, reason)) << reason;
    EXPECT_FALSE(planner.validState(middle, backend, reason));
    EXPECT_NE(reason.find("robot_1_"), std::string::npos) << reason;
    EXPECT_NE(reason.find("robot_2_"), std::string::npos) << reason;
    EXPECT_FALSE(planner.validate({start, goal}, backend).valid);
    EXPECT_FALSE(planner.validState(Eigen::VectorXd::Zero(6), backend, reason));
    auto bad = start; bad[7] = 100.0;
    EXPECT_FALSE(planner.validState(bad, backend, reason));

  }
}

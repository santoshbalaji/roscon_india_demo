#include "common/surface_ik.hpp"
#include <gtest/gtest.h>
#include <cstdlib>
#include <fstream>

TEST(SurfaceIk, UsesNeuralRecoveryWithoutCallingIpopt) {
  rclcpp::init(0, nullptr);
  {
    std::ifstream input(ABB_URDF);
    const std::string xml{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    roscon_kinematics::Robot robot(xml, "base_link", "flange", 0.01);
    const std::string device = std::getenv("ROSCON_TEST_DEVICE") ?
      std::getenv("ROSCON_TEST_DEVICE") : "cpu";
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("learned_model", MDN_MODEL),
        rclcpp::Parameter("mdn_device", device), rclcpp::Parameter("surface_ik_method", "mdn")});
    rclcpp::Node node("surface_ik_test", options);
    roscon_planner::SurfaceIk selector(node, xml, "base_link", "flange", robot, {});
    EXPECT_FALSE(selector.method("ipopt").solve);
    EXPECT_THROW(selector.method("unknown"), std::runtime_error);
    const auto method = selector.method(""); // The node default selects MDN.
    Eigen::VectorXd previous(6);
    previous << 0.0, -0.2, -0.6, -1.0, 1.0, 0.0;
    const auto target = robot.pose(previous);
    const auto seeds = method.proposals(target, previous);
    EXPECT_EQ(seeds.size(), 24u);
    double last_distance = -1.0;
    size_t valid = 0;
    for (const auto & seed : seeds) {
      const double distance = (seed - previous).squaredNorm();
      EXPECT_GE(distance, last_distance);
      last_distance = distance;
      const auto result = method.solve(target, seed);
      EXPECT_EQ(result.solver_status, -999); // DLS never enters IPOPT.
      valid += result.target_reached;
    }
    EXPECT_GT(valid, 0u);
    // A bad checkpoint must not disable the independent IPOPT choice.
    options.parameter_overrides({rclcpp::Parameter("learned_model", "/missing/checkpoint.json")});
    rclcpp::Node unavailable("surface_ik_missing_test", options);
    roscon_planner::SurfaceIk missing(unavailable, xml, "base_link", "flange", robot, {});
    EXPECT_FALSE(missing.method("ipopt").solve);
    EXPECT_THROW(missing.method("mdn"), std::exception);
  }
  rclcpp::shutdown();
}

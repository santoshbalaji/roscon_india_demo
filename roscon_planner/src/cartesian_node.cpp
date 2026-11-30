#include "cartesian_messages.hpp"
#include <fstream>
#include <iterator>
#include <rclcpp/rclcpp.hpp>
#include <roscon_msgs/srv/plan_cartesian.hpp>

namespace roscon_planner {
class CartesianNode : public rclcpp::Node {
public:
  CartesianNode() : Node("roscon_cartesian_planner") {
    const auto file = declare_parameter<std::string>("urdf_file", "");
    const auto environment = declare_parameter<std::string>("environment_file", "");
    base_ = declare_parameter<std::string>("base_link", "base_link");
    const auto tip = declare_parameter<std::string>("tip_link", "flange");
    backend_ = declare_parameter<std::string>("collision_backend", "fcl");
    if (!Planner::knownBackend(backend_)) throw std::runtime_error("Invalid collision_backend");
    roscon_kinematics::Settings ik;
    ik.position_tolerance = declare_parameter("position_tolerance", ik.position_tolerance);
    ik.orientation_tolerance = declare_parameter("orientation_tolerance", ik.orientation_tolerance);
    ik.minimum_singular_value = declare_parameter("minimum_singular_value", ik.minimum_singular_value);
    ik.joint_margin = declare_parameter("joint_margin", ik.joint_margin);
    ik.posture_weight = declare_parameter("posture_weight", ik.posture_weight);
    ik.max_iterations = declare_parameter("max_iterations", ik.max_iterations);
    CartesianSettings settings;
    settings.translation_step = declare_parameter("translation_step", settings.translation_step);
    settings.rotation_step = declare_parameter("rotation_step", settings.rotation_step);
    settings.max_joint_step = declare_parameter("max_joint_step", settings.max_joint_step);
    settings.validation_joint_step = declare_parameter("validation_joint_step", settings.validation_joint_step);
    settings.max_velocity = declare_parameter("max_velocity", settings.max_velocity);
    settings.max_acceleration = declare_parameter("max_acceleration", settings.max_acceleration);
    settings.sample_period = declare_parameter("sample_period", settings.sample_period);
    settings.max_subdivisions = declare_parameter("max_subdivisions", settings.max_subdivisions);
    settings.max_ik_calls = declare_parameter("max_ik_calls", settings.max_ik_calls);
    settings.max_output_points = declare_parameter("max_output_points", settings.max_output_points);
    std::ifstream input(file);
    if (!input) throw std::runtime_error("Cannot read urdf_file");
    const std::string xml{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    planner_ = std::make_unique<CartesianPlanner>(xml, environment, base_, tip, ik, settings);
    publisher_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "cartesian_planner/trajectory", rclcpp::QoS(1).transient_local());
    service_ = create_service<roscon_msgs::srv::PlanCartesian>("cartesian_planner/plan",
        [this](const std::shared_ptr<roscon_msgs::srv::PlanCartesian::Request> request,
               std::shared_ptr<roscon_msgs::srv::PlanCartesian::Response> response) {
          response->failed_waypoint = -1;
          try {
            const auto &names = planner_->robot().names;
            const auto start = startJoints(request->start, names);
            const auto targets = cartesianTargets(request->waypoints, base_, response->failed_waypoint);
            const auto result = planner_->plan(start, targets, backend_);
            response->success = result.success;
            response->message = result.message;
            response->failed_waypoint = result.failed_waypoint;
            response->trajectory = cartesianTrajectory(result, names, base_);
          } catch (const std::exception &error) {
            response->success = false;
            response->message = error.what();
            response->trajectory = trajectory_msgs::msg::JointTrajectory{};
          }
          // Clear the latched output on failure; never leave a stale successful plan.
          publisher_->publish(response->trajectory);
          RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
        });
    RCLCPP_INFO(get_logger(), "Surface planner ready: cartesian_planner/plan (frame %s)", base_.c_str());
  }
private:
  std::string base_, backend_;
  std::unique_ptr<CartesianPlanner> planner_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr publisher_;
  rclcpp::Service<roscon_msgs::srv::PlanCartesian>::SharedPtr service_;
};
} // namespace roscon_planner
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<roscon_planner::CartesianNode>()); }
  catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("roscon_cartesian_planner"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

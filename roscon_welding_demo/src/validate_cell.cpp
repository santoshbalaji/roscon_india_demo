#include <ament_index_cpp/get_package_share_directory.hpp>
#include <fstream>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <roscon_planner/point_to_point_planner.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <yaml-cpp/yaml.h>

struct Waypoint {
  Eigen::VectorXd joints;
  Eigen::Vector3d tcp;
  double seconds;
  bool weld;
  std::string label;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>("welding_demo");
    const bool play = node->declare_parameter("play", false);
    const auto package = ament_index_cpp::get_package_share_directory("roscon_welding_demo");
    const auto description = ament_index_cpp::get_package_share_directory("roscon_description");
    std::ifstream input(description + "/urdf/irb1300_welding.urdf");
    if (!input) throw std::runtime_error("Cannot read welding robot URDF");
    const std::string xml((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    roscon_kinematics::Settings ik;
    roscon_planner::PointToPointSettings settings;
    settings.joint_step = 0.01;
    roscon_planner::PointToPointPlanner planner(xml, package + "/config/environment.yaml", "base_link", "tcp", ik, settings);
    std::vector<Waypoint> points;
    roscon_planner::Path path;
    for (const auto &entry : YAML::LoadFile(package + "/config/weld_path.yaml")["waypoints"]) {
      const auto q = entry["joints"].as<std::vector<double>>();
      const auto xyz = entry["tcp"].as<std::vector<double>>();
      const double seconds = entry["seconds"].as<double>();
      if (q.size() != 6 || xyz.size() != 3 || !std::isfinite(seconds) || seconds <= 0)
        throw std::runtime_error("Invalid waypoint dimensions or duration");
      Waypoint point{Eigen::Map<const Eigen::VectorXd>(q.data(), 6),
                     Eigen::Vector3d(xyz[0], xyz[1], xyz[2]), seconds,
                     entry["weld"].as<bool>(), entry["label"].as<std::string>()};
      if (!point.joints.allFinite() || !point.tcp.allFinite())
        throw std::runtime_error("Nonfinite waypoint");
      points.push_back(point);
      path.push_back(point.joints);
    }
    if (points.size() < 2) throw std::runtime_error("At least two waypoints required");
    const auto validation = planner.validate(path, "fcl");
    if (!validation.valid) throw std::runtime_error(validation.message);
    // Check the actual joint interpolation, not only the taught endpoints.
    for (size_t i = 0; i < points.size(); ++i) {
      const auto &a = points[i == 0 ? 0 : i - 1];
      const auto &b = points[i];
      if (((b.joints - a.joints) / b.seconds).cwiseAbs().maxCoeff() > 0.5)
        throw std::runtime_error("Waypoint exceeds 0.5 rad/s");
      for (int sample = 0; sample <= 20; ++sample) {
        const double t = sample / 20.0;
        const auto pose = planner.robot().pose(a.joints + t * (b.joints - a.joints));
        if (sample == 20 || b.weld) {
          const Eigen::Vector3d expected = a.tcp + t * (b.tcp - a.tcp);
          if ((pose.position - expected).norm() > 0.001 ||
              (pose.rotation.col(2) - Eigen::Vector3d(0, 0, -1)).norm() > 0.001)
            throw std::runtime_error("TCP accuracy/orientation failed: " + b.label);
        }
      }
    }
    // Deliberately lower the torch into the fixture: validation must reject it.
    auto blocked = points[1].joints;
    blocked[2] += 0.15;
    roscon_collision::SceneChecker scene_checker(xml, package + "/config/environment.yaml", 0.06);
    const auto contact = scene_checker.check(planner.robot().names,
        std::vector<double>(blocked.data(), blocked.data() + blocked.size()), "fcl");
    if (!contact.environment_collision || planner.validate({points[1].joints, blocked}, "fcl").valid)
      throw std::runtime_error("Expected fixture collision was not rejected");
    std::cout << "PASS: FCL collision checks, limits, speed and weld TCP accuracy ("
              << validation.checked_states << " states)" << std::endl;
    if (!play) { rclcpp::shutdown(); return 0; }

    auto joints = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    auto active = node->create_publisher<std_msgs::msg::Bool>("welding/active", 10);
    auto scene = node->create_publisher<visualization_msgs::msg::MarkerArray>(
        "planner/environment", rclcpp::QoS(1).transient_local());
    auto markers = node->create_publisher<visualization_msgs::msg::MarkerArray>(
        "welding/markers", rclcpp::QoS(1).transient_local());
    auto environment = planner.environmentMarkers();
    for (auto &marker : environment.markers) {
      // The first two objects are the table and pedestal; the rest are plates.
      const bool plate = marker.id >= 2;
      marker.color.r = plate ? 0.60 : 0.25;
      marker.color.g = plate ? 0.65 : 0.30;
      marker.color.b = plate ? 0.70 : 0.35;
      marker.color.a = 1.0;
    }
    scene->publish(environment);
    // Guides are visual only; the plates remain collision objects.
    visualization_msgs::msg::Marker guide;
    guide.header.frame_id = "base_link";
    guide.ns = "seam";
    guide.id = 0;
    guide.type = guide.LINE_STRIP;
    guide.pose.orientation.w = 1;
    guide.scale.x = 0.005;
    guide.color.r = 1; guide.color.g = 0.8; guide.color.a = 1;
    for (const auto &p : points) if (p.weld) {
      geometry_msgs::msg::Point xyz;
      xyz.x = p.tcp.x(); xyz.y = p.tcp.y(); xyz.z = 0.751;
      guide.points.push_back(xyz);
    }
    auto arc = guide;
    arc.ns = "arc"; arc.type = arc.SPHERE; arc.points.clear();
    arc.scale.x = arc.scale.y = arc.scale.z = 0.018;
    arc.color.r = 0.3; arc.color.g = 0.8; arc.color.b = 1;
    sensor_msgs::msg::JointState state;
    state.name = planner.robot().names;
    rclcpp::WallRate rate(50);
    // Start at the taught home pose; no unchecked motion from zero angles.
    for (size_t i = 0; rclcpp::ok(); i = std::min(i + 1, points.size())) {
      const bool finished = i == points.size();
      const auto &b = points[finished ? points.size() - 1 : i];
      const auto &a = points[i == 0 ? 0 : i - 1];
      const auto start = std::chrono::steady_clock::now();
      RCLCPP_INFO(node->get_logger(), "%s", finished ? "Cycle complete; holding home" : b.label.c_str());
      double t = 0;
      do {
        t = finished ? 1.0 : std::min(1.0, std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count() / b.seconds);
        const Eigen::VectorXd q = a.joints + t * (b.joints - a.joints);
        state.header.stamp = node->now();
        state.position.assign(q.data(), q.data() + q.size());
        joints->publish(state);
        std_msgs::msg::Bool welding; welding.data = !finished && b.weld;
        active->publish(welding);
        const auto tcp = planner.robot().pose(q).position;
        arc.pose.position.x = tcp.x(); arc.pose.position.y = tcp.y(); arc.pose.position.z = tcp.z();
        arc.action = welding.data ? arc.ADD : arc.DELETE;
        visualization_msgs::msg::MarkerArray visuals; visuals.markers = {guide, arc};
        markers->publish(visuals);
        rclcpp::spin_some(node); rate.sleep();
      } while (rclcpp::ok() && (finished || t < 1));
    }
  } catch (const std::exception &error) {
    std::cerr << "Welding demo failed: " << error.what() << std::endl;
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown();
  return 0;
}

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <roscon_planner/point_to_point_planner.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <yaml-cpp/yaml.h>

struct WeldPoint {
  Eigen::VectorXd q;
  Eigen::Vector3d tcp;
  double seconds;
  bool weld;
  std::string label;
};

std::string readFile(const std::string &path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot read " + path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>("dual_welding_demo");
    const auto directory = node->declare_parameter<std::string>("cell_directory", "");
    const bool play = node->declare_parameter("play", false);
    const auto package = ament_index_cpp::get_package_share_directory("roscon_welding_demo");
    const auto description = ament_index_cpp::get_package_share_directory("roscon_description");
    roscon_planner::PointToPointSettings settings;
    settings.joint_step = 0.01;
    roscon_planner::PointToPointPlanner arm(readFile(description + "/urdf/irb1300_welding.urdf"),
      package + "/config/environment.yaml", "base_link", "tcp", {}, settings);
    roscon_collision::SceneChecker cell(readFile(directory + "/cell.urdf"),
      directory + "/environment.yaml", 0.06);
    const auto configuration = YAML::LoadFile(directory + "/mounts.yaml");
    std::array<Eigen::Isometry3d, 2> mounts;
    for (size_t i = 0; i < mounts.size(); ++i) {
      const auto values = configuration["mounts"][i].as<std::vector<double>>();
      if (values.size() != 3) throw std::runtime_error("Invalid mount");
      mounts[i] = Eigen::Isometry3d::Identity();
      mounts[i].translation() = Eigen::Vector3d(values[0], values[1], 0);
      mounts[i].linear() = Eigen::AngleAxisd(values[2], Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }
    std::vector<WeldPoint> points;
    roscon_planner::Path path;
    for (const auto &entry : YAML::LoadFile(package + "/config/weld_path.yaml")["waypoints"]) {
      const auto q = entry["joints"].as<std::vector<double>>();
      const auto tcp = entry["tcp"].as<std::vector<double>>();
      const double seconds = entry["seconds"].as<double>();
      if (q.size() != 6 || tcp.size() != 3 || !std::isfinite(seconds) || seconds <= 0)
        throw std::runtime_error("Invalid taught waypoint");
      points.push_back({Eigen::Map<const Eigen::VectorXd>(q.data(), 6),
        Eigen::Vector3d(tcp[0], tcp[1], tcp[2]), seconds,
        entry["weld"].as<bool>(), entry["label"].as<std::string>()});
      path.push_back(points.back().q);
    }
    if (points.size() < 2) throw std::runtime_error("Missing weld cycle");
    const auto local = arm.validate(path, "fcl");
    if (!local.valid) throw std::runtime_error(local.message);
    sensor_msgs::msg::JointState state;
    for (int robot = 1; robot <= 2; ++robot)
      for (const auto &name : arm.robot().names) state.name.push_back("robot_" + std::to_string(robot) + "_" + name);
    auto paired = [](const Eigen::VectorXd &q) {
      std::vector<double> values(q.data(), q.data() + q.size());
      values.insert(values.end(), q.data(), q.data() + q.size());
      return values;
    };
    size_t checked = 0;
    // Both arms share the same clock. Check their simultaneous configurations,
    // including all inter-arm pairs and the actual torches, before any playback.
    for (size_t i = 0; i < points.size(); ++i) {
      const auto &a = points[i ? i - 1 : 0];
      const auto &b = points[i];
      if (!a.q.allFinite() || !b.tcp.allFinite() ||
          ((b.q - a.q) / b.seconds).cwiseAbs().maxCoeff() > 0.5)
        throw std::runtime_error("Invalid waypoint or excessive joint speed");
      const int samples = std::max(20, static_cast<int>(std::ceil((b.q - a.q).cwiseAbs().maxCoeff() / .01)));
      for (int k = 0; k <= samples; ++k) {
        const double t = double(k) / samples;
        const Eigen::VectorXd q = a.q + t * (b.q - a.q);
        const auto report = cell.check(state.name, paired(q), "fcl");
        ++checked;
        if (!report.collision_free()) {
          std::string reason = "Collision during " + b.label;
          for (const auto &pair : report.pairs) reason += " / " + pair;
          throw std::runtime_error(reason);
        }
        const auto tcp = arm.robot().pose(q);
        if ((b.weld || k == samples) &&
            ((tcp.position - (a.tcp + t * (b.tcp - a.tcp))).norm() > .001 ||
             (tcp.rotation.col(2) + Eigen::Vector3d::UnitZ()).norm() > .001))
          throw std::runtime_error("Weld TCP accuracy/orientation failed");
      }
    }
    auto blocked = paired(points[1].q);
    blocked[2] += .15;
    if (!cell.check(state.name, blocked, "fcl").environment_collision)
      throw std::runtime_error("Fixture collision rejection check failed");
    std::cout << "PASS: " << configuration["scenario"].as<std::string>() << "; " << checked
      << " synchronized 12-joint states; FCL robot/robot and robot/environment, TCP, speed and limits" << std::endl;
    if (!play) {rclcpp::shutdown(); return 0;}

    auto joints = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    auto scene = node->create_publisher<visualization_msgs::msg::MarkerArray>("planner/environment", rclcpp::QoS(1).transient_local());
    auto markers = node->create_publisher<visualization_msgs::msg::MarkerArray>("welding/markers", rclcpp::QoS(1).transient_local());
    std::array<rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr, 2> active;
    for (size_t i = 0; i < 2; ++i)
      active[i] = node->create_publisher<std_msgs::msg::Bool>("welding/robot_" + std::to_string(i + 1) + "/active", 10);
    scene->publish(cell.environmentMarkers());
    visualization_msgs::msg::MarkerArray visuals;
    for (size_t i = 0; i < 2; ++i) {
      visualization_msgs::msg::Marker seam;
      seam.header.frame_id = "world";
      seam.ns = "robot_" + std::to_string(i + 1);
      seam.id = 0; seam.type = seam.LINE_STRIP; seam.pose.orientation.w = 1;
      seam.scale.x = .006; seam.color.a = 1;
      seam.color.r = i == 0 ? 1 : .1; seam.color.g = .8; seam.color.b = i == 0 ? .1 : 1;
      for (const auto &p : points) if (p.weld) {
        const Eigen::Vector3d xyz = mounts[i] * p.tcp;
        geometry_msgs::msg::Point point;
        point.x = xyz.x(); point.y = xyz.y(); point.z = xyz.z(); seam.points.push_back(point);
      }
      visuals.markers.push_back(seam);
      auto arc = seam; arc.id = 1; arc.type = arc.SPHERE; arc.points.clear();
      arc.scale.x = arc.scale.y = arc.scale.z = .025;
      visuals.markers.push_back(arc);
    }
    rclcpp::WallRate rate(50);
    for (size_t i = 0; rclcpp::ok(); i = std::min(i + 1, points.size())) {
      const bool finished = i == points.size();
      const auto &a = points[i ? i - 1 : 0];
      const auto &b = points[finished ? i - 1 : i];
      RCLCPP_INFO(node->get_logger(), "Both arms: %s", finished ? "Cycle complete; holding home" : b.label.c_str());
      const auto start = std::chrono::steady_clock::now();
      double t;
      do {
        t = finished ? 1 : std::min(1., std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() / b.seconds);
        const Eigen::VectorXd q = a.q + t * (b.q - a.q);
        state.header.stamp = node->now(); state.position = paired(q); joints->publish(state);
        std_msgs::msg::Bool welding; welding.data = !finished && b.weld;
        for (size_t robot = 0; robot < 2; ++robot) {
          active[robot]->publish(welding);
          auto &arc = visuals.markers[2 * robot + 1];
          const Eigen::Vector3d tcp = mounts[robot] * arm.robot().pose(q).position;
          arc.pose.position.x = tcp.x(); arc.pose.position.y = tcp.y(); arc.pose.position.z = tcp.z();
          arc.action = welding.data ? arc.ADD : arc.DELETE;
        }
        markers->publish(visuals); rclcpp::spin_some(node); rate.sleep();
      } while (rclcpp::ok() && (finished || t < 1));
    }
  } catch (const std::exception &error) {
    std::cerr << "Dual welding demo failed: " << error.what() << std::endl;
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}

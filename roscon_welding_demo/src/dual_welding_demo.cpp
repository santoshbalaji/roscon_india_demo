#include "learned_ik.hpp"
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <rclcpp/rclcpp.hpp>
#include <roscon_msgs/srv/set_collision_backend.hpp>
#include <roscon_planner/dual_planner.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <thread>
#include <yaml-cpp/yaml.h>

using roscon_planner::PosePair;
using roscon_planner::SurfaceSample;
using Clock = std::chrono::steady_clock;

struct WeldRound {
  std::string shape, name;
  std::vector<PosePair> poses;
};
struct Phase {
  std::string name, method;
  bool welding;
  double planning_seconds;
  std::vector<SurfaceSample> samples;
};

std::string readFile(const std::string &path) {
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot read " + path);
  }
  return {std::istreambuf_iterator<char>(file), {}};
}
Eigen::VectorXd vector(const YAML::Node &entry, size_t size) {
  const auto values = entry.as<std::vector<double>>();
  if (values.size() != size) {
    throw std::runtime_error("Wrong coordinate count");
  }
  Eigen::VectorXd result = Eigen::Map<const Eigen::VectorXd>(values.data(), values.size());
  if (!result.allFinite()) {
    throw std::runtime_error("Coordinates must be finite");
  }
  return result;
}
PosePair lifted(PosePair poses, double height) {
  for (auto &pose : poses) {
    pose.position.z() += height;
  }
  return poses;
}

// Plan every phase before publishing motion. Both arms share one 12-joint path.
std::vector<Phase> planCycle(roscon_planner::DualPlanner &planner, const Eigen::VectorXd &home,
                             const std::vector<WeldRound> &rounds,
                             const roscon_planner::SurfaceSettings &timing, double height,
                             double weld_speed, const std::string &backend,
                             const std::string &optimizer) {
  Eigen::VectorXd current = home;
  std::vector<Phase> phases;
  auto plan = [&](const std::string &name, const std::vector<PosePair> &targets, bool transfer,
                  bool welding) {
    const auto begin = Clock::now();
    roscon_planner::SurfaceResult result;
    if (transfer) {
      const auto path = planner.plan(current, targets.back(), backend, "rrt_connect", optimizer);
      if (!path.success) {
        throw std::runtime_error(name + ": " + path.message);
      }
      roscon_planner::timeSurfacePath(
          path.path, timing,
          [&](const auto &q, auto &why) { return planner.validState(q, backend, why); }, result);
    } else {
      result = planner.surface(current, targets, backend);
    }
    if (!result.success) {
      throw std::runtime_error(name + ": " + result.message);
    }
    // Bound sampled TCP speed during welding by stretching the shared clock.
    double scale = 1.0;
    roscon_planner::Path path;
    for (size_t i = 0; i < result.trajectory.size(); ++i) {
      const auto &sample = result.trajectory[i];
      path.push_back(sample.positions);
      if (!welding) {
        continue;
      }
      for (int arm = 0; arm < 2; ++arm) {
        const auto pose = planner.robot().pose(sample.positions.segment(6 * arm, 6));
        // Check distance to the requested polyline, including curved seams.
        double distance = std::numeric_limits<double>::infinity();
        for (size_t k = 1; k < targets.size(); ++k) {
          const auto &start = targets[k - 1][arm].position;
          const Eigen::Vector3d edge = targets[k][arm].position - start;
          const double fraction =
              std::clamp((pose.position - start).dot(edge) / edge.squaredNorm(), 0.0, 1.0);
          distance = std::min(distance, (pose.position - start - fraction * edge).norm());
        }
        if (distance > .001 || (pose.rotation.col(2) + Eigen::Vector3d::UnitZ()).norm() > .001) {
          throw std::runtime_error(name + ": weld TCP leaves seam or downward orientation");
        }
        if (i) {
          const auto &previous = result.trajectory[i - 1];
          const auto before = planner.robot().pose(previous.positions.segment(6 * arm, 6));
          scale = std::max(scale, (pose.position - before.position).norm() /
                                      ((sample.time - previous.time) * weld_speed));
        }
      }
    }
    // Independent full-cell FCL check also covers GPU-planned paths and both torches.
    const auto checked = planner.validate(path, "fcl");
    if (!checked.valid) {
      throw std::runtime_error(name + ": FCL validation: " + checked.message);
    }
    for (auto &sample : result.trajectory) {
      sample.time *= scale;
      sample.velocities /= scale;
      sample.accelerations /= scale * scale;
    }
    current = result.trajectory.back().positions;
    phases.push_back({name, transfer ? "point_to_point" : "surface", welding,
                      std::chrono::duration<double>(Clock::now() - begin).count(),
                      std::move(result.trajectory)});
    std::cout << "Planned " << name << " using " << phases.back().method << ": "
              << phases.back().planning_seconds << " s; FCL validated" << std::endl;
  };
  for (size_t i = 0; i < rounds.size(); ++i) {
    const auto &round = rounds[i];
    const std::string label = "Round " + std::to_string(i + 1);
    plan(label + " transfer", {lifted(round.poses.front(), height)}, true, false);
    plan(label + " approach", {round.poses.front()}, false, false);
    plan(label + " weld", round.poses, false, true);
    plan(label + " retract", {lifted(round.poses.back(), height)}, false, false);
  }
  const PosePair home_pose{planner.robot().pose(home.head(6)), planner.robot().pose(home.tail(6))};
  plan("Return home", {home_pose}, true, false);
  return phases;
}

// Publish a fixed home snapshot while synchronous planning occupies the main thread.
// Stop and join before playback so there is only one joint-state owner at a time.
class HomePreview {
public:
  HomePreview(const rclcpp::Node::SharedPtr &node,
              const rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr &publisher,
              const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr &status,
              sensor_msgs::msg::JointState home, bool enabled,
              std::string message_text = "Planning cycle; holding both robots at home")
      : running_(enabled) {
    if (!enabled) {
      return;
    }
    thread_ = std::thread([this, node, publisher, status, home, message_text]() mutable {
      std_msgs::msg::String message;
      message.data = message_text;
      while (running_ && rclcpp::ok()) {
        home.header.stamp = node->now();
        publisher->publish(home);
        status->publish(message);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    });
  }
  ~HomePreview() {
    stop();
  }
  void stop() {
    running_ = false;
    if (thread_.joinable()) {
      thread_.join();
    }
  }

private:
  std::atomic<bool> running_;
  std::thread thread_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>("dual_welding_demo");
    const auto directory = node->declare_parameter<std::string>("cell_directory", "");
    auto backend = node->declare_parameter<std::string>("backend", "fcl");
    const auto optimizer = node->declare_parameter<std::string>("optimizer", "none");
    const auto report_file = node->declare_parameter<std::string>("report_file", "");
    const bool play = node->declare_parameter("play", false);
    const double playback_speed = node->declare_parameter("playback_speed", 1.0);
    if (!std::isfinite(playback_speed) || playback_speed <= 0) {
      throw std::runtime_error("Invalid playback_speed");
    }
    const auto description = ament_index_cpp::get_package_share_directory("roscon_description");
    const auto config = YAML::LoadFile(
        node->declare_parameter<std::string>("welds_file", directory + "/welds.yaml"));
    const auto arm_home = vector(config["home"], 6);
    Eigen::VectorXd home(12);
    home << arm_home, arm_home;
    auto joints = node->create_publisher<sensor_msgs::msg::JointState>(
        "joint_states", rclcpp::QoS(1).transient_local());
    auto status = node->create_publisher<std_msgs::msg::String>("welding/status",
                                                                rclcpp::QoS(1).transient_local());
    sensor_msgs::msg::JointState state;
    for (int arm = 1; arm <= 2; ++arm) {
      for (int joint = 1; joint <= 6; ++joint) {
        state.name.push_back("robot_" + std::to_string(arm) + "_joint_" + std::to_string(joint));
      }
    }
    state.position.assign(home.data(), home.data() + home.size());
    HomePreview startup(node, joints, status, state, play,
                        "Loading welding cell; holding both robots at home");
    roscon_planner::PointToPointSettings point;
    point.joint_step = .003;
    point.rrt_connect_seconds = 15;
    point.collision_device = node->declare_parameter<std::string>("collision_device", "cpu");
    roscon_planner::SurfaceSettings surface;
    surface.collision_device = point.collision_device;
    surface.translation_step = .01;
    surface.validation_joint_step = .01;
    roscon_planner::DualPlanner planner(readFile(description + "/urdf/irb1300_welding.urdf"),
                                        readFile(directory + "/cell.urdf"),
                                        directory + "/environment.yaml", {}, point, surface, "tcp");
    const auto ik_method = node->declare_parameter<std::string>("ik_method", "ipopt");
    std::unique_ptr<WeldingLearnedIk> learned_ik;
    if (ik_method == "mdn_dls") {
      const auto model = node->declare_parameter<std::string>("learned_model",
        ament_index_cpp::get_package_share_directory("roscon_kinematics") + "/models/seed_mdn.json");
      learned_ik = std::make_unique<WeldingLearnedIk>(
        readFile(description + "/urdf/irb1300_welding.urdf"), model, planner.robot(), arm_home);
      planner.setIkSolver([&](const auto & target, const auto & seed, bool tracking) {
        return learned_ik->solve(target, seed, tracking);
      });
    } else if (ik_method != "ipopt") {
      throw std::runtime_error("Choose ipopt or mdn_dls IK");
    }
    const double height = config["approach_height"].as<double>();
    const double weld_speed = config["max_weld_speed"].as<double>();
    if (!std::isfinite(height) || height <= 0 || !std::isfinite(weld_speed) || weld_speed <= 0) {
      throw std::runtime_error("Approach height and weld speed must be positive");
    }
    const auto orientation = planner.robot().pose(arm_home).rotation;
    const double standoff = config["torch_standoff"].as<double>();
    std::vector<WeldRound> rounds;
    for (const auto &entry : config["rounds"]) {
      WeldRound round;
      round.shape = entry["shape"].as<std::string>();
      round.name = entry["name"].as<std::string>();
      for (const auto &xyz : entry["waypoints"]) {
        const roscon_kinematics::Target target{vector(xyz, 3), orientation};
        round.poses.push_back({target, target});
      }
      if (round.poses.size() < 2) {
        throw std::runtime_error("Joint needs at least two waypoints");
      }
      rounds.push_back(round);
    }
    if (rounds.size() != 3) {
      throw std::runtime_error("Provide three segments per robot");
    }
    std::vector<Phase> phases;
    std::string idle_status = "Ready. Press Plan weld cycle to begin.";
    const auto configuration = YAML::LoadFile(directory + "/mounts.yaml");
    std::array<Eigen::Isometry3d, 2> mounts;
    for (int arm = 0; arm < 2; ++arm) {
      const auto values = vector(configuration["mounts"][arm], 3);
      mounts[arm] = Eigen::Isometry3d::Identity();
      mounts[arm].translation() = Eigen::Vector3d(values[0], values[1], 0);
      mounts[arm].linear() =
          Eigen::AngleAxisd(values[2], Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }
    auto scene = node->create_publisher<visualization_msgs::msg::MarkerArray>(
        "planner/environment", rclcpp::QoS(1).transient_local());
    auto markers = node->create_publisher<visualization_msgs::msg::MarkerArray>(
        "welding/markers", rclcpp::QoS(1).transient_local());
    std::array<rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr, 2> active;
    for (int arm = 0; arm < 2; ++arm) {
      active[arm] = node->create_publisher<std_msgs::msg::Bool>(
          "welding/robot_" + std::to_string(arm + 1) + "/active", 10);
    }
    auto environment = planner.environmentMarkers();
    const auto scene_config = YAML::LoadFile(directory + "/environment.yaml");
    for (auto &marker : environment.markers) {
      marker.color.r = .38;
      marker.color.g = .40;
      marker.color.b = .43;
      marker.color.a = 1;
      if (scene_config["objects"][marker.id]["name"].as<std::string>().find("joint_plate") !=
          std::string::npos) {
        marker.color.r = .55;
        marker.color.g = .57;
        marker.color.b = .60;
      }
      if (marker.type == marker.CYLINDER) {
        marker.color.r = .58;
        marker.color.g = .61;
        marker.color.b = .65;
      }
    }
    visualization_msgs::msg::Marker floor;
    floor.header.frame_id = "world";
    floor.ns = "backdrop";
    floor.id = 100;
    floor.type = floor.CUBE;
    floor.pose.orientation.w = 1;
    floor.pose.position.x = 1;
    floor.pose.position.y = .45;
    floor.pose.position.z = -.035;
    floor.scale.x = 5;
    floor.scale.y = 4;
    floor.scale.z = .02;
    floor.color.r = .13;
    floor.color.g = .15;
    floor.color.b = .17;
    floor.color.a = 1;
    environment.markers.push_back(floor); // Cosmetic floor below the collision fixture.
    scene->publish(environment);
    visualization_msgs::msg::MarkerArray visuals;
    for (int arm = 0; arm < 2; ++arm) {
      visualization_msgs::msg::Marker seam;
      seam.header.frame_id = "world";
      seam.ns = "robot_" + std::to_string(arm + 1);
      seam.id = 0;
      seam.type = seam.LINE_LIST;
      seam.pose.orientation.w = 1;
      seam.scale.x = .006;
      seam.color.a = 1;
      seam.color.r = arm == 0 ? 1 : .1;
      seam.color.g = .8;
      seam.color.b = arm == 0 ? .1 : 1;
      for (const auto &round : rounds) {
        for (size_t k = 1; k < round.poses.size(); ++k) {
          for (const auto &pose : {round.poses[k - 1][arm], round.poses[k][arm]}) {
            const Eigen::Vector3d xyz = mounts[arm] * pose.position;
            geometry_msgs::msg::Point p;
            p.x = xyz.x();
            p.y = xyz.y();
            p.z = xyz.z() - standoff;
            seam.points.push_back(p);
          }
        }
      }
      visuals.markers.push_back(seam);
      auto arc = seam;
      arc.id = 1;
      arc.type = arc.SPHERE;
      arc.points.clear();
      arc.scale.x = arc.scale.y = arc.scale.z = .018;
      arc.color.r = .8;
      arc.color.g = .95;
      arc.color.b = 1;
      visuals.markers.push_back(arc);
    }
    // Arc glow, short sparks and deposited beads are visualization only.
    for (int arm = 0; arm < 2; ++arm) {
      auto glow = visuals.markers[2 * arm + 1];
      glow.id = 2;
      glow.scale.x = glow.scale.y = glow.scale.z = .055;
      glow.color.r = .15;
      glow.color.g = .45;
      glow.color.b = 1;
      glow.color.a = .25;
      visuals.markers.push_back(glow);
      auto sparks = glow;
      sparks.id = 3;
      sparks.type = sparks.LINE_LIST;
      sparks.scale.x = .0015;
      sparks.color.r = 1;
      sparks.color.g = .7;
      sparks.color.b = .2;
      sparks.color.a = 1;
      visuals.markers.push_back(sparks);
      auto bead = sparks;
      bead.id = 4;
      bead.scale.x = .004;
      bead.color.r = .95;
      bead.color.g = .35;
      bead.color.b = .06;
      visuals.markers.push_back(bead);
    }
    std::array<Eigen::Vector3d, 2> previous_tcp;
    bool previous_welding = false;
    state.name = planner.names;
    markers->publish(visuals);
    auto write_report = [&] {
      YAML::Node report;
      report["segments_per_robot"] = 3;
      report["ik_method"] = ik_method;
      report["collision_backend"] = backend;
      report["collision_device"] = point.collision_device;
      if (learned_ik) {
        report["mdn_device"] = "cuda";
        report["mdn_inference_calls"] = learned_ik->inference_calls;
        report["dls_tracking_calls"] = learned_ik->tracking_calls;
      }
      for (const auto &round : rounds) {
        YAML::Node seam;
        seam["shape"] = round.shape;
        seam["joint"] = round.name;
        seam["waypoints"] = round.poses.size();
        for (int arm = 0; arm < 2; ++arm) {
          double length = 0;
          for (size_t k = 1; k < round.poses.size(); ++k) {
            length += (round.poses[k][arm].position - round.poses[k - 1][arm].position).norm();
          }
          seam["lengths_m"].push_back(length);
        }
        report["seams"].push_back(seam);
      }
      for (const auto &phase : phases) {
        YAML::Node row;
        row["name"] = phase.name;
        row["method"] = phase.method;
        row["welding"] = phase.welding;
        row["planning_seconds"] = phase.planning_seconds;
        row["duration"] = phase.samples.back().time;
        row["samples"] = phase.samples.size();
        row["fcl_validated"] = true;
        report["phases"].push_back(row);
      }
      if (!report_file.empty()) {
        std::ofstream file(report_file);
        file << report;
      }
      if (!phases.empty()) {
        std::cout << "PASS: six weld segments; four point-to-point and nine surface phases"
                  << std::endl;
      }
    };
    if (!play) {
      phases = planCycle(planner, home, rounds, surface, height, weld_speed, backend, optimizer);
      write_report();
    }
    startup.stop();
    if (!play) {
      rclcpp::shutdown();
      return 0;
    }

    rclcpp::WallRate rate(50);
    auto last_tick = Clock::now();
    size_t phase_index = 0, sample_index = 1;
    double phase_start = 0, elapsed = 0;
    bool running = false;
    auto backend_pub = node->create_publisher<std_msgs::msg::String>(
        "planner/backend", rclcpp::QoS(1).transient_local());
    auto device_pub = node->create_publisher<std_msgs::msg::String>(
        "planner/device", rclcpp::QoS(1).transient_local());
    auto publish_settings = [&] {
      std_msgs::msg::String msg;
      msg.data = backend;
      backend_pub->publish(msg);
      msg.data = point.collision_device;
      device_pub->publish(msg);
    };
    publish_settings();
    auto restart_clock = [&] {
      elapsed = phase_start = 0;
      phase_index = 0;
      sample_index = 1;
      last_tick = Clock::now();
    };
    auto reset_preview = [&] {
      previous_welding = false;
      std_msgs::msg::Bool off;
      off.data = false;
      for (auto &publisher : active) {
        publisher->publish(off);
      }
      for (auto &marker : visuals.markers) {
        if (marker.id >= 1 && marker.id <= 3) {
          marker.action = marker.DELETE;
        }
        if (marker.id == 4) {
          marker.points.clear();
        }
      }
      markers->publish(visuals);
      state.header.stamp = node->now();
      state.position.assign(home.data(), home.data() + home.size());
      joints->publish(state);
    };
    auto settings_service = node->create_service<roscon_msgs::srv::SetCollisionBackend>(
        "planner/set_backend",
        [&](roscon_msgs::srv::SetCollisionBackend::Request::ConstSharedPtr request,
            roscon_msgs::srv::SetCollisionBackend::Response::SharedPtr response) {
          running = false;
          phases.clear();
          restart_clock();
          reset_preview();
          const auto device = request->device.empty() ? point.collision_device : request->device;
          try {
            if (!roscon_planner::StateValidator::knownBackend(request->backend)) {
              throw std::runtime_error("Choose fcl, spheres or sdf");
            }
            if (device == "cuda" && request->backend != "fcl") {
              roscon_collision::GpuSpheres::deviceName();
            }
            planner.setCollisionDevice(device);
            std::string why;
            planner.validState(home, request->backend,
                               why); // Initialize CUDA before acknowledging.
            backend = request->backend;
            point.collision_device = device;
            node->set_parameter(rclcpp::Parameter("collision_device", device));
            node->set_parameter(rclcpp::Parameter("backend", backend));
            response->success = true;
            response->message =
                "Settings applied; reset to home. Plan the weld cycle before playback.";
          } catch (const std::exception &error) {
            planner.setCollisionDevice(point.collision_device);
            response->success = false;
            response->message = error.what();
          }
          idle_status = response->message;
          publish_settings();
        });
    auto replan_service = node->create_service<std_srvs::srv::Trigger>(
        "welding/replan", [&](std_srvs::srv::Trigger::Request::ConstSharedPtr,
                              std_srvs::srv::Trigger::Response::SharedPtr response) {
          running = false;
          phases.clear();
          restart_clock();
          reset_preview();
          std_msgs::msg::String planning_status;
          planning_status.data = "Planning new cycle…";
          status->publish(planning_status);
          try {
            HomePreview replanning(node, joints, status, state, true);
            phases =
                planCycle(planner, home, rounds, surface, height, weld_speed, backend, optimizer);
            write_report();
            response->success = true;
            response->message = "Cycle validated. Press Play to preview.";
          } catch (const std::exception &error) {
            response->success = false;
            response->message = error.what();
          }
          idle_status = response->message;
          last_tick = Clock::now();
        });
    auto play_service = node->create_service<std_srvs::srv::Trigger>(
        "welding/play", [&](std_srvs::srv::Trigger::Request::ConstSharedPtr,
                            std_srvs::srv::Trigger::Response::SharedPtr response) {
          response->success = !phases.empty();
          response->message =
              phases.empty() ? "Plan a valid cycle first" : "Playing validated cycle";
          if (!phases.empty()) {
            if (phase_index == phases.size()) {
              restart_clock();
            }
            running = true;
            last_tick = Clock::now();
          }
        });
    auto pause_service = node->create_service<std_srvs::srv::Trigger>(
        "welding/pause", [&](std_srvs::srv::Trigger::Request::ConstSharedPtr,
                             std_srvs::srv::Trigger::Response::SharedPtr response) {
          running = false;
          idle_status = "Paused";
          response->success = true;
          response->message = "Paused";
        });
    while (rclcpp::ok()) {
      const auto now = Clock::now();
      if (running) {
        elapsed += std::chrono::duration<double>(now - last_tick).count() * playback_speed;
      }
      last_tick = now;
      Eigen::VectorXd q = home;
      bool welding_now = false;
      std::string phase_message = idle_status;
      if (!phases.empty()) {
        while (phase_index < phases.size() &&
               elapsed - phase_start >= phases[phase_index].samples.back().time) {
          phase_start += phases[phase_index++].samples.back().time;
          sample_index = 1;
        }
        const bool finished = phase_index == phases.size();
        const auto &phase = phases[finished ? phases.size() - 1 : phase_index];
        const double time = finished ? phase.samples.back().time : elapsed - phase_start;
        while (sample_index + 1 < phase.samples.size() && phase.samples[sample_index].time < time) {
          ++sample_index;
        }
        const auto &a = phase.samples[sample_index - 1], &b = phase.samples[sample_index];
        const double fraction = std::clamp((time - a.time) / (b.time - a.time), 0.0, 1.0);
        q = finished ? phase.samples.back().positions
                     : Eigen::VectorXd(a.positions + fraction * (b.positions - a.positions));
        welding_now = running && !finished && phase.welding;
        if (running) {
          phase_message = finished ? "Complete: six welds" : phase.name + " / " + phase.method;
        }
      }
      state.header.stamp = node->now();
      state.position.assign(q.data(), q.data() + q.size());
      joints->publish(state);
      std_msgs::msg::String message;
      message.data = phase_message;
      status->publish(message);
      std_msgs::msg::Bool welding;
      welding.data = welding_now;
      for (int arm = 0; arm < 2; ++arm) {
        active[arm]->publish(welding);
        auto &arc = visuals.markers[2 * arm + 1];
        const Eigen::Vector3d tcp =
            mounts[arm] * planner.robot().pose(q.segment(arm * 6, 6)).position;
        arc.pose.position.x = tcp.x();
        arc.pose.position.y = tcp.y();
        arc.pose.position.z = tcp.z();
        arc.action = welding.data ? arc.ADD : arc.DELETE;
        auto &glow = visuals.markers[4 + 3 * arm];
        glow.pose = arc.pose;
        glow.action = arc.action;
        auto &sparks = visuals.markers[5 + 3 * arm];
        sparks.points.clear();
        sparks.pose.position = geometry_msgs::msg::Point();
        sparks.action = arc.action;
        for (int ray = 0; ray < 8; ++ray) {
          const double angle = ray * .785 + elapsed * 7;
          geometry_msgs::msg::Point a = arc.pose.position, b = a;
          b.x += .03 * std::cos(angle);
          b.y += .03 * std::sin(angle);
          b.z += .015 + .01 * std::sin(angle * 3);
          sparks.points.push_back(a);
          sparks.points.push_back(b);
        }
        auto &bead = visuals.markers[6 + 3 * arm];
        bead.action = bead.ADD;
        if (elapsed == 0) {
          bead.points.clear();
        }
        if (welding_now && previous_welding && (tcp - previous_tcp[arm]).norm() < .05) {
          geometry_msgs::msg::Point a, b = arc.pose.position;
          a.x = previous_tcp[arm].x();
          a.y = previous_tcp[arm].y();
          a.z = previous_tcp[arm].z() - standoff;
          b.z -= standoff;
          bead.points.push_back(a);
          bead.points.push_back(b);
        }
        previous_tcp[arm] = tcp;
      }
      previous_welding = welding_now;
      markers->publish(visuals);
      rclcpp::spin_some(node);
      rate.sleep();
    }
  } catch (const std::exception &error) {
    std::cerr << "Dual welding demo failed: " << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

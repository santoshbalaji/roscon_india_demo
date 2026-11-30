#pragma once
// Small ROS adapters shared by the standalone service and RViz demo backend.
#include "roscon_planner/cartesian_planner.hpp"
#include <geometry_msgs/msg/pose_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <rclcpp/duration.hpp>
#include <map>

namespace roscon_planner {
inline Eigen::VectorXd startJoints(const sensor_msgs::msg::JointState &message,
                                   const std::vector<std::string> &names) {
  if (message.name.size() != names.size() || message.position.size() != names.size())
    throw std::runtime_error("Start must contain every chain joint exactly once");
  std::map<std::string, double> positions;
  for (size_t i = 0; i < names.size(); ++i) {
    if (!positions.emplace(message.name[i], message.position[i]).second)
      throw std::runtime_error("Duplicate start joint name");
  }
  Eigen::VectorXd start(names.size());
  for (size_t i = 0; i < names.size(); ++i) {
    if (!positions.count(names[i])) throw std::runtime_error("Missing start joint " + names[i]);
    start[i] = positions.at(names[i]);
  }
  return start;
}

inline std::vector<roscon_kinematics::Target> cartesianTargets(
    const geometry_msgs::msg::PoseArray &message, const std::string &base, int32_t &failed_waypoint) {
  if (message.header.frame_id != base)
    throw std::runtime_error("Waypoint frame must be " + base + "; no implicit TF transform");
  if (message.poses.empty() || message.poses.size() > 1000)
    throw std::runtime_error("Provide 1..1000 Cartesian waypoints");
  std::vector<roscon_kinematics::Target> targets;
  for (size_t i = 0; i < message.poses.size(); ++i) {
    const auto &pose = message.poses[i];
    Eigen::Quaterniond rotation(pose.orientation.w, pose.orientation.x,
                                pose.orientation.y, pose.orientation.z);
    const double norm = rotation.norm();
    if (!rotation.coeffs().allFinite() || !std::isfinite(norm) || norm < 1e-12) {
      failed_waypoint = static_cast<int32_t>(i);
      throw std::runtime_error("Invalid waypoint quaternion");
    }
    rotation.normalize();
    targets.push_back({Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z),
                       rotation.toRotationMatrix()});
  }
  return targets;
}

inline trajectory_msgs::msg::JointTrajectory cartesianTrajectory(
    const CartesianResult &result, const std::vector<std::string> &names, const std::string &base) {
  trajectory_msgs::msg::JointTrajectory message;
  if (!result.success) return message;
  message.header.frame_id = base;
  message.joint_names = names;
  for (const auto &sample : result.trajectory) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(sample.positions.data(), sample.positions.data() + sample.positions.size());
    point.velocities.assign(sample.velocities.data(), sample.velocities.data() + sample.velocities.size());
    point.accelerations.assign(sample.accelerations.data(), sample.accelerations.data() + sample.accelerations.size());
    point.time_from_start = rclcpp::Duration::from_seconds(sample.time);
    message.points.push_back(std::move(point));
  }
  return message;
}
} // namespace roscon_planner

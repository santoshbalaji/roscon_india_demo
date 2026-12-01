#pragma once
#include <functional>
#include <mutex>
#include <roscon_collision/scene_checker.hpp>
#include <roscon_kinematics/kinematics.hpp>

namespace roscon_planner
{
using Path = std::vector<Eigen::VectorXd>;
using StateCheck = std::function<bool(const Eigen::VectorXd &, std::string &)>;
struct Validation
{
  bool valid = false;
  size_t checked_states = 0;
  std::string message;
};
// Subdivide every edge, including its endpoints. No joint-angle wrapping: these
// are bounded physical joints, so a full turn is a real motion.
Validation validatePath(const Path & path, double joint_step, const StateCheck & check);
// Shared robot/collision checks; independent of either planning algorithm.
class StateValidator {
public:
  StateValidator(
    const std::string & xml, const std::string & environment,
    const std::string & base, const std::string & tip,
    const roscon_kinematics::Settings & settings, const std::string & device);
  bool validState(const Eigen::VectorXd & q, const std::string & backend, std::string & reason);
  void setCollisionDevice(const std::string & device) {
    const std::lock_guard<std::mutex> lock(collision_mutex_);
    scene_.setDevice(device);
  }
  double clearance(const Eigen::VectorXd & q, const std::string & backend);
  const roscon_kinematics::Robot & robot() const {return robot_;}
  visualization_msgs::msg::MarkerArray environmentMarkers() const
  {
    return scene_.environmentMarkers();
  }
  static bool knownBackend(const std::string & backend);

private:
  roscon_kinematics::Settings ik_settings_;
  roscon_kinematics::Robot robot_;
  roscon_collision::SceneChecker scene_;
  std::mutex collision_mutex_;
};
} // namespace roscon_planner

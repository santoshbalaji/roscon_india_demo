#pragma once
#include "roscon_planner/planner.hpp"

namespace roscon_planner {
struct CartesianSettings {
  double translation_step = 0.02;       // metres between IK targets
  double rotation_step = 0.08;          // radians between IK targets
  double max_joint_step = 0.2;          // physical radians, never angle-wrapped
  double validation_joint_step = 0.01;
  double max_velocity = 0.5;            // rad/s, applies to every joint
  double max_acceleration = 1.0;        // rad/s^2, applies to every joint
  double sample_period = 0.02;
  int max_subdivisions = 6;
  int max_ik_calls = 2000;
  int max_output_points = 100000;
};
struct CartesianSample {
  double time = 0.0;
  Eigen::VectorXd positions, velocities, accelerations;
};
struct CartesianResult {
  bool success = false;
  int failed_waypoint = -1;
  std::string message;
  size_t ik_calls = 0;
  std::vector<CartesianSample> trajectory;
};
// Separate from OMPL planning: follows ordered Cartesian targets with local IK
// continuation. Output is C2, stopping at each accepted IK sample. Validation is
// discrete; it is not a continuous collision certificate or a hardware controller.
class CartesianPlanner {
public:
  CartesianPlanner(const std::string &xml, const std::string &environment,
                   const std::string &base, const std::string &tip,
                   const roscon_kinematics::Settings &ik = {},
                   const CartesianSettings &settings = {});
  CartesianResult plan(const Eigen::VectorXd &start,
                       const std::vector<roscon_kinematics::Target> &waypoints,
                       const std::string &backend = "fcl");
  const roscon_kinematics::Robot &robot() const { return validator_.robot(); }

private:
  // Per-request work: only accepted joints become the next IK seed.
  struct Progress {
    Path path;
    size_t ik_calls = 0;
    std::string backend, reason;
  };
  bool validEdge(const Eigen::VectorXd &from, const Eigen::VectorXd &to,
                 const roscon_kinematics::Target &a, const roscon_kinematics::Target &b,
                 Progress &progress);
  bool solveFromSeed(const roscon_kinematics::Target &target, const Eigen::VectorXd &seed,
                     const Eigen::VectorXd &previous, const roscon_kinematics::Target &from,
                     Eigen::VectorXd &candidate, Progress &progress);
  bool advance(const roscon_kinematics::Target &from, const roscon_kinematics::Target &to,
               int depth, Progress &progress);
  void addTiming(const Path &path, const std::string &backend, CartesianResult &result);
  roscon_kinematics::Settings ik_;
  CartesianSettings settings_;
  Planner validator_;
};
} // namespace roscon_planner

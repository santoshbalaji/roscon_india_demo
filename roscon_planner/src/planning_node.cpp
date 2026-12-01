#include "roscon_planner/dual_planner.hpp"
#include "roscon_planner/point_to_point_planner.hpp"
#include "common/surface_messages.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <interactive_markers/interactive_marker_server.hpp>
#include <iterator>
#include <rclcpp/rclcpp.hpp>
#include <roscon_msgs/srv/plan_point_to_point.hpp>
#include <roscon_msgs/srv/plan_surface.hpp>
#include <roscon_msgs/srv/set_collision_backend.hpp>
#include <roscon_msgs/srv/validate_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace roscon_planner
{
class PlanningNode : public rclcpp::Node {
public:
  PlanningNode()
  : Node("roscon_planner")
  {
    const auto file = declare_parameter<std::string>("urdf_file", "");
    const auto environment = declare_parameter<std::string>("environment_file", "");
    base_ = declare_parameter<std::string>("base_link", "base_link");
    const auto tip = declare_parameter<std::string>("tip_link", "flange");
    backend_ = declare_parameter<std::string>("collision_backend", "fcl");
    if (!PointToPointPlanner::knownBackend(backend_)) {
      throw std::runtime_error("Invalid collision_backend");
    }
    PointToPointSettings settings;
    settings.collision_device = declare_parameter<std::string>("collision_device", "cuda");
    device_ = settings.collision_device;
    RCLCPP_INFO(get_logger(), "[Collision] sphere/SDF device=%s; FCL and clearance=cpu",
        settings.collision_device.c_str());
    settings.planning_seconds = declare_parameter("planning_seconds", settings.planning_seconds);
    settings.rrt_connect_seconds = declare_parameter("rrt_connect_seconds", settings.rrt_connect_seconds);
    settings.joint_step = declare_parameter("validation_joint_step", settings.joint_step);
    settings.chomp_iterations = declare_parameter("chomp_iterations", settings.chomp_iterations);
    settings.clearance_margin = declare_parameter("clearance_margin", settings.clearance_margin);
    roscon_kinematics::Settings ik;
    ik.position_tolerance = declare_parameter("position_tolerance", ik.position_tolerance);
    ik.orientation_tolerance = declare_parameter("orientation_tolerance", ik.orientation_tolerance);
    ik.joint_margin = declare_parameter("joint_margin", ik.joint_margin);
    ik.posture_weight = declare_parameter("posture_weight", ik.posture_weight);
    ik.max_iterations = declare_parameter("max_iterations", ik.max_iterations);
    ik.minimum_singular_value =
      declare_parameter("minimum_singular_value", ik.minimum_singular_value);
    if (!std::isfinite(ik.minimum_singular_value) || ik.minimum_singular_value < 0.0) {
      throw std::runtime_error("Invalid minimum_singular_value");
    }
    std::ifstream input(file);
    if (!input) {
      throw std::runtime_error("Cannot open robot URDF: " + file);
    }
    const std::string xml((std::istreambuf_iterator<char>(input)),
      std::istreambuf_iterator<char>());
    planner_ = std::make_unique<PointToPointPlanner>(xml, environment, base_, tip, ik, settings);
    SurfaceSettings surface;
    surface.collision_device = settings.collision_device;
    surface.translation_step = declare_parameter("surface_translation_step",
        surface.translation_step);
    surface.rotation_step = declare_parameter("surface_rotation_step", surface.rotation_step);
    surface.max_joint_step = declare_parameter("surface_max_joint_step", surface.max_joint_step);
    surface.max_velocity = declare_parameter("surface_max_velocity", surface.max_velocity);
    surface.max_acceleration = declare_parameter("surface_max_acceleration",
        surface.max_acceleration);
    // The existing path validator accepts at most 10,000 states.
    surface.validation_joint_step = declare_parameter("surface_validation_joint_step",
        surface.validation_joint_step);
    surface.sample_period = declare_parameter("surface_sample_period", surface.sample_period);
    surface.max_subdivisions = declare_parameter("surface_max_subdivisions",
        surface.max_subdivisions);
    surface.max_ik_calls = declare_parameter("surface_max_ik_calls", surface.max_ik_calls);
    surface.max_output_points = declare_parameter("surface_max_output_points", 10000);
    if (surface.max_output_points > 10000) {
      throw std::runtime_error("surface_max_output_points must be <= 10000");
    }
    surface_ = std::make_unique<SurfacePlanner>(xml, environment, base_, tip, ik, surface);
    if (declare_parameter("dual_robot", false)) {
      const auto cell_file = declare_parameter<std::string>("cell_urdf_file", "");
      std::ifstream cell_input(cell_file);
      if (!cell_input) {throw std::runtime_error("Cannot open dual robot model");}
      const std::string cell_xml((std::istreambuf_iterator<char>(cell_input)),
        std::istreambuf_iterator<char>());
      const auto dual_environment = declare_parameter<std::string>("dual_environment_file", environment);
      dual_ = std::make_unique<DualPlanner>(xml, cell_xml,
        dual_environment, ik, settings, surface, tip);
    }
    const auto initial =
      declare_parameter<std::vector<double>>("initial_joints",
        std::vector<double>(jointNames().size(), 0.0));
    home_ = Eigen::Map<const Eigen::VectorXd>(initial.data(), initial.size());
    if (home_.size() != lowerBounds().size() || !home_.allFinite() ||
      (home_.array() < lowerBounds().array()).any() ||
      (home_.array() > upperBounds().array()).any())
    {
      throw std::runtime_error("initial_joints must match the chain and stay inside joint limits");
    }
    // A displayed startup pose may be singular. Planning still validates it normally.
    std::string reason;
    if (!validState(home_, backend_, reason)) {
      RCLCPP_WARN(get_logger(), "Displaying initial pose only: %s", reason.c_str());
    }
    current_ = home_;
    target_ = poseMessage(armPose(home_));
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("planner/current_pose", 10);
    target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        "planner/target_pose", rclcpp::QoS(1).transient_local());
    demo_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("planner/demo_target",
                                                                  rclcpp::QoS(1).transient_local());
    status_pub_ = create_publisher<std_msgs::msg::String>("planner/status", 10);
    device_pub_ = create_publisher<std_msgs::msg::String>("planner/device", rclcpp::QoS(1).transient_local());
    backend_pub_ = create_publisher<std_msgs::msg::String>("planner/backend",
                                                           rclcpp::QoS(1).transient_local());
    trajectory_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "planner/trajectory", rclcpp::QoS(1).transient_local());
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "planner/path_markers", rclcpp::QoS(1).transient_local());
    publishPath(); // Clear any RViz path left by a previous planning session.
    environment_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "planner/environment", rclcpp::QoS(1).transient_local());
    environment_pub_->publish(dual_ ? dual_->environmentMarkers() : planner_->environmentMarkers());
    server_ =
      std::make_unique<interactive_markers::InteractiveMarkerServer>("planner_target", this);
    if (dual_) {
      second_target_ = poseMessage(armPose(home_, 1));
      second_pose_pub_ =
        create_publisher<geometry_msgs::msg::PoseStamped>("planner/second_current_pose", 10);
      second_target_pub_ =
        create_publisher<geometry_msgs::msg::PoseStamped>("planner/second_target_pose",
          rclcpp::QoS(1).transient_local());
      second_demo_pub_ =
        create_publisher<geometry_msgs::msg::PoseStamped>("planner/second_demo_target",
          rclcpp::QoS(1).transient_local());
    }
    createMarker();
    if (dual_) {createMarker(true);}
    publishTarget();
    auto demo = home_;
    demo[0] += 0.9;
    demo[1] += 0.10;
    const auto demo_joints = declare_parameter<std::vector<double>>(
        "demo_joints", std::vector<double>(demo.data(), demo.data() + demo.size()));
    if (demo_joints.size() != static_cast<size_t>(home_.size())) {
      throw std::runtime_error("demo_joints must have the same size as initial_joints");
    }
    demo = Eigen::Map<const Eigen::VectorXd>(demo_joints.data(), demo_joints.size());
    if (!demo.allFinite() || (demo.array() < lowerBounds().array()).any() ||
      (demo.array() > upperBounds().array()).any())
    {
      throw std::runtime_error("demo_joints must be finite and inside the robot joint limits");
    }
    geometry_msgs::msg::PoseStamped demo_pose;
    demo_pose.header.frame_id = base_;
    demo_pose.header.stamp = now();
    demo_pose.pose = poseMessage(armPose(demo));
    demo_pub_->publish(demo_pose);
    if (dual_) {
      demo_pose.header.frame_id = "robot_2_base_link";
      demo_pose.pose = poseMessage(armPose(demo, 1));
      second_demo_pub_->publish(demo_pose);
    }
    plan_service_ = create_service<roscon_msgs::srv::PlanPointToPoint>(
        "planner/plan_point_to_point",
      [this](roscon_msgs::srv::PlanPointToPoint::Request::ConstSharedPtr request,
      roscon_msgs::srv::PlanPointToPoint::Response::SharedPtr response) {
        invalidatePath();
        try {
          setTarget(request->target);
          if (dual_) {setTarget(request->second_target, true);}
          status_ = "Point-to-point planning with " + backend_ + "...";
          publishState();
          const Eigen::Quaterniond orientation(target_.orientation.w, target_.orientation.x,
                                                 target_.orientation.y, target_.orientation.z);
          roscon_kinematics::Target goal;
          goal.position =
          Eigen::Vector3d(target_.position.x, target_.position.y, target_.position.z);
          goal.rotation = orientation.toRotationMatrix();
          const auto result = dual_ ? dual_->plan(current_,
            PosePair{goal, poseTarget(second_target_)}, backend_,
                request->ompl_planner.empty() ? "rrt_connect" : request->ompl_planner,
                request->optimizer.empty() ? "chomp" : request->optimizer) : planner_->plan(
                current_, goal, backend_,
                request->ompl_planner.empty() ? "rrt_connect" : request->ompl_planner,
                request->optimizer.empty() ? "chomp" : request->optimizer);
          response->success = result.success;
          response->message = result.message;
          if (result.success) {
            path_ = result.path;
            valid_ = true;
            elapsed_ = 0.0;
            trajectory_ = toTrajectory(path_);
            response->trajectory = trajectory_;
          }
          status_ = result.message;
        } catch (const std::exception & error) {
          response->success = false;
          response->message = error.what();
          status_ = "Planning failed: " + response->message;
        }
        publishPath();
        publishState();
        });
    surface_service_ = create_service<roscon_msgs::srv::PlanSurface>(
        "planner/plan_surface",
      [this](roscon_msgs::srv::PlanSurface::Request::ConstSharedPtr request,
      roscon_msgs::srv::PlanSurface::Response::SharedPtr response) {
        invalidatePath();   // Pause playback and discard the old plan before solving.
        response->failed_waypoint = -1;
        try {
            // RViz leaves start empty: the backend owns the displayed state.
          if (!request->start.name.empty() || !request->start.position.empty()) {
            const auto start = startJoints(request->start, jointNames());
            if (!start.allFinite() || !start.isApprox(current_, 1e-6)) {
              throw std::runtime_error(
                "Start differs from displayed joints; plan from current pose");
            }
          }
          const auto targets = surfaceTargets(request->waypoints, base_, response->failed_waypoint);
          status_ = "Surface planning with " + backend_ + "...";
          publishState();
          if (!request->ik_method.empty() && request->ik_method != "ipopt") {
            throw std::runtime_error("Surface IK supports ipopt only");
          }
          SurfaceResult result;
          if (dual_) {
            const auto second = surfaceTargets(request->second_waypoints, "robot_2_base_link",
              response->failed_waypoint);
            if (second.size() != targets.size()) {
              throw std::runtime_error("Both arms need the same number of paired waypoints");
            }
            std::vector<PosePair> pairs;
            for (size_t i = 0; i < targets.size(); ++i) {pairs.push_back({targets[i], second[i]});}
            result = dual_->surface(current_, pairs, backend_);
          } else {
            result = surface_->plan(current_, targets, backend_);
          }
          response->success = result.success;
          response->message = result.message;
          response->failed_waypoint = result.failed_waypoint;
          response->trajectory = surfaceTrajectory(result, jointNames(), base_);
          if (result.success) {
            trajectory_ = response->trajectory;
            path_ = fromTrajectory(trajectory_);
            valid_ = true;
            target_ = request->waypoints.poses.back();
            if (dual_) {second_target_ = request->second_waypoints.poses.back();}
            publishTarget();
          }
          status_ = result.message;
        } catch (const std::exception & error) {
          response->success = false;
          response->message = error.what();
          status_ = "Surface planning failed: " + response->message;
        }
        publishPath();
        publishState();
        });
    backend_service_ = create_service<roscon_msgs::srv::SetCollisionBackend>(
        "planner/set_backend",
      [this](roscon_msgs::srv::SetCollisionBackend::Request::ConstSharedPtr request,
      roscon_msgs::srv::SetCollisionBackend::Response::SharedPtr response) {
        if (!PointToPointPlanner::knownBackend(request->backend)) {
          response->success = false;
          response->message = "Choose fcl, spheres, or sdf";
          return;
        }
        const auto selected = request->device.empty() ? device_ : request->device;
        if (selected != "cpu" && selected != "cuda") {
          response->success = false; response->message = "Choose cpu or cuda"; return;
        }
        playing_ = false;
        valid_ = false;
        try {
          if (selected == "cuda" && request->backend != "fcl") {roscon_collision::GpuSpheres::deviceName();}
          planner_->setCollisionDevice(selected);
          surface_->setCollisionDevice(selected);
          if (dual_) {dual_->setCollisionDevice(selected);}
          // Exercise the requested backend now to report CUDA initialization errors.
          std::string reason;
          validState(current_, request->backend, reason);
          device_ = selected;
          backend_ = request->backend;
          set_parameter(rclcpp::Parameter("collision_device", device_));
          response->success = true;
          response->message = "Backend: " + backend_ + " / " + (backend_ == "fcl" ? "cpu" : device_) +
            ". Validate the stored path or plan again.";
        } catch (const std::exception & error) {
          planner_->setCollisionDevice(device_);
          surface_->setCollisionDevice(device_);
          if (dual_) {dual_->setCollisionDevice(device_);}
          response->success = false; response->message = error.what();
        }
        status_ = response->message;
        publishPath();
        publishState();
        });
    validate_service_ = create_service<roscon_msgs::srv::ValidateTrajectory>(
        "planner/validate",
      [this](roscon_msgs::srv::ValidateTrajectory::Request::ConstSharedPtr request,
      roscon_msgs::srv::ValidateTrajectory::Response::SharedPtr response) {
        const bool stored = request->trajectory.points.empty();
        const std::string backend = request->backend.empty() ? backend_ : request->backend;
        playing_ = false;
        try {
          const auto path = stored ? path_ : fromTrajectory(request->trajectory);
          const auto result = validatePathForMode(path, backend);
          response->valid = result.valid;
          response->checked_states = result.checked_states;
          response->message = backend + ": " + result.message;
          if (stored && backend == backend_) {
            valid_ = result.valid;
          }
        } catch (const std::exception & error) {
          response->valid = false;
          response->message = error.what();
          if (stored && backend == backend_) {
            valid_ = false;
          }
        }
        status_ = response->message;
        publishPath();
        publishState();
        });
    play_service_ = create_service<std_srvs::srv::Trigger>(
        "planner/play", [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        try {
          if (!valid_ || path_.empty()) {
            throw std::runtime_error("Plan or validate with the active backend first");
          }
          const auto validation = validatePathForMode(path_, backend_);
          if (!validation.valid) {
            valid_ = false;
            throw std::runtime_error(validation.message);
          }
          if (elapsed_ >= trajectorySeconds()) {
            throw std::runtime_error("Playback finished. Plan from current pose or reset.");
          }
          if (!interpolate(elapsed_).isApprox(current_, 1e-6)) {
            throw std::runtime_error("Current pose differs from playback state; plan again");
          }
          playing_ = true;
          last_tick_ = std::chrono::steady_clock::now();
          response->success = true;
          response->message = "Playing validated trajectory in RViz";
        } catch (const std::exception & error) {
          response->success = false;
          response->message = error.what();
          playing_ = false;
        }
        status_ = response->message;
        publishState();
        });
    stop_service_ = create_service<std_srvs::srv::Trigger>(
        "planner/stop", [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        playing_ = false;
        response->success = true;
        response->message = "Playback paused";
        status_ = response->message;
        });
    reset_service_ = create_service<std_srvs::srv::Trigger>(
        "planner/reset", [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        // Reset changes the visualization, not a planned or hardware motion.
        invalidatePath();
        current_ = home_;
        target_ = poseMessage(armPose(home_));
        if (dual_) {second_target_ = poseMessage(armPose(home_, 1));}
        publishTarget();
        response->success = true;
        response->message = "Reset to demo start (visualization only)";
        status_ = response->message;
        });
    status_ = reason.empty() ? "Ready. Choose Point to Point or Surface in the planning panel." :
      "Displaying start only: " + reason + ". Planning requires a valid start configuration.";
    last_tick_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
          const auto now = std::chrono::steady_clock::now();
          if (playing_) {
            elapsed_ = std::min(trajectorySeconds(),
                            elapsed_ + std::chrono::duration<double>(now - last_tick_).count());
            current_ = interpolate(elapsed_);
            if (elapsed_ >= trajectorySeconds()) {
              playing_ = false;
              status_ = "Playback finished";
            }
          }
          last_tick_ = now;
          publishState();
    });
  }

private:
  const std::vector<std::string> & jointNames() const
  {
    return dual_ ? dual_->names : planner_->robot().names;
  }
  const Eigen::VectorXd & lowerBounds() const
  {
    return dual_ ? dual_->lower : planner_->robot().lower;
  }
  const Eigen::VectorXd & upperBounds() const
  {
    return dual_ ? dual_->upper : planner_->robot().upper;
  }
  bool validState(const Eigen::VectorXd & q, const std::string & backend, std::string & reason)
  {
    return dual_ ? dual_->validState(q, backend, reason) : planner_->validState(q, backend, reason);
  }
  Validation validatePathForMode(const Path & path, const std::string & backend)
  {
    return dual_ ? dual_->validate(path, backend) : planner_->validate(path, backend);
  }
  roscon_kinematics::Target armPose(const Eigen::VectorXd & q, int arm = 0) const
  {
    if (dual_) {return dual_->robot().pose(q.segment(arm * 6, 6));}
    return planner_->robot().pose(q);
  }
  static roscon_kinematics::Target poseTarget(const geometry_msgs::msg::Pose & p)
  {
    return {Eigen::Vector3d(p.position.x, p.position.y, p.position.z),
      Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y,
          p.orientation.z).normalized().toRotationMatrix()};
  }
  static geometry_msgs::msg::Pose poseMessage(const roscon_kinematics::Target & pose)
  {
    geometry_msgs::msg::Pose result;
    result.position.x = pose.position.x();
    result.position.y = pose.position.y();
    result.position.z = pose.position.z();
    const Eigen::Quaterniond q(pose.rotation);
    result.orientation.x = q.x();
    result.orientation.y = q.y();
    result.orientation.z = q.z();
    result.orientation.w = q.w();
    return result;
  }
  void setTarget(const geometry_msgs::msg::PoseStamped & pose, bool second = false)
  {
    const std::string frame = second ? "robot_2_base_link" : base_;
    if (pose.header.frame_id != frame) {
      throw std::runtime_error("Target frame must be " + frame);
    }
    const auto & p = pose.pose;
    const Eigen::Vector3d position(p.position.x, p.position.y, p.position.z);
    Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
    if (!position.allFinite() || !q.coeffs().allFinite() || q.norm() < 1e-9 ||
      !std::isfinite(q.norm()))
    {
      throw std::runtime_error("Invalid target pose");
    }
    q.normalize();
    auto & target = second ? second_target_ : target_;
    target = p;
    target.orientation.x = q.x();
    target.orientation.y = q.y();
    target.orientation.z = q.z();
    target.orientation.w = q.w();
    publishTarget();
  }
  void invalidatePath()
  {
    playing_ = false;
    valid_ = false;
    elapsed_ = 0.0;
    path_.clear();
    trajectory_ = trajectory_msgs::msg::JointTrajectory();
    publishPath();
  }
  void publishTarget()
  {
    geometry_msgs::msg::PoseStamped message;
    message.header.frame_id = base_;
    message.header.stamp = now();
    message.pose = target_;
    target_pub_->publish(message);
    server_->setPose("target", target_);
    if (dual_) {
      message.header.frame_id = "robot_2_base_link";
      message.pose = second_target_;
      second_target_pub_->publish(message);
      server_->setPose("second_target", second_target_);
    }
    server_->applyChanges();
  }
  void createMarker(bool second = false)
  {
    visualization_msgs::msg::InteractiveMarker marker;
    marker.header.frame_id = second ? "robot_2_base_link" : base_;
    marker.name = second ? "second_target" : "target";
    marker.description = dual_ ? (second ? "Robot 2" : "Robot 1") : "Target";
    marker.pose = second ? second_target_ : target_;
    marker.scale = 0.22;
    visualization_msgs::msg::InteractiveMarkerControl center;
    center.always_visible = true;
    visualization_msgs::msg::Marker sphere;
    sphere.type = sphere.SPHERE;
    sphere.pose.orientation.w = 1.0;
    sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.04;
    sphere.color.r = 1.0;
    sphere.color.g = 0.6;
    sphere.color.a = 1.0;
    center.markers.push_back(sphere);
    marker.controls.push_back(center);
    const std::vector<Eigen::Quaterniond> axes = {
      Eigen::Quaterniond::Identity(),
      Eigen::Quaterniond(Eigen::AngleAxisd(1.5707963267948966, Eigen::Vector3d::UnitZ())),
      Eigen::Quaterniond(Eigen::AngleAxisd(-1.5707963267948966, Eigen::Vector3d::UnitY()))};
    for (size_t axis = 0; axis < axes.size(); ++axis) {
      visualization_msgs::msg::InteractiveMarkerControl control;
      control.orientation.x = axes[axis].x();
      control.orientation.y = axes[axis].y();
      control.orientation.z = axes[axis].z();
      control.orientation.w = axes[axis].w();
      control.orientation_mode = control.FIXED;
      control.name = "move_" + std::to_string(axis);
      control.interaction_mode = control.MOVE_AXIS;
      marker.controls.push_back(control);
      control.name = "rotate_" + std::to_string(axis);
      control.interaction_mode = control.ROTATE_AXIS;
      marker.controls.push_back(control);
    }
    server_->insert(
        marker,
      [this, second](visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr feedback) {
        if (feedback->event_type != feedback->MOUSE_UP) {
          return;
        }
        try {
          geometry_msgs::msg::PoseStamped pose;
          pose.header.frame_id = second ? "robot_2_base_link" : base_;
          pose.pose = feedback->pose;
          invalidatePath();
          setTarget(pose, second);
          status_ = "Target updated. Press Plan.";
        } catch (const std::exception & error) {
          status_ = error.what();
          publishTarget();
        }
        });
    server_->applyChanges();
  }
  trajectory_msgs::msg::JointTrajectory toTrajectory(const Path & path)
  {
    trajectory_msgs::msg::JointTrajectory result;
    result.header.frame_id = base_;
    result.header.stamp = now();
    result.joint_names = jointNames();
    double seconds = 0.0;
    for (size_t i = 0; i < path.size(); ++i) {
      if (i > 0) {
        seconds += std::max(0.02, (path[i] - path[i - 1]).cwiseAbs().maxCoeff() / 0.4);
      }
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.assign(path[i].data(), path[i].data() + path[i].size());
      point.time_from_start = rclcpp::Duration::from_seconds(seconds);
      result.points.push_back(point);
    }
    return result;
  }
  Path fromTrajectory(const trajectory_msgs::msg::JointTrajectory & trajectory)
  {
    if (trajectory.joint_names != jointNames()) {
      throw std::runtime_error("Trajectory joint names/order must match the robot");
    }
    Path result;
    for (const auto & point : trajectory.points) {
      result.emplace_back(
          Eigen::Map<const Eigen::VectorXd>(point.positions.data(), point.positions.size()));
    }
    return result;
  }
  double trajectorySeconds() const
  {
    return rclcpp::Duration(trajectory_.points.back().time_from_start).seconds();
  }
  Eigen::VectorXd interpolate(double time) const
  {
    for (size_t i = 1; i < path_.size(); ++i) {
      const double first = rclcpp::Duration(trajectory_.points[i - 1].time_from_start).seconds();
      const double last = rclcpp::Duration(trajectory_.points[i].time_from_start).seconds();
      if (time <= last) {
        const double fraction = std::clamp((time - first) / (last - first), 0.0, 1.0);
        return (1.0 - fraction) * path_[i - 1] + fraction * path_[i];
      }
    }
    return path_.back();
  }
  void publishPath()
  {
    trajectory_pub_->publish(trajectory_);
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker line;
    line.header.frame_id = base_;
    line.header.stamp = now();
    line.ns = "planned_tool_path";
    line.id = 0;
    line.action = path_.empty() ? line.DELETE : line.ADD;
    line.type = line.LINE_STRIP;
    line.pose.orientation.w = 1.0;
    line.scale.x = 0.018;
    line.color.r = valid_ ? 0.1 : 1.0;
    line.color.g = valid_ ? 1.0 : 0.2;
    line.color.b = 0.2;
    line.color.a = 1.0;
    for (const auto & q : path_) {
      line.points.push_back(poseMessage(armPose(q)).position);
    }
    markers.markers.push_back(line);
    // Delete any second-arm path left when switching back to a single arm.
    line.id = 1;
    line.header.frame_id = "robot_2_base_link";
    line.points.clear();
    line.action = dual_ && !path_.empty() ? line.ADD : line.DELETE;
    if (dual_) {
      for (const auto & q : path_) {
        line.points.push_back(poseMessage(armPose(q, 1)).position);
      }
    }
    markers.markers.push_back(line);
    markers_pub_->publish(markers);
  }
  void publishState()
  {
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = now();
    joints.name = jointNames();
    joints.position.assign(current_.data(), current_.data() + current_.size());
    joint_pub_->publish(joints);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = base_;
    pose.header.stamp = now();
    pose.pose = poseMessage(armPose(current_));
    pose_pub_->publish(pose);
    if (dual_) {
      pose.header.frame_id = "robot_2_base_link";
      pose.pose = poseMessage(armPose(current_, 1));
      second_pose_pub_->publish(pose);
    }
    std_msgs::msg::String status;
    status.data = status_ + "\nBackend: " + backend_ +
      "; stored path: " + (valid_ ? "validated" : "not validated");
    status_pub_->publish(status);
    std_msgs::msg::String backend;
    backend.data = backend_;
    backend_pub_->publish(backend);
    backend.data = device_;
    device_pub_->publish(backend);
  }
  std::unique_ptr<DualPlanner> dual_;
  geometry_msgs::msg::Pose second_target_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr second_pose_pub_,
    second_target_pub_, second_demo_pub_;
  std::unique_ptr<PointToPointPlanner> planner_;
  std::unique_ptr<SurfacePlanner> surface_;
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> server_;
  std::string base_, backend_, device_, status_;
  Eigen::VectorXd home_, current_;
  geometry_msgs::msg::Pose target_;
  Path path_;
  trajectory_msgs::msg::JointTrajectory trajectory_;
  bool valid_ = false, playing_ = false;
  double elapsed_ = 0.0;
  std::chrono::steady_clock::time_point last_tick_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_, target_pub_, demo_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_, backend_pub_, device_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_, environment_pub_;
  rclcpp::Service<roscon_msgs::srv::PlanPointToPoint>::SharedPtr plan_service_;
  rclcpp::Service<roscon_msgs::srv::PlanSurface>::SharedPtr surface_service_;
  rclcpp::Service<roscon_msgs::srv::SetCollisionBackend>::SharedPtr backend_service_;
  rclcpp::Service<roscon_msgs::srv::ValidateTrajectory>::SharedPtr validate_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr play_service_, stop_service_, reset_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace roscon_planner
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<roscon_planner::PlanningNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("roscon_planner"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}

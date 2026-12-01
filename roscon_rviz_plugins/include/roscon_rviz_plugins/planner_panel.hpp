#pragma once
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QTimer>
#include <QTabWidget>
#include <array>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <roscon_msgs/srv/plan_point_to_point.hpp>
#include <roscon_msgs/srv/plan_surface.hpp>
#include <roscon_msgs/srv/select_robot.hpp>
#include <roscon_msgs/msg/robot_selection.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <roscon_msgs/srv/set_collision_backend.hpp>
#include <roscon_msgs/srv/validate_trajectory.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace roscon_rviz_plugins
{
class PlannerPanel : public rviz_common::Panel {
  Q_OBJECT

public:
  explicit PlannerPanel(QWidget *parent = nullptr);
  ~PlannerPanel() override;
  void onInitialize() override;

private:
  void update();
  void setBusy(bool busy);
  void updateControls();
  void fillTarget(const geometry_msgs::msg::PoseStamped & pose, bool second = false);
  geometry_msgs::msg::PoseStamped targetMessage(bool second = false) const;
  void plan();
  void planSurface();
  void startPlanning(int tab);
  void finishPlanning(int tab, bool success, const QString & message);
  void updatePlanningTime();
  bool surfaceMode() const;
  void refreshWaypoints(int selection = -1);
  void publishWaypoints();
  void moveWaypoint(int direction);
  void validate();
  void changeBackend();
  void trigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client);
  bool bothArms() const {return active_robot_ == "both";}
  std::array<QTabWidget *, 2> pose_editors_;
  std::array<std::array<QDoubleSpinBox *, 6>, 2> second_targets_;
  std::array<bool, 2> second_draft_ready_{{false, false}};
  geometry_msgs::msg::PoseStamped second_current_, second_demo_;
  std::vector<geometry_msgs::msg::Pose> second_waypoints_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr second_current_sub_,
    second_demo_sub_, second_target_sub_;
  std::array<std::array<QDoubleSpinBox *, 6>, 2> targets_;
  std::array<QPushButton *, 2> plans_, copies_, demos_;
  std::array<bool, 2> draft_ready_{{false, false}};
  QTabWidget *tabs_;
  int planned_tab_ = -1;
  std::array<QLabel *, 2> planning_status_, planning_time_, planning_method_;
  int planning_tab_ = -1;
  std::chrono::steady_clock::time_point planning_started_;
  QWidget *waypoint_controls_;
  QListWidget *waypoint_list_;
  QPushButton *add_waypoint_, *update_waypoint_, *remove_waypoint_, *clear_waypoints_,
    *waypoint_up_, *waypoint_down_;
  std::vector<geometry_msgs::msg::Pose> waypoints_;
  std::string waypoint_frame_;
  bool surface_dirty_ = true;
  QComboBox *robot_;
  QLabel *robot_label_;
  std::string active_robot_;
  int64_t robot_changed_at_ = 0;
  rclcpp::Client<roscon_msgs::srv::SelectRobot>::SharedPtr robot_client_;
  rclcpp::Subscription<roscon_msgs::msg::RobotSelection>::SharedPtr robot_sub_;
  QComboBox *backend_, *algorithm_, *optimizer_, *surface_ik_;
  QLabel *status_, *feedback_, *current_label_, *joints_label_;
  QPushButton *validate_, *play_, *stop_, *reset_;
  QTimer *timer_;
  bool busy_ = false, current_ready_ = false, demo_ready_ = false;
  std::chrono::steady_clock::time_point last_status_;
  geometry_msgs::msg::PoseStamped current_pose_, demo_pose_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<roscon_msgs::srv::PlanPointToPoint>::SharedPtr plan_client_;
  rclcpp::Client<roscon_msgs::srv::PlanSurface>::SharedPtr surface_client_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr waypoint_pub_;
  rclcpp::Client<roscon_msgs::srv::SetCollisionBackend>::SharedPtr backend_client_;
  rclcpp::Client<roscon_msgs::srv::ValidateTrajectory>::SharedPtr validate_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr play_client_, stop_client_, reset_client_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr current_sub_, target_sub_,
    demo_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_, backend_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
};
} // namespace roscon_rviz_plugins

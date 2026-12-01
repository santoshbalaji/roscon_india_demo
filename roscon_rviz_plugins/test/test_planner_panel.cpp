#include "roscon_rviz_plugins/planner_panel.hpp"
#include <QApplication>
#include <QScrollArea>
#include <QScrollBar>
#include <gtest/gtest.h>
#include <thread>
#include <cstdlib>

TEST(PlannerPanel, PoseBackendPlanningValidationAndPlaybackCommands) {
  auto node = std::make_shared<rclcpp::Node>("planner_panel_test");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto pose_pub =
    node->create_publisher<geometry_msgs::msg::PoseStamped>("/planner/current_pose", 10);
  auto demo_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/planner/demo_target", rclcpp::QoS(1).transient_local());
  auto status_pub = node->create_publisher<std_msgs::msg::String>("/planner/status", 10);
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "base_link";
  pose.pose.position.x = 0.4;
  pose.pose.orientation.w = 1.0;
  auto demo = pose;
  demo.pose.position.y = 0.2;
  demo_pub->publish(demo);
  int plans = 0, validations = 0, plays = 0, stops = 0, resets = 0;
  int surface_plans = 0;
  roscon_msgs::srv::PlanSurface::Request surface_request;
  auto surface = node->create_service<roscon_msgs::srv::PlanSurface>(
      "/planner/plan_surface",
    [&](roscon_msgs::srv::PlanSurface::Request::ConstSharedPtr req,
    roscon_msgs::srv::PlanSurface::Response::SharedPtr res) {
      ++surface_plans;
      surface_request = *req;
      res->success = surface_plans == 1;
      res->failed_waypoint = res->success ? -1 : 1;
      res->message = res->success ? "Surface path ready" : "Unreachable waypoint";
      });
  visualization_msgs::msg::MarkerArray waypoint_markers;
  auto markers = node->create_subscription<visualization_msgs::msg::MarkerArray>(
      "/planner/surface_waypoints", rclcpp::QoS(1).transient_local(),
    [&](visualization_msgs::msg::MarkerArray::ConstSharedPtr message) {
      waypoint_markers = *message;
    });
  std::string backend;
  geometry_msgs::msg::PoseStamped received, second_received;
  auto plan = node->create_service<roscon_msgs::srv::PlanPointToPoint>(
      "/planner/plan_point_to_point",
    [&](roscon_msgs::srv::PlanPointToPoint::Request::ConstSharedPtr req,
    roscon_msgs::srv::PlanPointToPoint::Response::SharedPtr res) {
      ++plans;
      received = req->target;
      second_received = req->second_target;
      EXPECT_EQ(req->ompl_planner, "prm");
      EXPECT_EQ(req->optimizer, "chomp");
      res->success = true;
      res->message = "validated";
      });
  auto select = node->create_service<roscon_msgs::srv::SetCollisionBackend>(
      "/planner/set_backend",
    [&](roscon_msgs::srv::SetCollisionBackend::Request::ConstSharedPtr req,
    roscon_msgs::srv::SetCollisionBackend::Response::SharedPtr res) {
      backend = req->backend;
      res->success = true;
      });
  auto validate = node->create_service<roscon_msgs::srv::ValidateTrajectory>(
      "/planner/validate", [&](roscon_msgs::srv::ValidateTrajectory::Request::ConstSharedPtr req,
    roscon_msgs::srv::ValidateTrajectory::Response::SharedPtr res) {
      ++validations;
      EXPECT_TRUE(req->trajectory.points.empty());
      res->valid = true;
      });
  auto play = node->create_service<std_srvs::srv::Trigger>(
      "/planner/play", [&](std_srvs::srv::Trigger::Request::ConstSharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res) {
      ++plays;
      res->success = true;
      });
  auto stop = node->create_service<std_srvs::srv::Trigger>(
      "/planner/stop", [&](std_srvs::srv::Trigger::Request::ConstSharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res) {
      ++stops;
      res->success = true;
      });
  auto reset = node->create_service<std_srvs::srv::Trigger>(
      "/planner/reset", [&](std_srvs::srv::Trigger::Request::ConstSharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res) {
      ++resets;
      res->success = true;
      });
  roscon_rviz_plugins::PlannerPanel panel;
  panel.onInitialize();
  panel.resize(480, 800);
  panel.show();
  auto wait = [&](const std::function<bool()> & condition) {
      const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(8);
      while (std::chrono::steady_clock::now() < end) {
        pose_pub->publish(pose);
        std_msgs::msg::String status;
        status.data = "Ready";
        status_pub->publish(status);
        QApplication::processEvents();
        executor.spin_some();
        if (condition()) {
          return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      return false;
    };
  auto *plan_button = panel.findChild<QPushButton *>("plan_point_to_point");
  auto *demo_button = panel.findChild<QPushButton *>("demo_target");
  ASSERT_TRUE(wait([&]() {return plan_button->isEnabled() && demo_button->isEnabled();}));
  demo_button->click();
  auto *algorithms = panel.findChild<QComboBox *>("planning_algorithm");
  auto *optimizers = panel.findChild<QComboBox *>("optimization_algorithm");
  ASSERT_NE(algorithms, nullptr);
  ASSERT_NE(optimizers, nullptr);
  EXPECT_EQ(algorithms->count(), 3);
  EXPECT_EQ(optimizers->count(), 2);
  algorithms->setCurrentIndex(algorithms->findData("prm"));
  optimizers->setCurrentIndex(optimizers->findData("chomp"));
  panel.findChild<QComboBox *>("collision_backend")->setCurrentText("sdf");
  ASSERT_TRUE(wait([&]() {return backend == "sdf" && plan_button->isEnabled();}));
  auto *point_status = panel.findChild<QLabel *>("point_planning_status");
  auto *point_time = panel.findChild<QLabel *>("point_planning_time");
  auto *surface_status = panel.findChild<QLabel *>("surface_planning_status");
  auto *surface_time = panel.findChild<QLabel *>("surface_planning_time");
  auto *point_method = panel.findChild<QLabel *>("point_timed_method");
  EXPECT_EQ(panel.findChild<QWidget *>("planning_time_history"), nullptr);
  ASSERT_NE(point_status, nullptr);
  ASSERT_NE(point_time, nullptr);
  ASSERT_NE(surface_status, nullptr);
  ASSERT_NE(surface_time, nullptr);
  ASSERT_NE(point_method, nullptr);
  EXPECT_EQ(point_status->text(), "Not started");
  EXPECT_EQ(point_time->text(), "--");
  auto *scroll = panel.findChild<QScrollArea *>("planner_scroll");
  QApplication::processEvents();
  const int content_height = scroll->widget()->height();
  const int plan_y = plan_button->mapTo(scroll->widget(), QPoint()).y();
  plan_button->setFocus();
  QApplication::processEvents();
  const int scroll_position = scroll->verticalScrollBar()->value();
  plan_button->click();
  EXPECT_EQ(point_status->text(), "Planning...");
  // The server has not been spun yet: the panel must show live elapsed time,
  // but must not invent a completed timing result.
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  QApplication::processEvents();
  EXPECT_GE(point_time->text().split(' ').front().toDouble(), 0.05);
  ASSERT_TRUE(wait([&]() {return plans == 1 && plan_button->isEnabled();}));
  EXPECT_EQ(point_status->text(), "Succeeded: validated");
  EXPECT_TRUE(point_time->text().endsWith(" s"));
  EXPECT_GT(point_time->text().split(' ').front().toDouble(), 0.0);
  QApplication::processEvents();
  EXPECT_EQ(scroll->widget()->height(), content_height);
  EXPECT_EQ(plan_button->mapTo(scroll->widget(), QPoint()).y(), plan_y);
  EXPECT_EQ(scroll->verticalScrollBar()->value(), scroll_position);
  auto *status_label = panel.findChild<QLabel *>("planner_status");
  status_label->setText(QString("Long backend status message ").repeated(30));
  QApplication::processEvents();
  EXPECT_EQ(scroll->widget()->height(), content_height);
  EXPECT_EQ(plan_button->mapTo(scroll->widget(), QPoint()).y(), plan_y);
  const QString completed_point_time = point_time->text();
  const QString completed_point_method = point_method->text();
  optimizers->setCurrentIndex(optimizers->findData("none"));
  EXPECT_EQ(point_method->text(), completed_point_method);
  optimizers->setCurrentIndex(optimizers->findData("chomp"));
  EXPECT_EQ(received.header.frame_id, "base_link");
  EXPECT_DOUBLE_EQ(received.pose.position.y, 0.2);
  panel.findChild<QPushButton *>("validate_path")->click();
  ASSERT_TRUE(wait([&]() {return validations == 1 && plan_button->isEnabled();}));
  panel.findChild<QPushButton *>("play_path")->click();
  ASSERT_TRUE(wait([&]() {return plays == 1 && plan_button->isEnabled();}));
  panel.findChild<QPushButton *>("stop_path")->click();
  ASSERT_TRUE(wait([&]() {return stops == 1 && plan_button->isEnabled();}));
  panel.findChild<QPushButton *>("reset_planner")->click();
  ASSERT_TRUE(wait([&]() {return resets == 1 && plan_button->isEnabled();}));
  EXPECT_EQ(point_time->text(), completed_point_time);
  // Separate tabs retain their editors and route to the appropriate planner.
  auto *tabs = panel.findChild<QTabWidget *>("planner_tabs");
  ASSERT_NE(tabs, nullptr);
  ASSERT_EQ(tabs->count(), 2);
  EXPECT_EQ(tabs->tabText(0), "Point to Point");
  EXPECT_EQ(tabs->tabText(1), "Surface");
  EXPECT_TRUE(tabs->widget(0)->isAncestorOf(algorithms));
  EXPECT_TRUE(tabs->widget(0)->isAncestorOf(plan_button));
  const double point_draft = panel.findChild<QDoubleSpinBox *>("target_1")->value();
  tabs->setCurrentIndex(1);
  panel.findChild<QComboBox *>("surface_ik_method")->setCurrentIndex(1);
  plan_button = panel.findChild<QPushButton *>("plan_surface");
  demo_button = panel.findChild<QPushButton *>("surface_demo_target");
  EXPECT_TRUE(tabs->widget(1)->isAncestorOf(plan_button));
  EXPECT_FALSE(plan_button->isEnabled());
  EXPECT_FALSE(algorithms->isVisible());
  auto *list = panel.findChild<QListWidget *>("surface_waypoints");
  auto *add = panel.findChild<QPushButton *>("add_waypoint");
  panel.findChild<QPushButton *>("surface_copy_current")->click();
  add->click();
  demo_button->click();
  add->click();
  ASSERT_EQ(list->count(), 2);
  EXPECT_TRUE(tabs->widget(1)->isAncestorOf(list));
  const double surface_draft = panel.findChild<QDoubleSpinBox *>("surface_target_1")->value();
  tabs->setCurrentIndex(0);
  EXPECT_FALSE(list->isVisible());
  if (const char *screenshot = std::getenv("PLANNER_PANEL_SCREENSHOT")) {
    panel.resize(620, 1100);
    for (int i = 0; i < 3; ++i) {QApplication::processEvents();}
    EXPECT_TRUE(panel.grab().save(QString(screenshot) + ".point.png"));
  }
  tabs->setCurrentIndex(1);
  EXPECT_EQ(list->count(), 2);
  EXPECT_DOUBLE_EQ(panel.findChild<QDoubleSpinBox *>("surface_target_1")->value(), surface_draft);
  list->setCurrentRow(0);
  panel.findChild<QDoubleSpinBox *>("surface_target_0")->setValue(0.45);
  panel.findChild<QPushButton *>("update_waypoint")->click();
  panel.findChild<QPushButton *>("waypoint_down")->click();
  list->setCurrentRow(0);
  panel.findChild<QPushButton *>("remove_waypoint")->click();
  ASSERT_EQ(list->count(), 1);
  demo_button->click();
  add->click();
  panel.findChild<QPushButton *>("waypoint_up")->click();
  ASSERT_TRUE(wait([&]() {
      return plan_button->isEnabled() && waypoint_markers.markers.size() == 10u;
                                                                                                    }));
  // Optional artifact for visual inspection of the populated editor.
  if (const char *screenshot = std::getenv("PLANNER_PANEL_SCREENSHOT")) {
    panel.resize(620, 1100);
    QApplication::processEvents();
    EXPECT_TRUE(panel.grab().save(screenshot));
  }
  EXPECT_EQ(waypoint_markers.markers[0].action, visualization_msgs::msg::Marker::DELETEALL);
  EXPECT_EQ(waypoint_markers.markers[1].points.size(), 2u);
  EXPECT_EQ(waypoint_markers.markers[1].header.frame_id, "base_link");
  plan_button->click();
  EXPECT_EQ(surface_status->text(), "Planning...");
  EXPECT_FALSE(add->isEnabled()); // No draft changes while a request is running.
  ASSERT_TRUE(wait([&]() {return surface_plans == 1 && plan_button->isEnabled();}));
  EXPECT_TRUE(surface_status->text().startsWith("Succeeded:"));
  EXPECT_TRUE(surface_time->text().endsWith(" s"));
  EXPECT_GT(surface_time->text().split(' ').front().toDouble(), 0.0);
  EXPECT_EQ(point_time->text(), completed_point_time);
  EXPECT_EQ(point_status->text(), "Succeeded: validated");
  EXPECT_EQ(surface_request.ik_method, "mdn");
  EXPECT_TRUE(surface_request.start.name.empty());
  EXPECT_EQ(surface_request.waypoints.header.frame_id, "base_link");
  ASSERT_EQ(surface_request.waypoints.poses.size(), 2u);
  EXPECT_DOUBLE_EQ(surface_request.waypoints.poses[0].position.y, 0.2);
  EXPECT_DOUBLE_EQ(surface_request.waypoints.poses[1].position.x, 0.45);
  EXPECT_DOUBLE_EQ(surface_request.waypoints.poses[0].orientation.w, 1.0);
  EXPECT_TRUE(panel.findChild<QPushButton *>("play_path")->isEnabled());
  tabs->setCurrentIndex(0);
  EXPECT_FALSE(panel.findChild<QPushButton *>("play_path")->isEnabled());
  tabs->setCurrentIndex(1);
  EXPECT_TRUE(panel.findChild<QPushButton *>("play_path")->isEnabled());
  panel.findChild<QComboBox *>("surface_ik_method")->setCurrentIndex(0);
  plan_button->click();
  ASSERT_TRUE(wait([&]() {return surface_plans == 2 && plan_button->isEnabled();}));
  EXPECT_TRUE(surface_status->text().startsWith("Failed:"));
  EXPECT_TRUE(surface_status->text().contains("Waypoint 2:"));
  EXPECT_TRUE(surface_time->text().endsWith(" s"));
  EXPECT_FALSE(panel.findChild<QPushButton *>("play_path")->isEnabled());
  panel.findChild<QPushButton *>("clear_waypoints")->click();
  ASSERT_TRUE(wait([&]() {return waypoint_markers.markers.size() == 1u;}));
  EXPECT_EQ(list->count(), 0);
  EXPECT_FALSE(plan_button->isEnabled());
  tabs->setCurrentIndex(0);
  EXPECT_TRUE(algorithms->isVisible());
  EXPECT_DOUBLE_EQ(panel.findChild<QDoubleSpinBox *>("target_1")->value(), point_draft);
  EXPECT_EQ(node->count_publishers("/joint_states"), 0u);
  EXPECT_NE(panel.findChild<QScrollArea *>("planner_scroll"), nullptr);
  auto selection_pub = node->create_publisher<roscon_msgs::msg::RobotSelection>(
      "/planner/robots", rclcpp::QoS(1).transient_local());
  roscon_msgs::msg::RobotSelection selection;
  selection.robots = {"robot_1", "robot_2"};
  selection.active_robot = "robot_1";
  std::string selected_robot;
  auto select_robot = node->create_service<roscon_msgs::srv::SelectRobot>("/planner/select_robot",
      [&](roscon_msgs::srv::SelectRobot::Request::ConstSharedPtr request,
      roscon_msgs::srv::SelectRobot::Response::SharedPtr response) {
        selected_robot = request->robot;
        selection.active_robot = selected_robot;
        selection_pub->publish(selection);
        response->success = true;
    });
  selection_pub->publish(selection);
  auto *robots = panel.findChild<QComboBox *>("planning_robot");
  ASSERT_TRUE(wait([&]() {return robots->isVisible() && robots->isEnabled();}));
  EXPECT_EQ(robots->count(), 2);
  tabs->setCurrentIndex(1);
  ASSERT_TRUE(wait([&]() {return add->isEnabled();}));
  add->click();
  EXPECT_EQ(list->count(), 1);
  robots->setCurrentIndex(1);
  ASSERT_TRUE(wait([&]() {return selected_robot == "robot_2" && list->count() == 0;}));
  EXPECT_FALSE(panel.findChild<QPushButton *>("play_path")->isEnabled());
  selection.robots.push_back("both");
  selection_pub->publish(selection);
  ASSERT_TRUE(wait([&]() {return robots->count() == 3 && robots->isEnabled();}));
  QApplication::processEvents();
  const int single_editor_height = panel.findChild<QTabWidget *>("surface_pose_editors")->height();
  const int single_plan_y = plan_button->mapTo(scroll->widget(), QPoint()).y();
  robots->setFocus();
  QApplication::processEvents();
  const int robot_scroll_position = scroll->verticalScrollBar()->value();
  robots->setCurrentIndex(2);
  ASSERT_TRUE(wait([&]() {return selected_robot == "both";}));
  auto second_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/planner/second_current_pose", rclcpp::QoS(1).transient_local());
  auto second_pose = pose;
  second_pose.header.frame_id = "robot_2_base_link";
  second_pose.pose.position.y = -0.3;
  second_pub->publish(second_pose);
  ASSERT_TRUE(wait([&]() {
      second_pub->publish(second_pose);
      return add->isEnabled() &&
             panel.findChild<QDoubleSpinBox *>("surface_second_target_1")->value() == -0.3;
                                                                                                                                   }));
  EXPECT_EQ(panel.findChild<QTabWidget *>("surface_pose_editors")->height(), single_editor_height);
  EXPECT_EQ(plan_button->mapTo(scroll->widget(), QPoint()).y(), single_plan_y);
  EXPECT_EQ(scroll->verticalScrollBar()->value(), robot_scroll_position);
  add->click();
  plan_button->click();
  ASSERT_TRUE(wait([&]() {return surface_plans == 3;}));
  ASSERT_EQ(surface_request.second_waypoints.poses.size(), 1u);
  EXPECT_EQ(surface_request.second_waypoints.header.frame_id, "robot_2_base_link");
  EXPECT_DOUBLE_EQ(surface_request.second_waypoints.poses[0].position.y, -0.3);
  ASSERT_TRUE(wait([&]() {return plan_button->isEnabled();}));
  tabs->setCurrentIndex(0);
  panel.findChild<QPushButton *>("copy_current")->click();
  panel.findChild<QPushButton *>("plan_point_to_point")->click();
  ASSERT_TRUE(wait([&]() {return second_received.header.frame_id == "robot_2_base_link";}));
  EXPECT_DOUBLE_EQ(second_received.pose.position.y, -0.3);
  ASSERT_TRUE(wait([&]() {
      return panel.findChild<QPushButton *>("plan_point_to_point")->isEnabled();
    }));
  if (const char *screenshot = std::getenv("PLANNER_PANEL_SCREENSHOT")) {
    panel.resize(480, 900);
    QApplication::processEvents();
    EXPECT_TRUE(panel.grab().save(QString(screenshot) + ".dual.png"));
  }
}
int main(int argc, char **argv)
{
  QApplication application(argc, argv);
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

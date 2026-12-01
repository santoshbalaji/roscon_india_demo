#include "roscon_rviz_plugins/planner_panel.hpp"
#include <QFormLayout>
#include <QGroupBox>
#include <QGridLayout>
#include <QApplication>
#include <QToolButton>
#include <QHBoxLayout>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <QTabBar>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace roscon_rviz_plugins
{
static constexpr double degrees = 180.0 / 3.141592653589793;
PlannerPanel::PlannerPanel(QWidget *parent)
: rviz_common::Panel(parent)
{
  auto *outer = new QVBoxLayout(this);
  auto *scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setObjectName("planner_scroll");
  auto *content = new QWidget(scroll);
  auto *layout = new QVBoxLayout(content);
  status_ = new QLabel("Waiting for planner...", content);
  status_->setWordWrap(true);
  status_->setObjectName("planner_status");
  layout->addWidget(status_);
  feedback_ = new QLabel("Set a target or use RViz Interact to drag the handles.", content);
  feedback_->setWordWrap(true);
  layout->addWidget(feedback_);
  backend_ = new QComboBox(content);
  backend_->setObjectName("collision_backend");
  backend_->addItems({"fcl", "spheres", "sdf"});
  auto *shared_form = new QFormLayout();
  robot_ = new QComboBox(content);
  robot_->setObjectName("planning_robot");
  robot_label_ = new QLabel("Robot", content);
  shared_form->addRow(robot_label_, robot_);
  robot_->addItem("Single arm");
  robot_->setEnabled(false);
  connect(robot_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this]() {
      if (!node_ || busy_ || !robot_client_->service_is_ready()) {return;}
      auto request = std::make_shared<roscon_msgs::srv::SelectRobot::Request>();
      request->robot = robot_->currentData().toString().toStdString();
      setBusy(true);
      feedback_->setText("Selecting robot; previous plan will be cleared...");
      robot_client_->async_send_request(request,
      [this](rclcpp::Client<roscon_msgs::srv::SelectRobot>::SharedFuture future) {
        const auto response = future.get();
        feedback_->setText(QString::fromStdString(response->message));
        if (!response->success) {
          const QSignalBlocker blocker(robot_);
          robot_->setCurrentIndex(robot_->findData(QString::fromStdString(active_robot_)));
        }
        setBusy(false);
      });
  });
  shared_form->addRow("Collision checker", backend_);
  layout->addLayout(shared_form);
  tabs_ = new QTabWidget(content);
  tabs_->setObjectName("planner_tabs");
  tabs_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
  layout->addWidget(tabs_);
  std::array<QVBoxLayout *, 2> tab_layouts;
  const std::array<QString, 6> names = {"X (m)", "Y (m)", "Z (m)",
    "Roll (deg)", "Pitch (deg)", "Yaw (deg)"};
  // Each tab owns its pose editor and keeps its draft when switching tabs.
  for (size_t tab = 0; tab < targets_.size(); ++tab) {
    auto *page = new QWidget(tabs_);
    page->setSizePolicy(QSizePolicy::Preferred,
        tab == 0 ? QSizePolicy::Preferred : QSizePolicy::Ignored);
    auto *tab_layout = new QVBoxLayout(page);
    tab_layout->setAlignment(Qt::AlignTop);
    tab_layouts[tab] = tab_layout;
    tabs_->addTab(page, tab == 0 ? "Point to Point" : "Surface");
    auto *description = new QLabel(tab == 0 ?
          "Sampling-based free-space planning to a single target pose." :
          "Follow ordered poses using the selected IK method.", page);
    description->setWordWrap(true);
    tab_layout->addWidget(description);
    const QString prefix = tab == 0 ? "" : "surface_";
    auto *editors = new QTabWidget(page);
    pose_editors_[tab] = editors;
    editors->setObjectName(prefix + "pose_editors");
    for (size_t arm = 0; arm < 2; ++arm) {
      auto *editor = new QWidget(editors);
      auto *grid = new QGridLayout(editor);
      editors->addTab(editor, arm == 0 ? "Target" : "Robot 2");
      editors->setTabToolTip(arm, "Pose relative to this robot's base frame");
      auto & fields = arm == 0 ? targets_[tab] : second_targets_[tab];
      for (size_t i = 0; i < fields.size(); ++i) {
        auto *field = new QDoubleSpinBox(editor);
        fields[i] = field;
        field->setObjectName(prefix + (arm == 0 ? "target_" : "second_target_") +
          QString::number(i));
        field->setRange(i < 3 ? -10.0 : -180.0, i < 3 ? 10.0 : 180.0);
        field->setDecimals(i < 3 ? 4 : 2);
        field->setSingleStep(i < 3 ? 0.01 : 1.0);
        connect(field, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
          [this, tab, arm]() {
            (arm == 0 ? draft_ready_ : second_draft_ready_)[tab] = true;
          });
        grid->addWidget(new QLabel(names[i], editor), i % 3, (i / 3) * 2);
        grid->addWidget(field, i % 3, (i / 3) * 2 + 1);
      }
    }
    editors->setFixedHeight(editors->sizeHint().height());
    editors->tabBar()->setTabVisible(1, false);
    tab_layout->addWidget(editors);
    copies_[tab] = new QPushButton("Copy current pose", page);
    copies_[tab]->setObjectName(prefix + "copy_current");
    demos_[tab] = new QPushButton("Load demo target", page);
    demos_[tab]->setObjectName(prefix + "demo_target");
    auto *pose_buttons = new QHBoxLayout();
    pose_buttons->addWidget(copies_[tab]);
    pose_buttons->addWidget(demos_[tab]);
    tab_layout->addLayout(pose_buttons);
    connect(copies_[tab], &QPushButton::clicked, this, [this]() {
        fillTarget(current_pose_);
        if (bothArms()) {
          fillTarget(second_current_, true);
        }
    });
    connect(demos_[tab], &QPushButton::clicked, this, [this]() {
        fillTarget(demo_pose_);
        if (bothArms()) {
          fillTarget(second_demo_, true);
        }
    });
  }
  QHBoxLayout *row;
  waypoint_controls_ = new QWidget(content);
  auto *waypoint_layout = new QVBoxLayout(waypoint_controls_);
  waypoint_layout->setContentsMargins(0, 0, 0, 0);
  auto *hint = new QLabel("Edit XYZ / RPY above, then Add pose. Select a row to edit it.\n"
                         "Waypoints are visited from top to bottom.", content);
  hint->setWordWrap(true);
  waypoint_layout->addWidget(hint);
  waypoint_list_ = new QListWidget(content);
  waypoint_list_->setObjectName("surface_waypoints");
  waypoint_list_->setFixedHeight(100);
  waypoint_layout->addWidget(waypoint_list_);
  auto make_button = [&](const QString & label, const QString & name) {
      auto *button = new QPushButton(label, content);
      button->setObjectName(name);
      return button;
    };
  add_waypoint_ = make_button("Add pose", "add_waypoint");
  update_waypoint_ = make_button("Update selected", "update_waypoint");
  remove_waypoint_ = make_button("Remove", "remove_waypoint");
  clear_waypoints_ = make_button("Clear", "clear_waypoints");
  waypoint_up_ = make_button("Move up", "waypoint_up");
  waypoint_down_ = make_button("Move down", "waypoint_down");
  row = new QHBoxLayout();
  for (auto *button : {add_waypoint_, update_waypoint_, remove_waypoint_}) {
    row->addWidget(button);
  }
  waypoint_layout->addLayout(row);
  row = new QHBoxLayout();
  for (auto *button : {waypoint_up_, waypoint_down_, clear_waypoints_}) {
    row->addWidget(button);
  }
  waypoint_layout->addLayout(row);
  tab_layouts[1]->addWidget(waypoint_controls_);
  auto *surface_method = new QFormLayout();
  surface_ik_ = new QComboBox(content);
  surface_ik_->setObjectName("surface_ik_method");
  surface_ik_->addItem("IPOPT", "ipopt");
  surface_ik_->addItem("MDN + DLS", "mdn");
  surface_method->addRow("IK method", surface_ik_);
  tab_layouts[1]->addLayout(surface_method);
  connect(surface_ik_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this]() {
      surface_dirty_ = true;
      if (node_) {updateControls();}
  });
  auto *algorithms = new QFormLayout();
  algorithm_ = new QComboBox(content);
  algorithm_->setObjectName("planning_algorithm");
  algorithm_->addItem("RRTConnect", "rrt_connect");
  algorithm_->addItem("RRTstar", "rrt_star");
  algorithm_->addItem("PRM", "prm");
  optimizer_ = new QComboBox(content);
  optimizer_->setObjectName("optimization_algorithm");
  optimizer_->addItem("CHOMP-style covariant", "chomp");
  optimizer_->addItem("None (OMPL only)", "none");
  algorithms->addRow("Sampling planner", algorithm_);
  algorithms->addRow("Optimizer", optimizer_);
  tab_layouts[0]->addLayout(algorithms);
  for (size_t tab = 0; tab < plans_.size(); ++tab) {
    plans_[tab] = new QPushButton(tab == 0 ? "Plan point to point" : "Plan surface path", content);
    plans_[tab]->setObjectName(tab == 0 ? "plan_point_to_point" : "plan_surface");
    tab_layouts[tab]->addWidget(plans_[tab]);
    planning_status_[tab] = new QLabel("Not started", content);
    planning_status_[tab]->setWordWrap(true);
    planning_status_[tab]->setTextFormat(Qt::PlainText);
    planning_status_[tab]->setObjectName(tab == 0 ?
      "point_planning_status" : "surface_planning_status");
    planning_time_[tab] = new QLabel("--", content);
    planning_time_[tab]->setObjectName(tab == 0 ?
      "point_planning_time" : "surface_planning_time");
    planning_time_[tab]->setToolTip(
      "Total elapsed wall time for the planning request: IK, search/refinement, "
      "and validation, including ROS/UI overhead. Excludes playback. "
      "This is not an isolated collision-check or optimizer measurement.");
    planning_method_[tab] = new QLabel("--", content);
    planning_method_[tab]->setWordWrap(true);
    planning_method_[tab]->setTextFormat(Qt::PlainText);
    planning_method_[tab]->setObjectName(tab == 0 ?
      "point_timed_method" : "surface_timed_method");
    auto *result = new QFormLayout();
    result->addRow("Planning status", planning_status_[tab]);
    result->addRow("Total planning time", planning_time_[tab]);
    result->addRow("Timed method", planning_method_[tab]);
    tab_layouts[tab]->addLayout(result);
    connect(plans_[tab], &QPushButton::clicked, this, &PlannerPanel::plan);
  }
  validate_ = new QPushButton("Validate stored path", content);
  validate_->setObjectName("validate_path");
  layout->addWidget(validate_);
  play_ = new QPushButton("Play / resume", content);
  play_->setObjectName("play_path");
  stop_ = new QPushButton("Pause", content);
  stop_->setObjectName("stop_path");
  row = new QHBoxLayout();
  row->addWidget(play_);
  row->addWidget(stop_);
  layout->addLayout(row);
  reset_ = new QPushButton("Reset to demo start", content);
  reset_->setObjectName("reset_planner");
  layout->addWidget(reset_);
  current_label_ = new QLabel(content);
  current_label_->setWordWrap(true);
  layout->addWidget(current_label_);
  joints_label_ = new QLabel(content);
  joints_label_->setWordWrap(true);
  layout->addWidget(joints_label_);
  auto *note = new QLabel("Green line: validated tool path. Red line: needs validation.\n"
                          "Backend changes pause playback. Validation samples every path segment.\n"
                          "Playback and reset are visualization only; no hardware commands.",
                          content);
  note->setText(note->text() +
      "\nSurface: numbered RGB axes show requested poses; cyan connects them.");
  note->setWordWrap(true);
  layout->addWidget(note);
  for (auto *label : {status_, feedback_, planning_status_[0], planning_status_[1],
      planning_method_[0], planning_method_[1], current_label_})
  {
    label->setFixedHeight(label->fontMetrics().lineSpacing() * 2 + 4);
    label->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    label->setTextFormat(Qt::PlainText);
    label->setAlignment(Qt::AlignLeft | Qt::AlignTop);
  }
  auto *details = new QToolButton(content);
  details->setText("Current joint values");
  details->setCheckable(true);
  details->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
  details->setArrowType(Qt::RightArrow);
  layout->removeWidget(joints_label_);
  layout->addWidget(details);
  joints_label_->hide();
  layout->addWidget(joints_label_);
  connect(details, &QToolButton::toggled, this, [this, details](bool expanded) {
      details->setArrowType(expanded ? Qt::DownArrow : Qt::RightArrow);
      joints_label_->setVisible(expanded);
  });
  layout->addStretch();
  tabs_->setFixedHeight(tabs_->currentWidget()->sizeHint().height() +
    tabs_->tabBar()->sizeHint().height() + 4);
  scroll->setWidget(content);
  outer->addWidget(scroll);
  connect(tabs_, &QTabWidget::currentChanged, this, [this](int tab) {
      for (int i = 0; i < tabs_->count(); ++i) {
        tabs_->widget(i)->setSizePolicy(QSizePolicy::Preferred,
          i == tab ? QSizePolicy::Preferred : QSizePolicy::Ignored);
      }
      tabs_->setFixedHeight(tabs_->currentWidget()->sizeHint().height() +
        tabs_->tabBar()->sizeHint().height() + 4);
      feedback_->setText(tab ==
        0 ? "Point to Point: set a target pose and choose a sampling planner." :
                                 "Surface: add ordered poses, then plan the surface path.");
      if (!draft_ready_[tab] && current_ready_) {fillTarget(current_pose_);}
      if (bothArms() && !second_draft_ready_[tab] && !second_current_.header.frame_id.empty()) {
        fillTarget(second_current_, true);
      }
      publishWaypoints();
      if (node_) {updateControls();}
  });
  connect(add_waypoint_, &QPushButton::clicked, this, [this]() {
      if (waypoints_.size() >= 1000) {return;}
      waypoint_frame_ = current_pose_.header.frame_id;
      waypoints_.push_back(targetMessage().pose);
      second_waypoints_.push_back(targetMessage(true).pose);
      refreshWaypoints(static_cast<int>(waypoints_.size()) - 1);
  });
  connect(update_waypoint_, &QPushButton::clicked, this, [this]() {
      const int row = waypoint_list_->currentRow();
      if (row < 0) {return;}
      waypoints_[row] = targetMessage().pose;
      second_waypoints_[row] = targetMessage(true).pose;
      refreshWaypoints(row);
  });
  connect(remove_waypoint_, &QPushButton::clicked, this, [this]() {
      const int row = waypoint_list_->currentRow();
      if (row < 0) {return;}
      waypoints_.erase(waypoints_.begin() + row);
      second_waypoints_.erase(second_waypoints_.begin() + row);
      refreshWaypoints(std::min(row, static_cast<int>(waypoints_.size()) - 1));
  });
  connect(clear_waypoints_, &QPushButton::clicked, this, [this]() {
      waypoints_.clear();
      second_waypoints_.clear();
      refreshWaypoints();
  });
  connect(waypoint_up_, &QPushButton::clicked, this, [this]() {moveWaypoint(-1);});
  connect(waypoint_down_, &QPushButton::clicked, this, [this]() {moveWaypoint(1);});
  connect(waypoint_list_, &QListWidget::currentRowChanged, this, [this](int row) {
      if (row >= 0 && row < static_cast<int>(waypoints_.size())) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = waypoint_frame_;
        pose.pose = waypoints_[row];
        fillTarget(pose);
        if (bothArms()) {pose.pose = second_waypoints_[row]; fillTarget(pose, true);}
      }
      if (node_) {updateControls();}
  });
  connect(validate_, &QPushButton::clicked, this, &PlannerPanel::validate);
  connect(backend_, qOverload<int>(&QComboBox::currentIndexChanged), this,
          &PlannerPanel::changeBackend);
  connect(play_, &QPushButton::clicked, this, [this]() {trigger(play_client_);});
  connect(stop_, &QPushButton::clicked, this, [this]() {trigger(stop_client_);});
  connect(reset_, &QPushButton::clicked, this, [this]() {
      surface_dirty_ = true;
      planned_tab_ = -1;
      trigger(reset_client_);
  });
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &PlannerPanel::update);
  for (auto *button : {plans_[0], plans_[1], copies_[0], copies_[1], demos_[0], demos_[1],
      validate_, play_, stop_, reset_})
  {
    button->setEnabled(false);
  }
  backend_->setEnabled(false);
  waypoint_controls_->setEnabled(false);
}
PlannerPanel::~PlannerPanel()
{
  timer_->stop();
  if (node_) {
    executor_.remove_node(node_);
  }
}
void PlannerPanel::onInitialize()
{
  if (node_) {
    return;
  }
  static unsigned int count = 0;
  node_ = std::make_shared<rclcpp::Node>("roscon_planner_panel_" + std::to_string(++count));
  robot_client_ = node_->create_client<roscon_msgs::srv::SelectRobot>("/planner/select_robot");
  robot_sub_ = node_->create_subscription<roscon_msgs::msg::RobotSelection>(
    "/planner/robots", rclcpp::QoS(1).transient_local(),
    [this](roscon_msgs::msg::RobotSelection::ConstSharedPtr message) {
      const auto changed = rclcpp::Time(message->changed_at).nanoseconds();
      const QSignalBlocker blocker(robot_);
      robot_->clear();
      for (const auto & name : message->robots) {
        robot_->addItem(name == "both" ? "Both arms (12 DOF)" : QString::fromStdString(name),
          QString::fromStdString(name));
      }
      robot_->setCurrentIndex(robot_->findData(QString::fromStdString(message->active_robot)));
      if (active_robot_ != message->active_robot || robot_changed_at_ != changed) {
        // Cancel requests and drafts belonging to the previous robot/scene.
        busy_ = false;
        planning_tab_ = -1;
        for (size_t tab = 0; tab < planning_status_.size(); ++tab) {
          planning_status_[tab]->setText("Not started");
          planning_time_[tab]->setText("--");
          planning_method_[tab]->setText("--");
        }
        plan_client_->prune_pending_requests();
        surface_client_->prune_pending_requests();
        validate_client_->prune_pending_requests();
        backend_client_->prune_pending_requests();
        play_client_->prune_pending_requests();
        stop_client_->prune_pending_requests();
        active_robot_ = message->active_robot;
        for (auto *editor : pose_editors_) {
          if (!bothArms()) {editor->setCurrentIndex(0);}
          editor->setTabText(0, bothArms() ? "Robot 1" : "Target");
          editor->tabBar()->setTabVisible(1, bothArms());
        }
        // Latched pose messages may arrive before the mode notification.
        if (!bothArms() || rclcpp::Time(second_current_.header.stamp).nanoseconds() < changed) {
          second_current_ = geometry_msgs::msg::PoseStamped();
        }
        if (!bothArms() || rclcpp::Time(second_demo_.header.stamp).nanoseconds() < changed) {
          second_demo_ = geometry_msgs::msg::PoseStamped();
        }
        second_draft_ready_.fill(false);
        add_waypoint_->setText(bothArms() ? "Add pose pair" : "Add pose");
        robot_changed_at_ = changed;
        planned_tab_ = -1;
        surface_dirty_ = true;
        draft_ready_.fill(false);
        waypoints_.clear();
        second_waypoints_.clear();
        refreshWaypoints();
        current_ready_ = !current_pose_.header.frame_id.empty() &&
        rclcpp::Time(current_pose_.header.stamp).nanoseconds() >= changed;
        demo_ready_ = !demo_pose_.header.frame_id.empty() &&
        rclcpp::Time(demo_pose_.header.stamp).nanoseconds() >= changed;
      }
    });
  surface_client_ = node_->create_client<roscon_msgs::srv::PlanSurface>("/planner/plan_surface");
  waypoint_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/planner/surface_waypoints", rclcpp::QoS(1).transient_local());
  plan_client_ =
    node_->create_client<roscon_msgs::srv::PlanPointToPoint>("/planner/plan_point_to_point");
  backend_client_ =
    node_->create_client<roscon_msgs::srv::SetCollisionBackend>("/planner/set_backend");
  validate_client_ =
    node_->create_client<roscon_msgs::srv::ValidateTrajectory>("/planner/validate");
  play_client_ = node_->create_client<std_srvs::srv::Trigger>("/planner/play");
  stop_client_ = node_->create_client<std_srvs::srv::Trigger>("/planner/stop");
  reset_client_ = node_->create_client<std_srvs::srv::Trigger>("/planner/reset");
  status_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/planner/status", 10, [this](std_msgs::msg::String::ConstSharedPtr message) {
      status_->setText(QString::fromStdString(message->data));
      last_status_ = std::chrono::steady_clock::now();
      });
  backend_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/planner/backend", rclcpp::QoS(1).transient_local(),
    [this](std_msgs::msg::String::ConstSharedPtr message) {
      const QSignalBlocker blocker(backend_);
      backend_->setCurrentText(QString::fromStdString(message->data));
      });
  target_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/planner/target_pose", rclcpp::QoS(1).transient_local(),
    [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
      if (rclcpp::Time(message->header.stamp).nanoseconds() >= robot_changed_at_) {
        fillTarget(*message);
      }
      });
  demo_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/planner/demo_target", rclcpp::QoS(1).transient_local(),
    [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
      if (rclcpp::Time(message->header.stamp).nanoseconds() < robot_changed_at_) {return;}
      demo_pose_ = *message;
      demo_ready_ = true;
      });
  current_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/planner/current_pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
      if (rclcpp::Time(message->header.stamp).nanoseconds() < robot_changed_at_) {return;}
      if (!waypoints_.empty() && waypoint_frame_ != message->header.frame_id) {
        waypoints_.clear();
        second_waypoints_.clear();
        refreshWaypoints();
      }
      current_pose_ = *message;
      current_ready_ = true;
      current_label_->setText(QString("Current XYZ (%1): %2, %3, %4 m")
      .arg(QString::fromStdString(message->header.frame_id))
      .arg(message->pose.position.x, 0, 'f', 4)
      .arg(message->pose.position.y, 0, 'f', 4)
      .arg(message->pose.position.z, 0, 'f', 4));
      });
  joints_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
      if (message->name.size() != message->position.size()) {
        return;
      }
      QString text = "Current joints (rad):";
      for (size_t i = 0; i < message->name.size(); ++i) {
        text += QString("\n%1: %2")
        .arg(QString::fromStdString(message->name[i]))
        .arg(message->position[i], 0, 'f', 4);
      }
      joints_label_->setText(text);
      });
  second_current_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/planner/second_current_pose", 10,
    [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose) {
      if (rclcpp::Time(pose->header.stamp).nanoseconds() < robot_changed_at_) {
        return;
      }
      second_current_ = *pose;
      if (bothArms() && !second_draft_ready_[tabs_->currentIndex()]) {fillTarget(*pose, true);}
    });
  second_demo_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/planner/second_demo_target", rclcpp::QoS(1).transient_local(),
    [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose) {
      if (rclcpp::Time(pose->header.stamp).nanoseconds() >= robot_changed_at_) {
        second_demo_ = *pose;
      }
    });
  second_target_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/planner/second_target_pose", rclcpp::QoS(1).transient_local(),
    [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr pose) {
      if (bothArms() && rclcpp::Time(pose->header.stamp).nanoseconds() >= robot_changed_at_) {
        fillTarget(*pose, true);
      }
    });
  executor_.add_node(node_);
  timer_->start(50);
}
void PlannerPanel::setBusy(bool busy)
{
  // Clear focus before disabling controls, so the scroll area does not follow
  // Qt focus traversal down to a different button.
  if (busy && focusWidget()) {focusWidget()->clearFocus();}
  busy_ = busy;
  updateControls();
}
void PlannerPanel::update()
{
  executor_.spin_some();
  updatePlanningTime();
  for (auto *label : {status_, feedback_, planning_status_[0], planning_status_[1],
      planning_method_[0], planning_method_[1], current_label_})
  {
    label->setToolTip(label->text());
  }
  updateControls();
}
void PlannerPanel::updateControls()
{
  const bool connected =
    current_ready_ && (!bothArms() || !second_current_.header.frame_id.empty()) &&
    std::chrono::duration<double>(std::chrono::steady_clock::now() - last_status_).count() < 2.0;
  robot_->setEnabled(!busy_ && robot_client_->service_is_ready());
  const bool surface = surfaceMode();
  plans_[0]->setEnabled(connected && !busy_ && plan_client_->service_is_ready());
  plans_[1]->setEnabled(connected && !busy_ && surface_client_->service_is_ready() &&
      !waypoints_.empty());
  tabs_->tabBar()->setEnabled(!busy_);
  surface_ik_->setEnabled(connected && !busy_);
  waypoint_controls_->setEnabled(connected && !busy_);
  const int selected = waypoint_list_->currentRow();
  add_waypoint_->setEnabled(waypoints_.size() < 1000);
  update_waypoint_->setEnabled(selected >= 0);
  remove_waypoint_->setEnabled(selected >= 0);
  clear_waypoints_->setEnabled(!waypoints_.empty());
  waypoint_up_->setEnabled(selected > 0);
  waypoint_down_->setEnabled(selected >= 0 && selected + 1 < static_cast<int>(waypoints_.size()));
  validate_->setEnabled(connected && !busy_ && validate_client_->service_is_ready());
  backend_->setEnabled(connected && !busy_ && backend_client_->service_is_ready());
  play_->setEnabled(connected && !busy_ && (planned_tab_ == tabs_->currentIndex()) &&
    (!surface || !surface_dirty_) && play_client_->service_is_ready());
  stop_->setEnabled(connected && !busy_ && stop_client_->service_is_ready());
  reset_->setEnabled(connected && !busy_ && reset_client_->service_is_ready());
  for (size_t tab = 0; tab < targets_.size(); ++tab) {
    copies_[tab]->setEnabled(connected && !busy_);
    demos_[tab]->setEnabled(connected && !busy_ && demo_ready_ &&
      (!bothArms() || !second_demo_.header.frame_id.empty()));
    for (auto *field : second_targets_[tab]) {
      field->setEnabled(!busy_);
    }
    for (auto *field : targets_[tab]) {
      field->setEnabled(!busy_);
    }
  }
  algorithm_->setEnabled(!busy_);
  optimizer_->setEnabled(!busy_);
}
void PlannerPanel::fillTarget(const geometry_msgs::msg::PoseStamped & message, bool second)
{
  auto & target = second ? second_targets_[tabs_->currentIndex()] : targets_[tabs_->currentIndex()];
  (second ? second_draft_ready_ : draft_ready_)[tabs_->currentIndex()] = true;
  const auto & pose = message.pose;
  tf2::Quaternion q(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
  if (q.length2() < 1e-12) {
    return;
  }
  double roll, pitch, yaw;
  tf2::Matrix3x3(q.normalized()).getRPY(roll, pitch, yaw);
  const std::array<double, 6> values = {pose.position.x, pose.position.y, pose.position.z,
    roll * degrees, pitch * degrees, yaw * degrees};
  for (size_t i = 0; i < values.size(); ++i) {
    target[i]->setValue(values[i]);
  }
}
geometry_msgs::msg::PoseStamped PlannerPanel::targetMessage(bool second) const
{
  const auto & target =
    second ? second_targets_[tabs_->currentIndex()] : targets_[tabs_->currentIndex()];
  geometry_msgs::msg::PoseStamped result;
  result.header.frame_id = second ? "robot_2_base_link" : current_pose_.header.frame_id;
  result.pose.position.x = target[0]->value();
  result.pose.position.y = target[1]->value();
  result.pose.position.z = target[2]->value();
  tf2::Quaternion q;
  q.setRPY(target[3]->value() / degrees, target[4]->value() / degrees,
           target[5]->value() / degrees);
  result.pose.orientation.x = q.x();
  result.pose.orientation.y = q.y();
  result.pose.orientation.z = q.z();
  result.pose.orientation.w = q.w();
  return result;
}
void PlannerPanel::startPlanning(int tab)
{
  const QString method = tab == 0 ?
    QString("%1 + %2").arg(algorithm_->currentText(), optimizer_->currentText()) :
    QString("Surface / %1").arg(surface_ik_->currentText());
  const QString robot = active_robot_.empty() ? "Single arm" :
    bothArms() ? "Both arms" : QString::fromStdString(active_robot_);
  // Snapshot the submitted options; subsequent selector changes must not relabel results.
  planning_method_[tab]->setText(QStringList{method, backend_->currentText(), robot}.join(" / "));
  planning_tab_ = tab;
  planning_started_ = std::chrono::steady_clock::now();
  planning_status_[tab]->setText("Planning...");
  updatePlanningTime();
}
void PlannerPanel::updatePlanningTime()
{
  if (planning_tab_ < 0) {return;}
  const double seconds = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - planning_started_).count();
  planning_time_[planning_tab_]->setText(QString("%1 s").arg(seconds, 0, 'f', 3));
}
void PlannerPanel::finishPlanning(int tab, bool success, const QString & message)
{
  if (planning_tab_ != tab) {return;}
  updatePlanningTime();
  planning_tab_ = -1;
  planning_status_[tab]->setText(
    (success ? QString("Succeeded: ") : QString("Failed: ")) + message);

}
void PlannerPanel::plan()
{
  if (surfaceMode()) {
    planSurface();
    return;
  }
  if (busy_ || !plan_client_->service_is_ready()) {
    return;
  }
  surface_dirty_ = true;
  planned_tab_ = -1;
  auto request = std::make_shared<roscon_msgs::srv::PlanPointToPoint::Request>();
  request->target = targetMessage();
  if (bothArms()) {request->second_target = targetMessage(true);}
  request->ompl_planner = algorithm_->currentData().toString().toStdString();
  request->optimizer = optimizer_->currentData().toString().toStdString();
  setBusy(true);
  feedback_->setText("Planning point-to-point motion... The robot stays at its current pose.");
  startPlanning(0);
  plan_client_->async_send_request(
      request,
    [this,
    generation =
    robot_changed_at_](rclcpp::Client<roscon_msgs::srv::PlanPointToPoint>::SharedFuture future) {
      if (generation != robot_changed_at_) {return;}
      const auto response = future.get();
      finishPlanning(0, response->success, QString::fromStdString(response->message));
      planned_tab_ = response->success ? 0 : -1;
      setBusy(false);
      feedback_->setText(QString::fromStdString(
        (response->success ? "Point-to-point path ready: " : "Point-to-point plan rejected: ") +
        response->message));
      });
}
void PlannerPanel::validate()
{
  if (busy_ || !validate_client_->service_is_ready()) {
    return;
  }
  setBusy(true);
  feedback_->setText("Validating every path segment...");
  auto request = std::make_shared<roscon_msgs::srv::ValidateTrajectory::Request>();
  validate_client_->async_send_request(
      request,
    [this,
    generation =
    robot_changed_at_](rclcpp::Client<roscon_msgs::srv::ValidateTrajectory>::SharedFuture future) {
      if (generation != robot_changed_at_) {return;}
      const auto response = future.get();
      setBusy(false);
      feedback_->setText(QString::fromStdString(response->message));
      });
}
void PlannerPanel::changeBackend()
{
  if (!node_ || busy_ || !backend_client_->service_is_ready()) {
    return;
  }
  setBusy(true);
  auto request = std::make_shared<roscon_msgs::srv::SetCollisionBackend::Request>();
  request->backend = backend_->currentText().toStdString();
  backend_client_->async_send_request(
      request,
    [this,
    generation =
    robot_changed_at_](rclcpp::Client<roscon_msgs::srv::SetCollisionBackend>::SharedFuture future) {
      if (generation != robot_changed_at_) {return;}
      const auto response = future.get();
      setBusy(false);
      feedback_->setText(QString::fromStdString(response->message));
      });
}
void PlannerPanel::trigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client)
{
  if (busy_ || !client || !client->service_is_ready()) {
    return;
  }
  setBusy(true);
  client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this,
    generation = robot_changed_at_](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
      if (generation != robot_changed_at_) {return;}
      const auto response = future.get();
      setBusy(false);
      feedback_->setText(QString::fromStdString(response->message));
                             });
}
} // namespace roscon_rviz_plugins
PLUGINLIB_EXPORT_CLASS(roscon_rviz_plugins::PlannerPanel, rviz_common::Panel)

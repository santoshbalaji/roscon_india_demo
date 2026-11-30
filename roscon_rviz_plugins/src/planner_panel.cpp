#include "roscon_rviz_plugins/planner_panel.hpp"
#include <QFormLayout>
#include <QHBoxLayout>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <QTabBar>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace roscon_rviz_plugins {
static constexpr double degrees = 180.0 / 3.141592653589793;
PlannerPanel::PlannerPanel(QWidget *parent) : rviz_common::Panel(parent) {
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
    page->setSizePolicy(QSizePolicy::Preferred, tab == 0 ? QSizePolicy::Preferred : QSizePolicy::Ignored);
    auto *tab_layout = new QVBoxLayout(page);
    tab_layout->setAlignment(Qt::AlignTop);
    tab_layouts[tab] = tab_layout;
    tabs_->addTab(page, tab == 0 ? "Point to Point" : "Surface");
    auto *description = new QLabel(tab == 0
        ? "Sampling-based free-space planning to a single target pose."
        : "Follow an ordered sequence of Cartesian poses using IPOPT IK.", page);
    description->setWordWrap(true);
    tab_layout->addWidget(description);
    auto *form = new QFormLayout();
    const QString prefix = tab == 0 ? "" : "surface_";
    for (size_t i = 0; i < targets_[tab].size(); ++i) {
      auto *field = new QDoubleSpinBox(page);
      targets_[tab][i] = field;
      field->setObjectName(prefix + "target_" + QString::number(i));
      field->setRange(i < 3 ? -10.0 : -180.0, i < 3 ? 10.0 : 180.0);
      field->setDecimals(i < 3 ? 4 : 2);
      field->setSingleStep(i < 3 ? 0.01 : 1.0);
      connect(field, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
              [this, tab]() { draft_ready_[tab] = true; });
      form->addRow(names[i], field);
    }
    tab_layout->addLayout(form);
    copies_[tab] = new QPushButton("Copy current pose", page);
    copies_[tab]->setObjectName(prefix + "copy_current");
    demos_[tab] = new QPushButton("Load demo target", page);
    demos_[tab]->setObjectName(prefix + "demo_target");
    auto *pose_buttons = new QHBoxLayout();
    pose_buttons->addWidget(copies_[tab]);
    pose_buttons->addWidget(demos_[tab]);
    tab_layout->addLayout(pose_buttons);
    connect(copies_[tab], &QPushButton::clicked, this, [this]() { fillTarget(current_pose_); });
    connect(demos_[tab], &QPushButton::clicked, this, [this]() { fillTarget(demo_pose_); });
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
  waypoint_list_->setObjectName("cartesian_waypoints");
  waypoint_list_->setMinimumHeight(100);
  waypoint_layout->addWidget(waypoint_list_);
  auto make_button = [&](const QString &label, const QString &name) {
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
  for (auto *button : {add_waypoint_, update_waypoint_, remove_waypoint_}) row->addWidget(button);
  waypoint_layout->addLayout(row);
  row = new QHBoxLayout();
  for (auto *button : {waypoint_up_, waypoint_down_, clear_waypoints_}) row->addWidget(button);
  waypoint_layout->addLayout(row);
  tab_layouts[1]->addWidget(waypoint_controls_);
  auto *algorithms = new QFormLayout();
  algorithm_ = new QComboBox(content);
  algorithm_->setObjectName("planning_algorithm");
  algorithm_->addItem("RRTConnect", "rrt_connect");
  algorithm_->addItem("RRTstar", "rrt_star");
  algorithm_->addItem("PRM", "prm");
  optimizer_ = new QComboBox(content);
  optimizer_->setObjectName("optimization_algorithm");
  optimizer_->addItem("STOMP", "stomp");
  optimizer_->addItem("CHOMP-style covariant", "chomp");
  optimizer_->addItem("None (OMPL only)", "none");
  algorithms->addRow("Sampling planner", algorithm_);
  algorithms->addRow("Optimizer", optimizer_);
  tab_layouts[0]->addLayout(algorithms);
  for (size_t tab = 0; tab < plans_.size(); ++tab) {
    plans_[tab] = new QPushButton(tab == 0 ? "Plan point to point" : "Plan surface path", content);
    plans_[tab]->setObjectName(tab == 0 ? "plan_motion" : "plan_surface");
    tab_layouts[tab]->addWidget(plans_[tab]);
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
  note->setText(note->text() + "\nSurface: numbered RGB axes show requested poses; cyan connects them.");
  note->setWordWrap(true);
  layout->addWidget(note);
  layout->addStretch();
  scroll->setWidget(content);
  outer->addWidget(scroll);
  connect(tabs_, &QTabWidget::currentChanged, this, [this](int tab) {
    for (int i = 0; i < tabs_->count(); ++i) {
      tabs_->widget(i)->setSizePolicy(QSizePolicy::Preferred,
          i == tab ? QSizePolicy::Preferred : QSizePolicy::Ignored);
    }
    tabs_->updateGeometry();
    feedback_->setText(tab == 0 ? "Point to Point: set a target pose and choose a sampling planner."
                               : "Surface: add ordered poses, then plan the surface path.");
    if (!draft_ready_[tab] && current_ready_) fillTarget(current_pose_);
    publishWaypoints();
    if (node_) updateControls();
  });
  connect(add_waypoint_, &QPushButton::clicked, this, [this]() {
    if (waypoints_.size() >= 1000) return;
    waypoint_frame_ = current_pose_.header.frame_id;
    waypoints_.push_back(targetMessage().pose);
    refreshWaypoints(static_cast<int>(waypoints_.size()) - 1);
  });
  connect(update_waypoint_, &QPushButton::clicked, this, [this]() {
    const int row = waypoint_list_->currentRow();
    if (row < 0) return;
    waypoints_[row] = targetMessage().pose;
    refreshWaypoints(row);
  });
  connect(remove_waypoint_, &QPushButton::clicked, this, [this]() {
    const int row = waypoint_list_->currentRow();
    if (row < 0) return;
    waypoints_.erase(waypoints_.begin() + row);
    refreshWaypoints(std::min(row, static_cast<int>(waypoints_.size()) - 1));
  });
  connect(clear_waypoints_, &QPushButton::clicked, this, [this]() {
    waypoints_.clear();
    refreshWaypoints();
  });
  connect(waypoint_up_, &QPushButton::clicked, this, [this]() { moveWaypoint(-1); });
  connect(waypoint_down_, &QPushButton::clicked, this, [this]() { moveWaypoint(1); });
  connect(waypoint_list_, &QListWidget::currentRowChanged, this, [this](int row) {
    if (row >= 0 && row < static_cast<int>(waypoints_.size())) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = waypoint_frame_;
      pose.pose = waypoints_[row];
      fillTarget(pose);
    }
    if (node_) updateControls();
  });
  connect(validate_, &QPushButton::clicked, this, &PlannerPanel::validate);
  connect(backend_, qOverload<int>(&QComboBox::currentIndexChanged), this,
          &PlannerPanel::changeBackend);
  connect(play_, &QPushButton::clicked, this, [this]() { trigger(play_client_); });
  connect(stop_, &QPushButton::clicked, this, [this]() { trigger(stop_client_); });
  connect(reset_, &QPushButton::clicked, this, [this]() {
    cartesian_dirty_ = true;
    planned_tab_ = -1;
    trigger(reset_client_);
  });
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &PlannerPanel::update);
  for (auto *button : {plans_[0], plans_[1], copies_[0], copies_[1], demos_[0], demos_[1],
                       validate_, play_, stop_, reset_}) {
    button->setEnabled(false);
  }
  backend_->setEnabled(false);
  waypoint_controls_->setEnabled(false);
}
PlannerPanel::~PlannerPanel() {
  timer_->stop();
  if (node_) {
    executor_.remove_node(node_);
  }
}
void PlannerPanel::onInitialize() {
  if (node_) {
    return;
  }
  static unsigned int count = 0;
  node_ = std::make_shared<rclcpp::Node>("roscon_planner_panel_" + std::to_string(++count));
  cartesian_client_ = node_->create_client<roscon_msgs::srv::PlanCartesian>("/planner/plan_cartesian");
  waypoint_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/planner/cartesian_waypoints", rclcpp::QoS(1).transient_local());
  plan_client_ = node_->create_client<roscon_msgs::srv::PlanMotion>("/planner/plan");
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
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) { fillTarget(*message); });
  demo_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/planner/demo_target", rclcpp::QoS(1).transient_local(),
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
        demo_pose_ = *message;
        demo_ready_ = true;
      });
  current_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/planner/current_pose", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
        if (!waypoints_.empty() && waypoint_frame_ != message->header.frame_id) {
          waypoints_.clear();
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
  executor_.add_node(node_);
  timer_->start(50);
}
void PlannerPanel::setBusy(bool busy) {
  busy_ = busy;
  updateControls();
}
void PlannerPanel::update() {
  executor_.spin_some();
  updateControls();
}
void PlannerPanel::updateControls() {
  const bool connected =
      current_ready_ &&
      std::chrono::duration<double>(std::chrono::steady_clock::now() - last_status_).count() < 2.0;
  const bool surface = surfaceMode();
  plans_[0]->setEnabled(connected && !busy_ && plan_client_->service_is_ready());
  plans_[1]->setEnabled(connected && !busy_ && cartesian_client_->service_is_ready() && !waypoints_.empty());
  tabs_->tabBar()->setEnabled(!busy_);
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
  play_->setEnabled(connected && !busy_ && (planned_tab_ == tabs_->currentIndex()) && (!surface || !cartesian_dirty_) && play_client_->service_is_ready());
  stop_->setEnabled(connected && !busy_ && stop_client_->service_is_ready());
  reset_->setEnabled(connected && !busy_ && reset_client_->service_is_ready());
  for (size_t tab = 0; tab < targets_.size(); ++tab) {
    copies_[tab]->setEnabled(connected && !busy_);
    demos_[tab]->setEnabled(connected && !busy_ && demo_ready_);
    for (auto *field : targets_[tab]) field->setEnabled(!busy_);
  }
  algorithm_->setEnabled(!busy_);
  optimizer_->setEnabled(!busy_);
}
void PlannerPanel::fillTarget(const geometry_msgs::msg::PoseStamped &message) {
  auto &target = targets_[tabs_->currentIndex()];
  draft_ready_[tabs_->currentIndex()] = true;
  const auto &pose = message.pose;
  tf2::Quaternion q(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
  if (q.length2() < 1e-12) {
    return;
  }
  double roll, pitch, yaw;
  tf2::Matrix3x3(q.normalized()).getRPY(roll, pitch, yaw);
  const std::array<double, 6> values = {pose.position.x, pose.position.y, pose.position.z,
                                        roll * degrees,  pitch * degrees, yaw * degrees};
  for (size_t i = 0; i < values.size(); ++i) {
    target[i]->setValue(values[i]);
  }
}
geometry_msgs::msg::PoseStamped PlannerPanel::targetMessage() const {
  const auto &target = targets_[tabs_->currentIndex()];
  geometry_msgs::msg::PoseStamped result;
  result.header.frame_id = current_pose_.header.frame_id;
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
void PlannerPanel::plan() {
  if (surfaceMode()) {
    planSurface();
    return;
  }
  if (busy_ || !plan_client_->service_is_ready()) {
    return;
  }
  cartesian_dirty_ = true;
  planned_tab_ = -1;
  auto request = std::make_shared<roscon_msgs::srv::PlanMotion::Request>();
  request->target = targetMessage();
  request->ompl_planner = algorithm_->currentData().toString().toStdString();
  request->optimizer = optimizer_->currentData().toString().toStdString();
  setBusy(true);
  feedback_->setText("Planning point-to-point motion... The robot stays at its current pose.");
  plan_client_->async_send_request(
      request, [this](rclcpp::Client<roscon_msgs::srv::PlanMotion>::SharedFuture future) {
        const auto response = future.get();
        planned_tab_ = response->success ? 0 : -1;
        setBusy(false);
        feedback_->setText(QString::fromStdString(
            (response->success ? "Point-to-point path ready: " : "Point-to-point plan rejected: ") + response->message));
      });
}
void PlannerPanel::validate() {
  if (busy_ || !validate_client_->service_is_ready()) {
    return;
  }
  setBusy(true);
  feedback_->setText("Validating every path segment...");
  auto request = std::make_shared<roscon_msgs::srv::ValidateTrajectory::Request>();
  validate_client_->async_send_request(
      request, [this](rclcpp::Client<roscon_msgs::srv::ValidateTrajectory>::SharedFuture future) {
        const auto response = future.get();
        setBusy(false);
        feedback_->setText(QString::fromStdString(response->message));
      });
}
void PlannerPanel::changeBackend() {
  if (!node_ || busy_ || !backend_client_->service_is_ready()) {
    return;
  }
  setBusy(true);
  auto request = std::make_shared<roscon_msgs::srv::SetCollisionBackend::Request>();
  request->backend = backend_->currentText().toStdString();
  backend_client_->async_send_request(
      request, [this](rclcpp::Client<roscon_msgs::srv::SetCollisionBackend>::SharedFuture future) {
        const auto response = future.get();
        setBusy(false);
        feedback_->setText(QString::fromStdString(response->message));
      });
}
void PlannerPanel::trigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr &client) {
  if (busy_ || !client || !client->service_is_ready()) {
    return;
  }
  setBusy(true);
  client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
                             [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
                               const auto response = future.get();
                               setBusy(false);
                               feedback_->setText(QString::fromStdString(response->message));
                             });
}
} // namespace roscon_rviz_plugins
PLUGINLIB_EXPORT_CLASS(roscon_rviz_plugins::PlannerPanel, rviz_common::Panel)

#include "roscon_rviz_plugins/compute_panel.hpp"
#include <QFormLayout>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>

namespace roscon_rviz_plugins {
ComputePanel::ComputePanel(QWidget *parent) : rviz_common::Panel(parent) {
  auto *layout = new QVBoxLayout(this);
  auto *form = new QFormLayout();
  backend_ = new QComboBox(this);
  backend_->setObjectName("compute_backend");
  backend_->addItems({"fcl", "spheres", "sdf"});
  device_ = new QComboBox(this);
  device_->setObjectName("compute_device");
  device_->addItem("CPU", "cpu");
  device_->addItem("GPU (CUDA)", "cuda");
  form->addRow("Collision checker", backend_);
  form->addRow("Collision device", device_);
  layout->addLayout(form);
  auto *note = new QLabel(
      "OMPL / IK: CPU. FCL: CPU only.\nGPU accelerates sphere and SDF collision checks.", this);
  note->setWordWrap(true);
  layout->addWidget(note);
  apply_ = new QPushButton("Apply collision settings", this);
  apply_->setObjectName("compute_apply");
  layout->addWidget(apply_);
  applied_ = new QLabel("Waiting for planner…", this);
  applied_->setObjectName("compute_applied");
  layout->addWidget(applied_);
  plan_ = new QPushButton("Plan weld cycle", this);
  plan_->setObjectName("welding_replan");
  layout->addWidget(plan_);
  auto *row = new QHBoxLayout();
  play_ = new QPushButton("Play / resume", this);
  pause_ = new QPushButton("Pause", this);
  row->addWidget(play_);
  row->addWidget(pause_);
  layout->addLayout(row);
  feedback_ = new QLabel("Changing settings stops playback and invalidates the old plan.", this);
  feedback_->setObjectName("compute_feedback");
  feedback_->setWordWrap(true);
  feedback_->setTextFormat(Qt::PlainText);
  feedback_->setMinimumHeight(64);
  feedback_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  layout->addWidget(feedback_);
  phase_ = new QLabel(this);
  phase_->setWordWrap(true);
  phase_->setTextFormat(Qt::PlainText);
  phase_->setMinimumHeight(48);
  phase_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  layout->addWidget(phase_);
  layout->addStretch();
  connect(apply_, &QPushButton::clicked, this, &ComputePanel::apply);
  connect(plan_, &QPushButton::clicked, this, [this] { trigger(plan_client_); });
  connect(play_, &QPushButton::clicked, this, [this] { trigger(play_client_); });
  connect(pause_, &QPushButton::clicked, this, [this] { trigger(pause_client_); });
  connect(backend_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
    if (backend_->currentText() == "fcl") {
      device_->setCurrentIndex(0);
    }
    update();
  });
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, [this] {
    executor_.spin_some();
    if (busy_ && std::chrono::steady_clock::now() - started_ > std::chrono::seconds(180)) {
      settings_->prune_pending_requests();
      plan_client_->prune_pending_requests();
      play_client_->prune_pending_requests();
      pause_client_->prune_pending_requests();
      finish(false, "Request timed out. Check planner logs before retrying.");
    }
    update();
  });
  update();
}
ComputePanel::~ComputePanel() {
  timer_->stop();
  if (node_) {
    executor_.remove_node(node_);
  }
}
void ComputePanel::onInitialize() {
  node_ = std::make_shared<rclcpp::Node>("collision_compute_panel");
  executor_.add_node(node_);
  settings_ = node_->create_client<roscon_msgs::srv::SetCollisionBackend>("/planner/set_backend");
  plan_client_ = node_->create_client<std_srvs::srv::Trigger>("/welding/replan");
  play_client_ = node_->create_client<std_srvs::srv::Trigger>("/welding/play");
  pause_client_ = node_->create_client<std_srvs::srv::Trigger>("/welding/pause");
  const auto qos = rclcpp::QoS(1).transient_local();
  backend_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/planner/backend", qos,
      [this](std_msgs::msg::String::ConstSharedPtr msg) { backend = msg->data; });
  device_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/planner/device", qos,
      [this](std_msgs::msg::String::ConstSharedPtr msg) { device = msg->data; });
  status_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/welding/status", qos, [this](std_msgs::msg::String::ConstSharedPtr msg) {
        phase_->setText(QString::fromStdString(msg->data));
      });
  timer_->start(50);
}
void ComputePanel::update() {
  if (!initialized_choices_ && !backend.empty() && !device.empty()) {
    initialized_choices_ = true;
    backend_->setCurrentText(QString::fromStdString(backend));
    device_->setCurrentIndex(
        device_->findData(QString::fromStdString(backend == "fcl" ? "cpu" : device)));
  }
  const bool ready = node_ && settings_->service_is_ready();
  backend_->setEnabled(ready && !busy_);
  device_->setEnabled(ready && !busy_ && backend_->currentText() != "fcl");
  apply_->setEnabled(ready && !busy_);
  const bool welding = node_ && plan_client_->service_is_ready();
  plan_->setVisible(welding);
  play_->setVisible(welding);
  pause_->setVisible(welding);
  plan_->setEnabled(welding && !busy_);
  play_->setEnabled(welding && !busy_);
  pause_->setEnabled(welding && !busy_);
  if (!backend.empty() && !device.empty()) {
    applied_->setText(QString::fromStdString("Applied: " + backend + " / " +
                                             (backend == "fcl" ? "cpu" : device)));
  }
}
void ComputePanel::finish(bool success, const std::string &message) {
  busy_ = false;
  feedback_->setText((success ? "" : "Failed: ") + QString::fromStdString(message));
  feedback_->setToolTip(feedback_->text());
  update();
}
void ComputePanel::apply() {
  if (busy_ || !settings_->service_is_ready()) {
    return;
  }
  busy_ = true;
  started_ = std::chrono::steady_clock::now();
  update();
  auto request = std::make_shared<roscon_msgs::srv::SetCollisionBackend::Request>();
  request->backend = backend_->currentText().toStdString();
  request->device =
      request->backend == "fcl" ? "cpu" : device_->currentData().toString().toStdString();
  settings_->async_send_request(
      request, [this](rclcpp::Client<roscon_msgs::srv::SetCollisionBackend>::SharedFuture future) {
        const auto result = future.get();
        finish(result->success, result->message);
      });
}
void ComputePanel::trigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr &client) {
  if (busy_ || !client || !client->service_is_ready()) {
    return;
  }
  busy_ = true;
  started_ = std::chrono::steady_clock::now();
  feedback_->setText("Working… planning completes before playback.");
  update();
  client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
                             [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
                               const auto result = future.get();
                               finish(result->success, result->message);
                             });
}
} // namespace roscon_rviz_plugins
PLUGINLIB_EXPORT_CLASS(roscon_rviz_plugins::ComputePanel, rviz_common::Panel)

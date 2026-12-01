#pragma once
#include <QComboBox>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <roscon_msgs/srv/set_collision_backend.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace roscon_rviz_plugins {
class ComputePanel : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit ComputePanel(QWidget *parent = nullptr);
  ~ComputePanel() override;
  void onInitialize() override;

private:
  void update();
  void apply();
  void trigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr &client);
  void finish(bool success, const std::string &message);
  QComboBox *backend_, *device_;
  QPushButton *apply_, *plan_, *play_, *pause_;
  QLabel *applied_, *feedback_, *phase_;
  QTimer *timer_;
  bool busy_ = false, initialized_choices_ = false;
  std::chrono::steady_clock::time_point started_;
  std::string backend = "", device = "";
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<roscon_msgs::srv::SetCollisionBackend>::SharedPtr settings_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr plan_client_, play_client_, pause_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr backend_sub_, device_sub_, status_sub_;
};
} // namespace roscon_rviz_plugins

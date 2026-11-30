#include "roscon_rviz_plugins/planner_panel.hpp"
#include <QSignalBlocker>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace roscon_rviz_plugins {
namespace {
constexpr double degrees = 180.0 / 3.141592653589793;
}
bool PlannerPanel::surfaceMode() const {
  return tabs_->currentIndex() == 1;
}

void PlannerPanel::refreshWaypoints(int selection) {
  const QSignalBlocker blocker(waypoint_list_);
  waypoint_list_->clear();
  for (size_t i = 0; i < waypoints_.size(); ++i) {
    const auto &pose = waypoints_[i];
    tf2::Quaternion q(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    waypoint_list_->addItem(QString("%1. XYZ [%2, %3, %4] m\n    RPY [%5, %6, %7] deg")
        .arg(i + 1).arg(pose.position.x, 0, 'f', 4).arg(pose.position.y, 0, 'f', 4)
        .arg(pose.position.z, 0, 'f', 4).arg(roll * degrees, 0, 'f', 2)
        .arg(pitch * degrees, 0, 'f', 2).arg(yaw * degrees, 0, 'f', 2));
  }
  waypoint_list_->setCurrentRow(selection);
  cartesian_dirty_ = true;
  feedback_->setText("Waypoint list changed. Press Plan surface path to update the path.");
  publishWaypoints();
  if (node_) updateControls();
}

void PlannerPanel::moveWaypoint(int direction) {
  const int row = waypoint_list_->currentRow();
  const int next = row + direction;
  if (row < 0 || next < 0 || next >= static_cast<int>(waypoints_.size())) return;
  std::swap(waypoints_[row], waypoints_[next]);
  refreshWaypoints(next);
}

void PlannerPanel::planSurface() {
  if (busy_ || !cartesian_client_->service_is_ready() || waypoints_.empty()) return;
  auto request = std::make_shared<roscon_msgs::srv::PlanCartesian::Request>();
  request->waypoints.header.frame_id = waypoint_frame_;
  request->waypoints.poses = waypoints_;
  // Empty start asks the demo backend to use its authoritative displayed joints.
  // The panel never publishes joint states or guesses the next IK seed.
  cartesian_dirty_ = true;
  planned_tab_ = -1;
  setBusy(true);
  feedback_->setText("Planning surface path with continuous IK seeds...");
  cartesian_client_->async_send_request(request,
      [this](rclcpp::Client<roscon_msgs::srv::PlanCartesian>::SharedFuture future) {
        const auto response = future.get();
        cartesian_dirty_ = !response->success;
        planned_tab_ = response->success ? 1 : -1;
        setBusy(false);
        QString message = response->success ? "Surface path ready. Play to preview. " : "Surface plan rejected. ";
        if (response->failed_waypoint >= 0) message += QString("Waypoint %1: ").arg(response->failed_waypoint + 1);
        feedback_->setText(message + QString::fromStdString(response->message));
      });
}

void PlannerPanel::publishWaypoints() {
  if (!waypoint_pub_) return;
  using Marker = visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray markers;
  Marker clear;
  clear.action = Marker::DELETEALL;
  markers.markers.push_back(clear);
  if (surfaceMode() && !waypoints_.empty()) {
    Marker line;
    line.header.frame_id = waypoint_frame_;
    line.ns = "cartesian_waypoints";
    line.id = 0;
    line.type = Marker::LINE_STRIP;
    line.pose.orientation.w = 1.0;
    line.scale.x = 0.006;
    line.color.g = line.color.b = line.color.a = 1.0;
    for (const auto &pose : waypoints_) line.points.push_back(pose.position);
    markers.markers.push_back(line);
    int id = 1;
    for (size_t i = 0; i < waypoints_.size(); ++i) {
      const auto &pose = waypoints_[i];
      const tf2::Quaternion rotation(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
      // Three colored arrows show the full orientation, including roll.
      for (int axis = 0; axis < 3; ++axis) {
        Marker arrow;
        arrow.header.frame_id = waypoint_frame_;
        arrow.ns = "cartesian_waypoints";
        arrow.id = id++;
        arrow.type = Marker::ARROW;
        arrow.pose = pose;
        tf2::Quaternion direction;
        direction.setRPY(0.0, axis == 2 ? -1.5707963267948966 : 0.0,
                         axis == 1 ? 1.5707963267948966 : 0.0);
        const auto orientation = rotation * direction;
        arrow.pose.orientation.x = orientation.x();
        arrow.pose.orientation.y = orientation.y();
        arrow.pose.orientation.z = orientation.z();
        arrow.pose.orientation.w = orientation.w();
        arrow.scale.x = 0.10;
        arrow.scale.y = arrow.scale.z = 0.012;
        arrow.color.r = axis == 0 ? 1.0 : 0.0;
        arrow.color.g = axis == 1 ? 1.0 : 0.0;
        arrow.color.b = axis == 2 ? 1.0 : 0.0;
        arrow.color.a = 1.0;
        markers.markers.push_back(arrow);
      }
      Marker label;
      label.header.frame_id = waypoint_frame_;
      label.ns = "cartesian_waypoints";
      label.id = id++;
      label.type = Marker::TEXT_VIEW_FACING;
      label.pose.position = pose.position;
      label.pose.position.z += 0.12;
      label.pose.orientation.w = 1.0;
      label.scale.z = 0.05;
      label.color.r = label.color.g = label.color.b = label.color.a = 1.0;
      label.text = std::to_string(i + 1);
      markers.markers.push_back(label);
    }
  }
  waypoint_pub_->publish(markers);
}
} // namespace roscon_rviz_plugins

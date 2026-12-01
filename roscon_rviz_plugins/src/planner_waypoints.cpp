#include "roscon_rviz_plugins/planner_panel.hpp"
#include <QSignalBlocker>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace roscon_rviz_plugins
{
namespace
{
constexpr double degrees = 180.0 / 3.141592653589793;
}
bool PlannerPanel::surfaceMode() const
{
  return tabs_->currentIndex() == 1;
}

void PlannerPanel::refreshWaypoints(int selection)
{
  const QSignalBlocker blocker(waypoint_list_);
  waypoint_list_->clear();
  for (size_t i = 0; i < waypoints_.size(); ++i) {
    const auto & pose = waypoints_[i];
    tf2::Quaternion q(pose.orientation.x, pose.orientation.y, pose.orientation.z,
      pose.orientation.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    waypoint_list_->addItem(QString("%1. XYZ [%2, %3, %4] m\n    RPY [%5, %6, %7] deg")
      .arg(i + 1).arg(pose.position.x, 0, 'f', 4).arg(pose.position.y, 0, 'f', 4)
      .arg(pose.position.z, 0, 'f', 4).arg(roll * degrees, 0, 'f', 2)
      .arg(pitch * degrees, 0, 'f', 2).arg(yaw * degrees, 0, 'f', 2));
    if (bothArms()) {
      const auto & other = second_waypoints_[i].position;
      auto *item = waypoint_list_->item(static_cast<int>(i));
      item->setText(item->text() + QString("\n    Robot 2 XYZ [%1, %2, %3] m")
        .arg(other.x, 0, 'f', 4).arg(other.y, 0, 'f', 4).arg(other.z, 0, 'f', 4));
    }
  }
  waypoint_list_->setCurrentRow(selection);
  surface_dirty_ = true;
  feedback_->setText("Waypoint list changed. Press Plan surface path to update the path.");
  publishWaypoints();
  if (node_) {updateControls();}
}

void PlannerPanel::moveWaypoint(int direction)
{
  const int row = waypoint_list_->currentRow();
  const int next = row + direction;
  if (row < 0 || next < 0 || next >= static_cast<int>(waypoints_.size())) {return;}
  std::swap(waypoints_[row], waypoints_[next]);
  std::swap(second_waypoints_[row], second_waypoints_[next]);
  refreshWaypoints(next);
}

void PlannerPanel::planSurface()
{
  if (busy_ || !surface_client_->service_is_ready() || waypoints_.empty()) {return;}
  auto request = std::make_shared<roscon_msgs::srv::PlanSurface::Request>();
  request->ik_method = surface_ik_->currentData().toString().toStdString();
  request->waypoints.header.frame_id = waypoint_frame_;
  request->waypoints.poses = waypoints_;
  if (bothArms()) {
    request->second_waypoints.header.frame_id = "robot_2_base_link";
    request->second_waypoints.poses = second_waypoints_;
  }
  // Empty start asks the demo backend to use its authoritative displayed joints.
  // The panel never publishes joint states or guesses the next IK seed.
  surface_dirty_ = true;
  planned_tab_ = -1;
  setBusy(true);
  feedback_->setText("Planning surface path with continuous IK seeds...");
  startPlanning(1);
  surface_client_->async_send_request(request,
    [this,
    generation =
    robot_changed_at_](rclcpp::Client<roscon_msgs::srv::PlanSurface>::SharedFuture future) {
      if (generation != robot_changed_at_) {return;}
      const auto response = future.get();
      surface_dirty_ = !response->success;
      planned_tab_ = response->success ? 1 : -1;
      setBusy(false);
      QString message =
      response->success ? "Surface path ready. Play to preview. " : "Surface plan rejected. ";
      if (response->failed_waypoint >= 0) {
        message += QString("Waypoint %1: ").arg(response->failed_waypoint + 1);
      }
      const QString detail = message + QString::fromStdString(response->message);
      finishPlanning(1, response->success, detail);
      feedback_->setText(detail);
      });
}

void PlannerPanel::publishWaypoints()
{
  if (!waypoint_pub_) {return;}
  using Marker = visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray markers;
  Marker clear;
  clear.action = Marker::DELETEALL;
  markers.markers.push_back(clear);
  for (int arm = 0; arm < (bothArms() ? 2 : 1); ++arm) {
    const auto & poses = arm == 0 ? waypoints_ : second_waypoints_;
    const std::string frame = arm == 0 ? waypoint_frame_ : "robot_2_base_link";
    const std::string ns = "surface_waypoints_" + std::to_string(arm);
    if (surfaceMode() && !poses.empty()) {
      Marker line;
      line.header.frame_id = frame;
      line.ns = ns;
      line.id = 0;
      line.type = Marker::LINE_STRIP;
      line.pose.orientation.w = 1.0;
      line.scale.x = 0.006;
      line.color.g = line.color.b = line.color.a = 1.0;
      for (const auto & pose : poses) {
        line.points.push_back(pose.position);
      }
      markers.markers.push_back(line);
      int id = 1;
      for (size_t i = 0; i < poses.size(); ++i) {
        const auto & pose = poses[i];
        const tf2::Quaternion rotation(pose.orientation.x, pose.orientation.y, pose.orientation.z,
          pose.orientation.w);
      // Three colored arrows show the full orientation, including roll.
        for (int axis = 0; axis < 3; ++axis) {
          Marker arrow;
          arrow.header.frame_id = frame;
          arrow.ns = ns;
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
        label.header.frame_id = frame;
        label.ns = ns;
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
  }
  waypoint_pub_->publish(markers);
}
} // namespace roscon_rviz_plugins

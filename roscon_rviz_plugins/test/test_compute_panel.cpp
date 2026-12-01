#include <QApplication>
#include <gtest/gtest.h>
#include <roscon_rviz_plugins/compute_panel.hpp>
#include <thread>

TEST(ComputePanel, AppliesExplicitDeviceAndSurfacesFailures) {
  auto node = std::make_shared<rclcpp::Node>("compute_panel_test");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::string backend, device;
  int requests = 0;
  auto service = node->create_service<roscon_msgs::srv::SetCollisionBackend>(
      "/planner/set_backend",
      [&](roscon_msgs::srv::SetCollisionBackend::Request::ConstSharedPtr req,
          roscon_msgs::srv::SetCollisionBackend::Response::SharedPtr res) {
        backend = req->backend;
        device = req->device;
        ++requests;
        res->success = requests != 2;
        res->message = res->success ? "Applied" : "CUDA initialization failed";
      });
  roscon_rviz_plugins::ComputePanel panel;
  panel.onInitialize();
  panel.show();
  auto wait = [&](auto predicate) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_some();
      QApplication::processEvents();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  };
  auto *apply = panel.findChild<QPushButton *>("compute_apply");
  auto *backends = panel.findChild<QComboBox *>("compute_backend");
  auto *devices = panel.findChild<QComboBox *>("compute_device");
  ASSERT_TRUE(wait([&] { return apply->isEnabled(); }));
  EXPECT_FALSE(devices->isEnabled()); // FCL cannot claim GPU execution.
  backends->setCurrentText("sdf");
  devices->setCurrentIndex(1);
  apply->click();
  ASSERT_TRUE(wait([&] { return requests == 1 && apply->isEnabled(); }));
  EXPECT_EQ(backend, "sdf");
  EXPECT_EQ(device, "cuda");
  apply->click();
  ASSERT_TRUE(wait([&] { return requests == 2 && apply->isEnabled(); }));
  EXPECT_TRUE(
      panel.findChild<QLabel *>("compute_feedback")->text().contains("CUDA initialization failed"));
  backends->setCurrentText("fcl");
  apply->click();
  ASSERT_TRUE(wait([&] { return requests == 3 && apply->isEnabled(); }));
  EXPECT_EQ(device, "cpu");
}
int main(int argc, char **argv) {
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

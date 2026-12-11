#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <chrono>
#include <memory>

using namespace std::chrono_literals;

class GazeboMotionTest : public ::testing::Test {
protected:
  void SetUp() override {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
    node_ = std::make_shared<rclcpp::Node>("gazebo_motion_tester", options);
    odom_received_ = false;
    current_x_ = 0.0;

    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        current_x_ = msg->pose.pose.position.x;
        odom_received_ = true;
      });

    cmd_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
  }

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  bool odom_received_;
  double current_x_;
};

TEST_F(GazeboMotionTest, MovesForwardByExpectedDistance) {
  auto wall_start = std::chrono::steady_clock::now();
  while ((!odom_received_ || node_->now().nanoseconds() == 0) &&
         (std::chrono::steady_clock::now() - wall_start) < 15s) {
    rclcpp::spin_some(node_);
    std::this_thread::sleep_for(50ms);
  }
  ASSERT_TRUE(odom_received_) << "No /odom messages received";
  ASSERT_GT(node_->now().nanoseconds(), 0) << "No /clock messages received";

  double x_init = current_x_;
  rclcpp::Time sim_start = node_->now();
  rclcpp::Duration target_duration = rclcpp::Duration::from_seconds(3.0);

  geometry_msgs::msg::TwistStamped cmd;
  cmd.twist.linear.x = 0.2;

  while ((node_->now() - sim_start) < target_duration) {
    cmd.header.stamp = node_->now();
    cmd_pub_->publish(cmd);
    rclcpp::spin_some(node_);
    std::this_thread::sleep_for(20ms);
  }

  cmd.twist.linear.x = 0.0;
  for (int i = 0; i < 15; ++i) {
    cmd.header.stamp = node_->now();
    cmd_pub_->publish(cmd);
    rclcpp::spin_some(node_);
    std::this_thread::sleep_for(30ms);
  }

  double x_new = current_x_;
  EXPECT_NEAR(x_new, x_init + 0.6, 0.08);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int res = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return res;
}

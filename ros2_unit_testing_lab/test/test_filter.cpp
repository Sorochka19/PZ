#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <chrono>
#include "ros2_unit_testing_lab/low_pass_filter.hpp"

class LowPassFilterFixture : public ::testing::Test {
protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<LowPassFilterNode>(0.5);
    tester_node_ = std::make_shared<rclcpp::Node>("filter_test_listener");
    received_ = false;
    last_msg_ = 0.0;
    sub_ = tester_node_->create_subscription<std_msgs::msg::Float64>(
      "/filtered_signal", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        last_msg_ = msg->data;
        received_ = true;
      });
  }

  void TearDown() override {
    sub_.reset();
    tester_node_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  std::shared_ptr<LowPassFilterNode> node_;
  std::shared_ptr<rclcpp::Node> tester_node_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_;
  bool received_;
  double last_msg_;
};

TEST(LowPassFilterBasicTest, SmoothsStepChange) {
  rclcpp::init(0, nullptr);
  {
    auto filter = std::make_shared<LowPassFilterNode>(0.5);
    EXPECT_NEAR(filter->filterSample(10.0), 10.0, 1e-6);
    EXPECT_NEAR(filter->filterSample(20.0), 15.0, 1e-6);
    EXPECT_NEAR(filter->filterSample(20.0), 17.5, 1e-6);
  }
  rclcpp::shutdown();
}

TEST_F(LowPassFilterFixture, FiltersArrayAndPublishesTopic) {
  std::vector<double> input = {10.0, 20.0, 30.0};
  auto out = node_->filterArray(input);
  ASSERT_EQ(out.size(), 3u);
  EXPECT_NEAR(out[0], 10.0, 1e-6);
  EXPECT_NEAR(out[1], 15.0, 1e-6);
  EXPECT_NEAR(out[2], 22.5, 1e-6);

  node_->publishFiltered(30.0);
  for (int i = 0; i < 20 && !received_; ++i) {
    rclcpp::spin_some(tester_node_);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_TRUE(received_);
  EXPECT_NEAR(last_msg_, 26.25, 1e-6);
}

TEST_F(LowPassFilterFixture, DeathOnEmptyOrNanInput) {
  std::vector<double> empty_vec;
  EXPECT_DEATH({
    node_->filterArray(empty_vec);
  }, "");

  double nan_val = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DEATH({
    node_->filterSample(nan_val);
  }, "");
}

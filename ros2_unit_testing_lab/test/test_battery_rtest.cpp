#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <cstdlib>
#include <exception>
#include <iostream>
#include "ros2_unit_testing_lab/battery_monitor.hpp"

using ::testing::_;
using ::testing::StrictMock;

class MockHardwareLogger : public IHardwareLogger {
public:
  MOCK_METHOD(void, logCriticalFault, (const std::string& reason, float voltage), (override));
  MOCK_METHOD(void, setStatusLed, (int color_code), (override));
};

class BatteryMonitorTest : public ::testing::Test {
protected:
  void SetUp() override {
    mock_hw_ = std::make_shared<StrictMock<MockHardwareLogger>>();
    node_ = std::make_shared<BatteryMonitorNode>(mock_hw_);

    sub_ = rtest::findSubscription<std_msgs::msg::Float32>(node_, "/battery_voltage");
    pub_ = rtest::findPublisher<std_msgs::msg::Bool>(node_, "/emergency_stop");
    srv_ = rtest::findService<std_srvs::srv::Trigger>(node_, "/reset_fault");
    timers_ = rtest::findTimers(node_);

    ASSERT_NE(sub_, nullptr);
    ASSERT_NE(pub_, nullptr);
    ASSERT_NE(srv_, nullptr);
    ASSERT_EQ(timers_.size(), 1u);
  }

  std::shared_ptr<StrictMock<MockHardwareLogger>> mock_hw_;
  std::shared_ptr<BatteryMonitorNode> node_;
  std::shared_ptr<rclcpp::Subscription<std_msgs::msg::Float32>> sub_;
  std::shared_ptr<rtest::PublisherMock<std_msgs::msg::Bool>> pub_;
  std::shared_ptr<rtest::ServiceMock<std_srvs::srv::Trigger>> srv_;
  std::vector<std::shared_ptr<rclcpp::TimerBase>> timers_;
};

TEST_F(BatteryMonitorTest, NormalOperationMode) {
  EXPECT_CALL(*mock_hw_, setStatusLed(GREEN)).Times(1);
  EXPECT_CALL(*pub_, publish(_)).Times(0);

  std_msgs::msg::Float32 msg;
  msg.data = 12.4f;
  sub_->handle_message(msg);
}

TEST_F(BatteryMonitorTest, UnderVoltageProtection) {
  EXPECT_CALL(*mock_hw_, logCriticalFault("UNDER_VOLTAGE", 9.8f)).Times(1);
  EXPECT_CALL(*mock_hw_, setStatusLed(RED)).Times(1);

  std_msgs::msg::Bool expected_stop;
  expected_stop.data = true;
  EXPECT_CALL(*pub_, publish(expected_stop)).Times(1);

  std_msgs::msg::Float32 msg;
  msg.data = 9.8f;
  sub_->handle_message(msg);
}

TEST_F(BatteryMonitorTest, WatchdogTimeoutTriggersFault) {
  EXPECT_CALL(*mock_hw_, logCriticalFault("SENSOR_TIMEOUT", 0.0f)).Times(1);
  EXPECT_CALL(*mock_hw_, setStatusLed(RED)).Times(1);

  std_msgs::msg::Bool expected_stop;
  expected_stop.data = true;
  EXPECT_CALL(*pub_, publish(expected_stop)).Times(1);

  timers_[0]->execute_callback(nullptr);
  timers_[0]->execute_callback(nullptr);
  timers_[0]->execute_callback(nullptr);
}

TEST_F(BatteryMonitorTest, ResetFaultServiceClearsError) {
  EXPECT_CALL(*mock_hw_, logCriticalFault("UNDER_VOLTAGE", 9.8f)).Times(1);
  EXPECT_CALL(*mock_hw_, setStatusLed(RED)).Times(1);
  std_msgs::msg::Bool stop_true;
  stop_true.data = true;
  EXPECT_CALL(*pub_, publish(stop_true)).Times(1);

  std_msgs::msg::Float32 low_msg;
  low_msg.data = 9.8f;
  sub_->handle_message(low_msg);

  std_msgs::msg::Float32 ok_msg;
  ok_msg.data = 12.0f;
  sub_->handle_message(ok_msg);

  EXPECT_CALL(*mock_hw_, setStatusLed(GREEN)).Times(1);
  std_msgs::msg::Bool stop_false;
  stop_false.data = false;
  EXPECT_CALL(*pub_, publish(stop_false)).Times(1);

  auto req_header = std::make_shared<rmw_request_id_t>();
  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  srv_->handle_request(req_header, req);
}

int main(int argc, char **argv) {
  int result = EXIT_FAILURE;
  try {
    testing::InitGoogleMock(&argc, argv);
    rclcpp::init(argc, argv);
    result = RUN_ALL_TESTS();
  } catch (const std::exception &e) {
    std::cerr << "Exception: " << e.what() << "\n";
  } catch (...) {
    std::cerr << "Unknown exception\n";
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}

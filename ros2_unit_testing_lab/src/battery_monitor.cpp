#include "ros2_unit_testing_lab/battery_monitor.hpp"
#include <chrono>

using namespace std::chrono_literals;

BatteryMonitorNode::BatteryMonitorNode(std::shared_ptr<IHardwareLogger> hw_logger)
: Node("battery_monitor_node"),
  hw_logger_(std::move(hw_logger)),
  last_voltage_(0.0f),
  missed_ticks_(0),
  fault_state_(false) {
  voltage_sub_ = this->create_subscription<std_msgs::msg::Float32>(
    "/battery_voltage", 10,
    std::bind(&BatteryMonitorNode::voltageCallback, this, std::placeholders::_1));

  estop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/emergency_stop", 10);

  watchdog_timer_ = this->create_wall_timer(
    1s, std::bind(&BatteryMonitorNode::watchdogCallback, this));

  reset_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/reset_fault",
    std::bind(&BatteryMonitorNode::resetFaultCallback, this,
              std::placeholders::_1, std::placeholders::_2));
}

void BatteryMonitorNode::voltageCallback(const std_msgs::msg::Float32::SharedPtr msg) {
  last_voltage_ = msg->data;
  missed_ticks_ = 0;

  if (last_voltage_ < 10.5f) {
    if (!fault_state_) {
      fault_state_ = true;
      hw_logger_->logCriticalFault("UNDER_VOLTAGE", last_voltage_);
      hw_logger_->setStatusLed(RED);
    }
    std_msgs::msg::Bool stop_msg;
    stop_msg.data = true;
    estop_pub_->publish(stop_msg);
  } else if (!fault_state_) {
    hw_logger_->setStatusLed(GREEN);
  }
}

void BatteryMonitorNode::watchdogCallback() {
  missed_ticks_++;
  if (missed_ticks_ >= 3 && !fault_state_) {
    fault_state_ = true;
    hw_logger_->logCriticalFault("SENSOR_TIMEOUT", 0.0f);
    hw_logger_->setStatusLed(RED);
    std_msgs::msg::Bool stop_msg;
    stop_msg.data = true;
    estop_pub_->publish(stop_msg);
  }
}

void BatteryMonitorNode::resetFaultCallback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
  (void)request;
  if (last_voltage_ >= 10.5f) {
    fault_state_ = false;
    missed_ticks_ = 0;
    hw_logger_->setStatusLed(GREEN);
    std_msgs::msg::Bool stop_msg;
    stop_msg.data = false;
    estop_pub_->publish(stop_msg);
    response->success = true;
    response->message = "Fault cleared";
  } else {
    response->success = false;
    response->message = "Voltage still too low";
  }
}

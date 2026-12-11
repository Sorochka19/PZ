#ifndef BATTERY_MONITOR_HPP
#define BATTERY_MONITOR_HPP

#include <string>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

enum LedColor {
  GREEN = 1,
  YELLOW = 2,
  RED = 3
};

class IHardwareLogger {
public:
  virtual ~IHardwareLogger() = default;
  virtual void logCriticalFault(const std::string &reason, float voltage) = 0;
  virtual void setStatusLed(int color_code) = 0;
};

class BatteryMonitorNode : public rclcpp::Node {
public:
  explicit BatteryMonitorNode(std::shared_ptr<IHardwareLogger> hw_logger);

private:
  void voltageCallback(const std_msgs::msg::Float32::SharedPtr msg);
  void watchdogCallback();
  void resetFaultCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  std::shared_ptr<IHardwareLogger> hw_logger_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr voltage_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;

  float last_voltage_;
  int missed_ticks_;
  bool fault_state_;
};

#endif

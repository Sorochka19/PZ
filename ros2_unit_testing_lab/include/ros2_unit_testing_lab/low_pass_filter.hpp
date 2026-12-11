#ifndef LOW_PASS_FILTER_HPP
#define LOW_PASS_FILTER_HPP

#include <vector>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

class LowPassFilterNode : public rclcpp::Node {
public:
  explicit LowPassFilterNode(double alpha = 0.5);

  double filterSample(double input);
  std::vector<double> filterArray(const std::vector<double> &samples);
  void publishFiltered(double input);

private:
  double alpha_;
  double prev_output_;
  bool initialized_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_;
};

#endif

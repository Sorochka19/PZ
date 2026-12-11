#include "ros2_unit_testing_lab/low_pass_filter.hpp"
#include <cmath>
#include <cstdlib>
#include <stdexcept>

LowPassFilterNode::LowPassFilterNode(double alpha)
: Node("low_pass_filter_node"), alpha_(alpha), prev_output_(0.0), initialized_(false) {
  if (alpha_ <= 0.0 || alpha_ > 1.0 || std::isnan(alpha_)) {
    std::abort();
  }
  pub_ = this->create_publisher<std_msgs::msg::Float64>("/filtered_signal", 10);
}

double LowPassFilterNode::filterSample(double input) {
  if (std::isnan(input) || std::isinf(input)) {
    std::abort();
  }
  if (!initialized_) {
    prev_output_ = input;
    initialized_ = true;
    return prev_output_;
  }
  prev_output_ = alpha_ * input + (1.0 - alpha_) * prev_output_;
  return prev_output_;
}

std::vector<double> LowPassFilterNode::filterArray(const std::vector<double> &samples) {
  if (samples.empty()) {
    std::abort();
  }
  std::vector<double> result;
  result.reserve(samples.size());
  for (double val : samples) {
    result.push_back(filterSample(val));
  }
  return result;
}

void LowPassFilterNode::publishFiltered(double input) {
  std_msgs::msg::Float64 msg;
  msg.data = filterSample(input);
  pub_->publish(msg);
}

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <deque>
#include <algorithm>
#include <cmath>

using namespace std::chrono_literals;

class PControllerSim : public rclcpp::Node {
public:
    PControllerSim() : Node("p_controller_sim") {
        this->declare_parameter("kp", 5.0);
        this->declare_parameter("dt", 0.05);
        this->declare_parameter("amax", 0.5);
        this->declare_parameter("x_target", 0.05);
        this->declare_parameter("t_act", 0.10);
        this->declare_parameter("t_fb", 0.05);
        this->declare_parameter("use_predictor", false);

        kp_ = this->get_parameter("kp").as_double();
        dt_ = this->get_parameter("dt").as_double();
        amax_ = this->get_parameter("amax").as_double();
        x_target_ = this->get_parameter("x_target").as_double();
        t_act_ = this->get_parameter("t_act").as_double();
        t_fb_ = this->get_parameter("t_fb").as_double();
        use_predictor_ = this->get_parameter("use_predictor").as_bool();

        act_delay_steps_ = static_cast<size_t>(std::round(t_act_ / dt_));
        fb_delay_steps_ = static_cast<size_t>(std::round(t_fb_ / dt_));

        act_queue_.assign(act_delay_steps_ + 1, 0.0);
        state_history_.assign(fb_delay_steps_ + 1, {0.0, 0.0});

        pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("sim_state", 10);
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(std::round(dt_ * 1000.0))),
            std::bind(&PControllerSim::step, this));
    }

private:
    struct Sample {
        double x;
        double v;
    };

    void step() {
        double x_meas = state_history_.front().x;
        double v_meas = state_history_.front().v;
        double t_loop = t_act_ + t_fb_;

        double e = use_predictor_
            ? (x_target_ - (x_meas + v_meas * t_loop))
            : (x_target_ - x_meas);

        double u_cmd = kp_ * e;
        act_queue_.push_back(u_cmd);
        double u_applied = act_queue_.front();
        act_queue_.pop_front();

        double accel = std::clamp(u_applied, -amax_, amax_);
        v_ += accel * dt_;
        x_ += v_ * dt_;

        state_history_.push_back({x_, v_});
        state_history_.pop_front();

        sim_time_ += dt_;
        std_msgs::msg::Float64MultiArray msg;
        msg.data = {sim_time_, x_, v_, x_meas, v_meas, u_applied};
        pub_->publish(msg);
    }

    double kp_, dt_, amax_, x_target_, t_act_, t_fb_;
    bool use_predictor_;
    size_t act_delay_steps_, fb_delay_steps_;
    double x_{0.0}, v_{0.0}, sim_time_{0.0};
    std::deque<double> act_queue_;
    std::deque<Sample> state_history_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PControllerSim>());
    rclcpp::shutdown();
    return 0;
}

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

using Twist = geometry_msgs::msg::Twist;
using Steady = std::chrono::steady_clock;

class CommandFilter final : public rclcpp::Node {
  double radius_, timeout_, turning_speed_;
  int direction_ = 0;
  int64_t last_motion_ = 0;
  std::optional<Steady::time_point> last_command_;
  rclcpp::Publisher<Twist>::SharedPtr pub_;
  rclcpp::Subscription<Twist>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  void filter(const Twist &cmd) {
    last_command_ = Steady::now();
    Twist out;
    if (!std::isfinite(cmd.linear.x) || !std::isfinite(cmd.angular.z)) {
      pub_->publish(out);
      return;
    }
    const double speed = std::clamp(cmd.linear.x, -.8, .8);
    const int direction = (speed > 0) - (speed < 0);
    if (direction) {
      // At 0.8 m/s and 0.6 m/s² braking takes 1.33 s. Allow 1.5 s before reversal.
      const int64_t stamp = now().nanoseconds();
      const auto elapsed = stamp - last_motion_;
      if (direction_ && direction != direction_ && elapsed >= 0 && elapsed < 1500000000) {
        pub_->publish(out);
        return;
      }
      direction_ = direction;
      last_motion_ = stamp;
    }
    out.linear.x = speed;
    const double limit = std::abs(speed)/radius_;
    if (std::abs(speed) >= turning_speed_)
      out.angular.z = std::clamp(cmd.angular.z, -limit, limit);
    pub_->publish(out);
  }

 public:
  CommandFilter() : Node("ackermann_cmd_filter") {
    radius_ = declare_parameter("minimum_turning_radius", 1.51);
    timeout_ = declare_parameter("command_timeout", .5);
    turning_speed_ = declare_parameter("minimum_turning_speed", .05);
    if (!std::isfinite(radius_) || !std::isfinite(timeout_) || !std::isfinite(turning_speed_) ||
        radius_ <= 0 || timeout_ <= 0 || turning_speed_ < 0)
      throw std::invalid_argument("Invalid command filter limits");
    pub_ = create_publisher<Twist>("/cmd_vel_safe", 10);
    sub_ = create_subscription<Twist>("/cmd_vel", 10, [this](const Twist &c){ filter(c); });
    // Stop even when the ROS simulation clock is paused.
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
      if (last_command_ && std::chrono::duration<double>(Steady::now()-*last_command_).count() > timeout_) {
        pub_->publish(Twist{});
        last_command_.reset();
      }
    });
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<CommandFilter>());
  rclcpp::shutdown();
}

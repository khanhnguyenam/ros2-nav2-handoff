// Evaluation only: copy world truth with the WORLD message timestamp.
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <ignition/transport/Node.hh>
#include <ignition/msgs/pose_v.pb.h>

class GroundTruth : public rclcpp::Node {
public:
  GroundTruth() : Node("gazebo_ground_truth") {
    min_period_ = declare_parameter<double>("min_period_s", 0.0);
    model_ = declare_parameter<std::string>("model", "legged_robot");
    auto topic = declare_parameter<std::string>("gazebo_topic", "/world/cylinder_test/pose/info");
    pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/benchmark/ground_truth", 100);
    if (!transport_.Subscribe(topic, &GroundTruth::receive, this))
      throw std::runtime_error("Cannot subscribe to Gazebo world pose");
  }
private:
  void receive(const ignition::msgs::Pose_V &msg) {
    if (!msg.has_header() || !msg.header().has_stamp()) return;
    double stamp = msg.header().stamp().sec() + msg.header().stamp().nsec() * 1e-9;
    if (stamp >= last_stamp_ && stamp - last_stamp_ < min_period_) return;
    for (const auto &p : msg.pose()) {
      if (p.name() != model_) continue;
      geometry_msgs::msg::PoseStamped out;
      out.header.frame_id = "world";
      out.header.stamp.sec = msg.header().stamp().sec();
      out.header.stamp.nanosec = msg.header().stamp().nsec();
      out.pose.position.x = p.position().x(); out.pose.position.y = p.position().y();
      out.pose.position.z = p.position().z();
      out.pose.orientation.x = p.orientation().x(); out.pose.orientation.y = p.orientation().y();
      out.pose.orientation.z = p.orientation().z(); out.pose.orientation.w = p.orientation().w();
      pub_->publish(out);
      last_stamp_ = stamp;
    }
  }
  double min_period_ = 0.0, last_stamp_ = -1.0;
  std::string model_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
  ignition::transport::Node transport_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundTruth>());
  rclcpp::shutdown();
}

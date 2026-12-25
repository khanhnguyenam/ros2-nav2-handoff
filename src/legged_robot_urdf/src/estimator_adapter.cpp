// Convert upstream poses to rear-axle odometry and planar TF.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/transform_broadcaster.h>

using Odom = nav_msgs::msg::Odometry;
using Cloud = sensor_msgs::msg::PointCloud2;
using namespace std::chrono_literals;

class Adapter final : public rclcpp::Node {
  using Time = std::chrono::steady_clock;
  struct Pending { Odom::UniquePtr msg; Time::time_point received; };
  std::map<int64_t, Pending> pending_;
  std::map<int64_t, int64_t> ends_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<Odom>::SharedPtr pub_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp::Subscription<Cloud>::SharedPtr points_;
  rclcpp::TimerBase::SharedPtr timer_;
  tf2::Vector3 offset_, velocity_;
  std::optional<tf2::Transform> origin_inverse_, previous_;
  int64_t last_ = 0;
  bool predict_;
  Odom::UniquePtr sample_;
  double yaw_ = 0;

  void cloud(const Cloud &c) {
    auto field = std::find_if(c.fields.begin(), c.fields.end(),
                             [](const auto &f) { return f.name == "time"; });
    if (field == c.fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        !c.width || !c.height || size_t(field->offset)+4 > c.point_step ||
        size_t(c.width)*c.point_step > c.row_step || size_t(c.height)*c.row_step > c.data.size()) return;
    float duration = 0;
    for (size_t y = 0; y < c.height; ++y) {
      auto ptr = c.data.data() + y*c.row_step + field->offset;
      for (size_t x = 0; x < c.width; ++x) {
        float t;
        std::memcpy(&t, ptr + x*c.point_step, sizeof(t));
        if (c.is_bigendian != (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)) {
          auto bytes = reinterpret_cast<unsigned char*>(&t);
          std::reverse(bytes, bytes+4);
        }
        if (std::isfinite(t)) duration = std::max(duration, t);
      }
    }
    if (duration > 1) return;
    const auto key = rclcpp::Time(c.header.stamp).nanoseconds();
    ends_[key] = key + std::llround(duration*1e9);
    if (ends_.size() > 1000) ends_.erase(ends_.begin());
    flush();
  }

  void flush() {
    while (!pending_.empty()) {
      auto it = pending_.begin();
      auto end = ends_.find(it->first);
      if (end != ends_.end()) {
        it->second.msg->header.stamp = rclcpp::Time(end->second);
        convert(std::move(it->second.msg));
        ends_.erase(end);
      } else if (Time::now()-it->second.received < 2s) {
        return;
      } else {
        RCLCPP_WARN(get_logger(), "Missing scan end time, dropping odometry");
      }
      pending_.erase(it);
    }
  }

  void convert(Odom::UniquePtr m) {
    const int64_t stamp = rclcpp::Time(m->header.stamp).nanoseconds();
    if (previous_ && stamp <= last_) return;
    auto &pose = m->pose.pose;
    auto &q = pose.orientation;
    auto &p = pose.position;
    tf2::Quaternion rot(q.x,q.y,q.z,q.w);
    if (!(rot.length2() > 1e-12)) return;
    tf2::Transform axle(rot.normalized(), tf2::Vector3(p.x,p.y,p.z));
    axle.setOrigin(axle * offset_);
    if (!origin_inverse_) origin_inverse_ = axle.inverse();
    const auto relative = *origin_inverse_ * axle;
    const auto &basis = relative.getBasis();
    yaw_ = std::atan2(basis[1][0], basis[0][0]);
    const double dt = (stamp-last_)*1e-9;
    if (previous_) {
      velocity_ = (relative.getOrigin()-previous_->getOrigin())/dt;
      const auto v = basis.transpose()*velocity_;
      auto delta = previous_->getRotation().inverse()*relative.getRotation();
      if (delta.w()<0) delta *= -1.0;
      const auto w = delta.getAxis()*(delta.getAngleShortestPath()/dt);
      auto &twist = m->twist.twist;
      twist.linear.x=v.x(); twist.linear.y=v.y(); twist.linear.z=v.z();
      twist.angular.x=w.x(); twist.angular.y=w.y(); twist.angular.z=w.z();
    }
    m->header.frame_id = "odom";
    m->child_frame_id = "rear_axle";
    if (predict_) {
      if (previous_ && dt <= .45) sample_ = std::move(m);
      else sample_.reset();
    } else {
      send(*m, relative.getOrigin(), yaw_);
    }
    previous_ = relative;
    last_ = stamp;
  }

  void send(Odom &msg, const tf2::Vector3 &pos, double yaw) {
    auto &pose = msg.pose.pose;
    pose.position.x=pos.x(); pose.position.y=pos.y(); pose.position.z=0;
    pose.orientation.x=pose.orientation.y=0;
    pose.orientation.z=std::sin(.5*yaw); pose.orientation.w=std::cos(.5*yaw);
    geometry_msgs::msg::TransformStamped t;
    t.header = msg.header;
    t.child_frame_id = msg.child_frame_id;
    t.transform.translation.x=pos.x(); t.transform.translation.y=pos.y();
    t.transform.rotation=pose.orientation;
    pub_->publish(msg);
    broadcaster_.sendTransform(t);
  }

 public:
  Adapter() : Node("estimator_adapter"), broadcaster_(*this) {
    const auto body = declare_parameter<std::vector<double>>("body_offset", {0.,0.,0.});
    offset_ = tf2::Vector3(-.3395-body.at(0), -body.at(1), -.7969-body.at(2));
    predict_ = declare_parameter("predict_mapping", false);
    pub_ = create_publisher<Odom>("/odometry/filtered", 20);
    if (declare_parameter("stamp_at_scan_end", false)) {
      points_ = create_subscription<Cloud>("/benchmark/points", rclcpp::SensorDataQoS(),
          [this](const Cloud &c) { cloud(c); });
      timer_ = create_wall_timer(100ms, [this] { flush(); });
    } else if (predict_) {
      timer_ = create_wall_timer(50ms, [this] {
        if (!sample_) return;
        const auto time = now();
        const double age = (time.nanoseconds()-last_)*1e-9;
        if (age < 0 || age > .6) return;
        sample_->header.stamp = time;
        send(*sample_, previous_->getOrigin()+velocity_*age,
             yaw_+age*sample_->twist.twist.angular.z);
      });
    }
    odom_ = create_subscription<Odom>(
        declare_parameter("input_topic", "/benchmark/upstream_odom"),
        rclcpp::SensorDataQoS(), [this](Odom::UniquePtr m) {
          if (!points_) return convert(std::move(m));
          const auto key = rclcpp::Time(m->header.stamp).nanoseconds();
          pending_[key] = {std::move(m), Time::now()};
          flush();
        });
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Adapter>());
  rclcpp::shutdown();
}

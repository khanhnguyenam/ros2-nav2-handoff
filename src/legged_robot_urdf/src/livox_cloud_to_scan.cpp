#include "cloud_xyz.hpp"
#include <deque>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>

using lidar::Cloud;
using Imu = sensor_msgs::msg::Imu;
using Scan = sensor_msgs::msg::LaserScan;
using Frame = geometry_msgs::msg::TransformStamped;

class Projection final : public rclcpp::Node {
  struct Attitude { int64_t stamp; tf2::Matrix3x3 tilt; };
  std::deque<Attitude> history_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Subscription<Imu>::SharedPtr imu_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_;
  rclcpp::Publisher<Cloud>::SharedPtr filtered_;
  rclcpp::Publisher<Scan>::SharedPtr scans_;

  template<class Q>
  static tf2::Quaternion quat(const Q &q) { return {q.x,q.y,q.z,q.w}; }

  tf2::Transform sensor(const std::string &frame) {
    const auto t = buffer_.lookupTransform("base_link", frame, tf2::TimePointZero).transform;
    const auto &p = t.translation;
    return tf2::Transform(quat(t.rotation), tf2::Vector3(p.x,p.y,p.z));
  }

  void attitude(const Imu &m) {
    auto q = quat(m.orientation);
    if (m.orientation_covariance[0] < 0 || !std::isfinite(q.length2()) || q.length2() < .81) return;
    try {
      q = q.normalized() * sensor(m.header.frame_id).getRotation().inverse();
    } catch (const tf2::TransformException &) { return; }
    const tf2::Matrix3x3 r(q);
    tf2::Quaternion heading;
    heading.setRPY(0,0,-std::atan2(r[1][0],r[0][0]));
    const auto tilt = heading*q;
    const int64_t stamp = rclcpp::Time(m.header.stamp).nanoseconds();
    if (!history_.empty() && stamp < history_.back().stamp) history_.clear();
    history_.push_back({stamp, tf2::Matrix3x3(tilt)});
    if (history_.size() > 600) history_.pop_front();

    Frame body, axle;
    body.header.stamp = axle.header.stamp = m.header.stamp;
    body.header.frame_id = axle.child_frame_id = "base_footprint";
    body.child_frame_id = "base_link";
    body.transform.translation.z = get_parameter("body_height").as_double();
    auto &rot = body.transform.rotation;
    rot.x=tilt.x(); rot.y=tilt.y(); rot.z=tilt.z(); rot.w=tilt.w();
    const auto a = get_parameter("rear_axle_offset").as_double_array();
    if (a.size() != 3) return;
    const auto rear = history_.back().tilt * tf2::Vector3(a[0],a[1],a[2]);
    axle.header.frame_id = "rear_axle";
    axle.transform.translation.x = -rear.x();
    axle.transform.translation.y = -rear.y();
    axle.transform.rotation.w = 1;
    tf_.sendTransform(std::vector<Frame>{body,axle});
  }

  const Attitude *nearest(int64_t t) const {
    auto it = std::lower_bound(history_.begin(), history_.end(), t,
        [](const Attitude &a, int64_t stamp) { return a.stamp < stamp; });
    if (it != history_.begin() && (it == history_.end() ||
        t-std::prev(it)->stamp <= it->stamp-t)) --it;
    return it != history_.end() && std::abs(it->stamp-t) <= 50000000 ? &*it : nullptr;
  }

  void project(const Cloud &c) {
    const bool level = get_parameter("level_scan").as_bool();
    const bool self = get_parameter("self_filter").as_bool();
    const auto bounds = get_parameter("body_bounds").as_double_array();
    const auto *a = level ? nearest(rclcpp::Time(c.header.stamp).nanoseconds()) : nullptr;
    const bool can_scan = !level || a;
    const bool publish_cloud = filtered_->get_subscription_count() != 0;
    if ((!can_scan && !publish_cloud) || bounds.size()!=6) return;
    tf2::Transform mount;
    try {
      if (self || level) mount = sensor(c.header.frame_id);
    } catch (const tf2::TransformException &) { return; }

    Scan scan;
    scan.header = c.header;
    tf2::Matrix3x3 rotation;
    Frame stabilized;
    if (a) {
      rotation = a->tilt * mount.getBasis();
      auto origin = a->tilt * mount.getOrigin();
      stabilized.header = c.header;
      stabilized.header.frame_id = "base_footprint";
      stabilized.child_frame_id = scan.header.frame_id = "livox_stabilized";
      auto &t = stabilized.transform.translation;
      t.x=origin.x(); t.y=origin.y();
      t.z=origin.z()+get_parameter("body_height").as_double();
      stabilized.transform.rotation.w=1;
    }
    const double low=get_parameter("min_height").as_double();
    const double high=get_parameter("max_height").as_double();
    const double inc=get_parameter("angle_increment").as_double();
    const double near=get_parameter("range_min").as_double();
    const double far=get_parameter("range_max").as_double();
    if (!(inc>0 && std::isfinite(inc) && 2*M_PI/inc <= 1000000 &&
          near>=0 && far>=near && low<=high)) return;
    const size_t bins = std::ceil(2*M_PI/inc);
    scan.angle_min=-M_PI;
    scan.angle_max=-M_PI+(bins-1)*inc;
    scan.angle_increment=inc;
    scan.scan_time=get_parameter("scan_time").as_double();
    scan.range_min=near;
    scan.range_max=far;
    scan.ranges.assign(bins,std::numeric_limits<float>::infinity());

    Cloud out;
    if (publish_cloud) {
      out.header=c.header;
      out.fields=c.fields;
      out.point_step=c.point_step;
      out.is_bigendian=c.is_bigendian;
      out.height=1;
      out.is_dense=true;
      out.data.reserve(c.data.size());
    }
    const bool valid = lidar::visit_xyz(c,[&](const uint8_t *raw,float x,float y,float z) {
      tf2::Vector3 p(x,y,z);
      if (self) {
        const auto b = mount*p;
        if (b.x()>=bounds[0] && b.x()<=bounds[1] && b.y()>=bounds[2] &&
            b.y()<=bounds[3] && b.z()>=bounds[4] && b.z()<=bounds[5]) return;
      }
      if (publish_cloud) out.data.insert(out.data.end(),raw,raw+c.point_step);
      if (!can_scan) return;
      if (a) {
        p = rotation*p;
        p.setZ(p.z()+stabilized.transform.translation.z);
      }
      if (p.z()<low || p.z()>high) return;
      const double d2=p.x()*p.x()+p.y()*p.y();
      if (d2<near*near || d2>far*far) return;
      const size_t bin=(std::atan2(p.y(),p.x())+M_PI)/inc;
      if (bin<bins) scan.ranges[bin]=std::min(scan.ranges[bin],float(std::sqrt(d2)));
    });
    if (!valid) return;
    if (publish_cloud) {
      out.width=out.data.size()/out.point_step;
      out.row_step=out.data.size();
      filtered_->publish(out);
    }
    if (!can_scan) return;
    if (a) tf_.sendTransform(stabilized);
    scans_->publish(scan);
  }

 public:
  Projection() : Node("livox_cloud_to_scan"), buffer_(get_clock()),
      listener_(buffer_,this,false), tf_(*this) {
    declare_parameter("min_height",-.30);
    declare_parameter("max_height",.30);
    declare_parameter("range_min",.10);
    declare_parameter("range_max",12.);
    declare_parameter("angle_increment",.005);
    declare_parameter("scan_time",.10);
    declare_parameter("body_height",.93);
    declare_parameter("self_filter",false);
    declare_parameter("level_scan",false);
    declare_parameter<std::vector<double>>("rear_axle_offset",{-.3395,0.,-.7969});
    declare_parameter<std::vector<double>>("body_bounds",{-.78,.77,-.50,.50,-.90,.09});
    const auto qos=rclcpp::SensorDataQoS();
    filtered_=create_publisher<Cloud>("/livox/points_filtered",qos);
    scans_=create_publisher<Scan>("/scan",qos);
    imu_=create_subscription<Imu>("/imu/data",qos,[this](const Imu &m){attitude(m);});
    cloud_=create_subscription<Cloud>("/livox/points",5,[this](const Cloud &c){project(c);});
  }
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<Projection>());
  rclcpp::shutdown();
}

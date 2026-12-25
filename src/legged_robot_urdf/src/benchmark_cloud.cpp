// Simulated sweep: negative azimuth at the first stamp, positive at the next.
#include "cloud_xyz.hpp"
#include <rclcpp/rclcpp.hpp>

using lidar::Cloud;
using lidar::Field;

class Sweep final : public rclcpp::Node {
  Cloud::ConstSharedPtr previous_;
  rclcpp::Publisher<Cloud>::SharedPtr pub_;
  rclcpp::Subscription<Cloud>::SharedPtr sub_;
  Cloud output_;

  template<class T>
  static void store(uint8_t *dst, T value) {
    std::memcpy(dst, &value, sizeof(value));
    if (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__) std::reverse(dst, dst+sizeof(value));
  }

  bool append(const Cloud &c, bool first, float dt) {
    const size_t start = output_.data.size();
    auto &bytes = output_.data;
    const bool valid = lidar::visit_xyz(c,[&](const uint8_t *,float x,float y,float z) {
      // atan2(-0, negative x) is -pi, while atan2(-0, positive x) is -0.
      if (first != (y < 0 || (y == 0 && std::signbit(y) && std::signbit(x)))) return;
      const float angle = std::atan2(z,std::hypot(x,y));
      const float ring = std::nearbyint((angle+.12217305f)/1.02974426f*15.f);
      const auto offset = bytes.size();
      bytes.resize(offset+24,0);
      auto *p = bytes.data()+offset;
      store(p,x); store(p+4,y); store(p+8,z);
      store(p+16,static_cast<uint16_t>(std::clamp(ring,0.f,15.f)));
      store(p+20,dt);
    });
    return valid && bytes.size() != start;
  }

  void receive(Cloud::ConstSharedPtr msg) {
    auto old = std::exchange(previous_,msg);
    if (!old) return;
    const auto dt = (rclcpp::Time(msg->header.stamp)-rclcpp::Time(old->header.stamp)).nanoseconds();
    if (dt<=0 || dt>=500000000) return;
    output_.data.clear();
    if (!append(*old,true,0.f) || !append(*msg,false,dt*1e-9)) return;
    output_.header=old->header;
    output_.row_step=output_.data.size();
    output_.width=output_.row_step/output_.point_step;
    pub_->publish(output_);
  }

 public:
  Sweep() : Node("benchmark_cloud") {
    output_.height=1;
    output_.point_step=24;
    output_.is_dense=true;
    for (const char *name : {"x","y","z","intensity","ring","time"}) {
      Field field;
      field.name=name;
      field.offset=4*output_.fields.size();
      field.datatype=field.name=="ring" ? Field::UINT16 : Field::FLOAT32;
      field.count=1;
      output_.fields.push_back(field);
    }
    pub_=create_publisher<Cloud>("/benchmark/points",5);
    sub_=create_subscription<Cloud>("/livox/points",rclcpp::SensorDataQoS(),
        [this](Cloud::ConstSharedPtr msg){ receive(msg); });
  }
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<Sweep>());
  rclcpp::shutdown();
}

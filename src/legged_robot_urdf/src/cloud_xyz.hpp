#pragma once
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace lidar {
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;

// Validate the layout once per packet. Row padding and unaligned XYZ are legal.
template<class Visit>
bool visit_xyz(const Cloud &c, Visit visit) {
  if (!c.width || !c.height || size_t(c.width)*c.point_step > c.row_step ||
      size_t(c.height)*c.row_step > c.data.size() ||
      size_t(c.width)*c.height*c.point_step > std::numeric_limits<uint32_t>::max())
    return false;
  uint32_t offsets[3];
  for (size_t i = 0; i < 3; ++i) {
    auto it = std::find_if(c.fields.begin(), c.fields.end(), [i](const auto &f) {
      return f.name.size() == 1 && f.name[0] == "xyz"[i];
    });
    if (it == c.fields.end() || it->datatype != Field::FLOAT32 ||
        size_t(it->offset)+4 > c.point_step) return false;
    offsets[i] = it->offset;
  }
  const bool swap = c.is_bigendian != (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__);
  for (size_t row = 0; row < c.height; ++row) {
    const auto *p = c.data.data() + row*c.row_step;
    for (size_t col = 0; col < c.width; ++col, p += c.point_step) {
      float v[3];
      for (int i = 0; i < 3; ++i) {
        uint32_t bits;
        std::memcpy(&bits, p+offsets[i], 4);
        if (swap) bits = __builtin_bswap32(bits);
        std::memcpy(&v[i], &bits, 4);
      }
      if (std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]))
        visit(p, v[0], v[1], v[2]);
    }
  }
  return true;
}
}  // namespace lidar

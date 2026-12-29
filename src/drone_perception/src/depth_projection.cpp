#include "drone_perception/depth_projection.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace drone_perception {

DepthProjection::DepthProjection(double min_depth_m, double max_depth_m, double metres_per_unit)
: min_depth_m_(min_depth_m), max_depth_m_(max_depth_m), metres_per_unit_(metres_per_unit) {
  if (!std::isfinite(min_depth_m_) || !std::isfinite(max_depth_m_) ||
      min_depth_m_ < 0 || min_depth_m_ >= max_depth_m_ ||
      !std::isfinite(metres_per_unit_) || metres_per_unit_ <= 0) {
    throw std::invalid_argument("Invalid depth range or 16UC1 scale");
  }
}

std::unique_ptr<sensor_msgs::msg::PointCloud2> DepthProjection::project(
    const sensor_msgs::msg::Image &image, const sensor_msgs::msg::CameraInfo &info) const {
  namespace enc = sensor_msgs::image_encodings;
  const bool floating = image.encoding == enc::TYPE_32FC1;
  const std::size_t bytes = floating ? sizeof(float) : sizeof(std::uint16_t);
  if (!floating && image.encoding != enc::TYPE_16UC1) {
    throw std::invalid_argument("Expected 32FC1 or 16UC1 depth");
  }
  const std::uint16_t one = 1;
  const bool big_endian = *reinterpret_cast<const unsigned char *>(&one) == 0;
  // Humble PointCloud2Modifier multiplies the dimensions as uint32_t.
  if (static_cast<std::uint64_t>(image.width) * image.height >
      std::numeric_limits<std::uint32_t>::max() / (3 * sizeof(float))) {
    throw std::invalid_argument("Depth image too large for organized XYZ");
  }
  if (image.is_bigendian != big_endian || !image.width || !image.height ||
      image.step < image.width * bytes ||
      image.data.size() != static_cast<std::size_t>(image.step) * image.height) {
    throw std::invalid_argument("Invalid depth dimensions, row stride or byte order");
  }
  if (image.header.frame_id.empty() || image.header != info.header ||
      image.width != info.width || image.height != info.height) {
    throw std::invalid_argument("Depth and CameraInfo must have matching header and dimensions");
  }
  const auto &p = info.p;
  if (!std::isfinite(p[0]) || !std::isfinite(p[5]) || p[0] <= 0 || p[5] <= 0 ||
      !std::isfinite(p[2]) || !std::isfinite(p[6]) || p[3] != 0 || p[7] != 0 ||
      info.binning_x > 1 || info.binning_y > 1 || info.roi.x_offset || info.roi.y_offset) {
    throw std::invalid_argument("Expected rectified single-camera intrinsics at image resolution");
  }

  using Field = sensor_msgs::msg::PointField;
  auto cloud = std::make_unique<sensor_msgs::msg::PointCloud2>();
  cloud->header = image.header;
  cloud->width = image.width;
  cloud->height = image.height;
  cloud->is_dense = false;
  cloud->is_bigendian = big_endian;
  sensor_msgs::PointCloud2Modifier modifier(*cloud);
  modifier.setPointCloud2Fields(3, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32,
    "z", 1, Field::FLOAT32);

  const float nan = std::numeric_limits<float>::quiet_NaN();
  auto *out = cloud->data.data();
  for (std::uint32_t v = 0; v < image.height; ++v) {
    const auto *pixel = image.data.data() + static_cast<std::size_t>(v) * image.step;
    const double y_ray = (v - p[6]) / p[5];
    for (std::uint32_t u = 0; u < image.width; ++u, pixel += bytes) {
      float z;
      if (floating) {
        std::memcpy(&z, pixel, sizeof(z));
      } else {
        std::uint16_t raw;
        std::memcpy(&raw, pixel, sizeof(raw));
        z = static_cast<float>(raw * metres_per_unit_);
      }
      float xyz[3] = {nan, nan, nan};
      if (std::isfinite(z) && z > 0 && z >= min_depth_m_ && z <= max_depth_m_) {
        xyz[0] = static_cast<float>((u - p[2]) * z / p[0]);
        xyz[1] = static_cast<float>(y_ray * z);
        xyz[2] = z;
      }
      std::memcpy(out, xyz, sizeof(xyz));
      out += sizeof(xyz);
    }
  }
  return cloud;
}

}  // namespace drone_perception

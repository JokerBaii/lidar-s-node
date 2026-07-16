#include "depth_camera_pkg/depth_image_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "sensor_msgs/image_encodings.hpp"

namespace depth_camera_pkg
{

namespace
{

u16 readUint16(const u8 * data, bool big_endian)
{
  if (big_endian) {
    return static_cast<u16>((static_cast<u16>(data[0]) << 8U) | data[1]);
  }

  return static_cast<u16>((static_cast<u16>(data[1]) << 8U) | data[0]);
}

float readFloat32(const u8 * data, bool big_endian)
{
  u32 raw = 0U;
  if (big_endian) {
    raw = (static_cast<u32>(data[0]) << 24U) |
      (static_cast<u32>(data[1]) << 16U) |
      (static_cast<u32>(data[2]) << 8U) |
      static_cast<u32>(data[3]);
  } else {
    raw = (static_cast<u32>(data[3]) << 24U) |
      (static_cast<u32>(data[2]) << 16U) |
      (static_cast<u32>(data[1]) << 8U) |
      static_cast<u32>(data[0]);
  }

  float value = 0.0F;
  std::memcpy(&value, &raw, sizeof(value));
  return value;
}

}  // namespace

bool isSupportedDepthEncoding(const std::string & encoding)
{
  return encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
         encoding == "16UC1" ||
         encoding == sensor_msgs::image_encodings::TYPE_32FC1 ||
         encoding == "32FC1";
}

bool isSupportedColorEncoding(const std::string & encoding)
{
  return encoding == sensor_msgs::image_encodings::RGB8 ||
         encoding == sensor_msgs::image_encodings::BGR8 ||
         encoding == sensor_msgs::image_encodings::RGBA8 ||
         encoding == sensor_msgs::image_encodings::BGRA8 ||
         encoding == sensor_msgs::image_encodings::MONO8 ||
         encoding == "8UC1" ||
         encoding == "rgb8" ||
         encoding == "bgr8" ||
         encoding == "rgba8" ||
         encoding == "bgra8" ||
         encoding == "mono8";
}

std::pair<std::size_t, std::size_t> countSampleGrid(u32 width, u32 height, int step)
{
  const auto safe_step = static_cast<u32>(std::max(1, step));
  const auto cols = (width + safe_step - 1U) / safe_step;
  const auto rows = (height + safe_step - 1U) / safe_step;
  return {static_cast<std::size_t>(cols), static_cast<std::size_t>(rows)};
}

int computeEffectivePixelStep(
  u32 width,
  u32 height,
  int requested_step,
  std::size_t max_points)
{
  int step = std::max(1, requested_step);
  if (max_points == 0U || width == 0U || height == 0U) {
    return step;
  }

  while (true) {
    const auto [cols, rows] = countSampleGrid(width, height, step);
    if (cols * rows <= max_points) {
      return step;
    }
    ++step;
  }
}

bool readDepthMeters(
  const sensor_msgs::msg::Image & image,
  int u,
  int v,
  double depth_scale,
  float & depth_m)
{
  if (u < 0 || v < 0 ||
    u >= static_cast<int>(image.width) ||
    v >= static_cast<int>(image.height) ||
    image.data.empty() ||
    depth_scale <= 0.0)
  {
    return false;
  }

  const auto row_offset = static_cast<std::size_t>(v) * image.step;
  if (row_offset >= image.data.size()) {
    return false;
  }

  const u8 * row_ptr = image.data.data() + row_offset;
  const bool big_endian = image.is_bigendian != 0U;

  if (image.encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
    image.encoding == "16UC1")
  {
    const auto byte_offset = row_offset + static_cast<std::size_t>(u) * sizeof(u16);
    if (byte_offset + sizeof(u16) > image.data.size()) {
      return false;
    }

    const u16 raw_depth = readUint16(row_ptr + u * sizeof(u16), big_endian);
    if (raw_depth == 0U) {
      return false;
    }

    depth_m = static_cast<float>(raw_depth * depth_scale);
    return true;
  }

  if (image.encoding == sensor_msgs::image_encodings::TYPE_32FC1 ||
    image.encoding == "32FC1")
  {
    const auto byte_offset = row_offset + static_cast<std::size_t>(u) * sizeof(float);
    if (byte_offset + sizeof(float) > image.data.size()) {
      return false;
    }

    depth_m = readFloat32(row_ptr + u * sizeof(float), big_endian);
    return std::isfinite(depth_m);
  }

  return false;
}

bool readColorRgb(
  const sensor_msgs::msg::Image & image,
  int u,
  int v,
  Rgb8 & rgb)
{
  if (u < 0 || v < 0 ||
    u >= static_cast<int>(image.width) ||
    v >= static_cast<int>(image.height) ||
    image.data.empty())
  {
    return false;
  }

  const auto row_offset = static_cast<std::size_t>(v) * image.step;
  if (row_offset >= image.data.size()) {
    return false;
  }

  const u8 * row = image.data.data() + row_offset;
  if (image.encoding == sensor_msgs::image_encodings::RGB8 || image.encoding == "rgb8") {
    const auto offset = static_cast<std::size_t>(u) * 3U;
    if (row_offset + offset + 3U > image.data.size()) {
      return false;
    }
    rgb.r = row[offset];
    rgb.g = row[offset + 1U];
    rgb.b = row[offset + 2U];
    return true;
  }

  if (image.encoding == sensor_msgs::image_encodings::BGR8 || image.encoding == "bgr8") {
    const auto offset = static_cast<std::size_t>(u) * 3U;
    if (row_offset + offset + 3U > image.data.size()) {
      return false;
    }
    rgb.b = row[offset];
    rgb.g = row[offset + 1U];
    rgb.r = row[offset + 2U];
    return true;
  }

  if (image.encoding == sensor_msgs::image_encodings::RGBA8 || image.encoding == "rgba8") {
    const auto offset = static_cast<std::size_t>(u) * 4U;
    if (row_offset + offset + 4U > image.data.size()) {
      return false;
    }
    rgb.r = row[offset];
    rgb.g = row[offset + 1U];
    rgb.b = row[offset + 2U];
    return true;
  }

  if (image.encoding == sensor_msgs::image_encodings::BGRA8 || image.encoding == "bgra8") {
    const auto offset = static_cast<std::size_t>(u) * 4U;
    if (row_offset + offset + 4U > image.data.size()) {
      return false;
    }
    rgb.b = row[offset];
    rgb.g = row[offset + 1U];
    rgb.r = row[offset + 2U];
    return true;
  }

  if (image.encoding == sensor_msgs::image_encodings::MONO8 ||
    image.encoding == "mono8" ||
    image.encoding == "8UC1")
  {
    const auto offset = static_cast<std::size_t>(u);
    if (row_offset + offset + 1U > image.data.size()) {
      return false;
    }
    rgb.r = row[offset];
    rgb.g = row[offset];
    rgb.b = row[offset];
    return true;
  }

  return false;
}

bool shiftedPixelInBounds(
  u32 width,
  u32 height,
  double pixel_u,
  double pixel_v,
  double shift_u_px,
  double shift_v_px,
  int & shifted_u,
  int & shifted_v)
{
  if (width == 0U || height == 0U || !std::isfinite(pixel_u) || !std::isfinite(pixel_v) ||
    !std::isfinite(shift_u_px) || !std::isfinite(shift_v_px))
  {
    return false;
  }

  shifted_u = static_cast<int>(std::lround(pixel_u + shift_u_px));
  shifted_v = static_cast<int>(std::lround(pixel_v + shift_v_px));
  return shifted_u >= 0 && shifted_v >= 0 &&
         shifted_u < static_cast<int>(width) &&
         shifted_v < static_cast<int>(height);
}

}  // namespace depth_camera_pkg

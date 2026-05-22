#include "mapping_runtime_pkg/fusion/point_cloud_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>

#include "mapping_runtime_pkg/common/types.hpp"
#include "pcl/filters/statistical_outlier_removal.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"

namespace mapping_runtime::fusion
{

namespace
{

const sensor_msgs::msg::PointField * findField(
  const sensor_msgs::msg::PointCloud2 & input,
  const std::string & name)
{
  const auto iter = std::find_if(
    input.fields.begin(), input.fields.end(), [&name](const auto & field) {
      return field.name == name;
    });
  return iter == input.fields.end() ? nullptr : &(*iter);
}

u16 readU16(const u8 * data, bool big_endian)
{
  if (big_endian) {
    return static_cast<u16>((static_cast<u16>(data[0]) << 8U) | data[1]);
  }
  return static_cast<u16>((static_cast<u16>(data[1]) << 8U) | data[0]);
}

u32 readU32(const u8 * data, bool big_endian)
{
  if (big_endian) {
    return (static_cast<u32>(data[0]) << 24U) |
           (static_cast<u32>(data[1]) << 16U) |
           (static_cast<u32>(data[2]) << 8U) |
           static_cast<u32>(data[3]);
  }
  return (static_cast<u32>(data[3]) << 24U) |
         (static_cast<u32>(data[2]) << 16U) |
         (static_cast<u32>(data[1]) << 8U) |
         static_cast<u32>(data[0]);
}

u64 readU64(const u8 * data, bool big_endian)
{
  u64 value = 0U;
  if (big_endian) {
    for (int i = 0; i < 8; ++i) {
      value = (value << 8U) | data[i];
    }
  } else {
    for (int i = 7; i >= 0; --i) {
      value = (value << 8U) | data[i];
    }
  }
  return value;
}

double readNumericField(
  const u8 * data,
  const sensor_msgs::msg::PointField & field,
  bool big_endian)
{
  switch (field.datatype) {
    case sensor_msgs::msg::PointField::INT8:
      return static_cast<double>(*reinterpret_cast<const std::int8_t *>(data));
    case sensor_msgs::msg::PointField::UINT8:
      return static_cast<double>(*data);
    case sensor_msgs::msg::PointField::INT16:
      return static_cast<double>(static_cast<std::int16_t>(readU16(data, big_endian)));
    case sensor_msgs::msg::PointField::UINT16:
      return static_cast<double>(readU16(data, big_endian));
    case sensor_msgs::msg::PointField::INT32:
      return static_cast<double>(static_cast<std::int32_t>(readU32(data, big_endian)));
    case sensor_msgs::msg::PointField::UINT32:
      return static_cast<double>(readU32(data, big_endian));
    case sensor_msgs::msg::PointField::FLOAT32: {
        const auto raw = readU32(data, big_endian);
        float value = 0.0F;
        std::memcpy(&value, &raw, sizeof(value));
        return static_cast<double>(value);
      }
    case sensor_msgs::msg::PointField::FLOAT64: {
        const auto raw = readU64(data, big_endian);
        double value = 0.0;
        std::memcpy(&value, &raw, sizeof(value));
        return value;
      }
    default:
      return std::numeric_limits<double>::quiet_NaN();
  }
}

std::size_t pointFieldDatatypeSize(const sensor_msgs::msg::PointField & field)
{
  switch (field.datatype) {
    case sensor_msgs::msg::PointField::INT8:
    case sensor_msgs::msg::PointField::UINT8:
      return 1U;
    case sensor_msgs::msg::PointField::INT16:
    case sensor_msgs::msg::PointField::UINT16:
      return 2U;
    case sensor_msgs::msg::PointField::INT32:
    case sensor_msgs::msg::PointField::UINT32:
    case sensor_msgs::msg::PointField::FLOAT32:
      return 4U;
    case sensor_msgs::msg::PointField::FLOAT64:
      return 8U;
    default:
      return 0U;
  }
}

bool pointFieldInBounds(
  const sensor_msgs::msg::PointCloud2 & input,
  const sensor_msgs::msg::PointField & field,
  std::size_t point_offset)
{
  const auto field_size = pointFieldDatatypeSize(field);
  return field_size > 0U &&
         point_offset + field.offset <= input.data.size() &&
         field_size <= input.data.size() - point_offset - field.offset;
}

std::uint8_t colorChannelFromField(
  const u8 * data,
  const sensor_msgs::msg::PointField & field,
  bool big_endian)
{
  const auto value = readNumericField(data, field, big_endian);
  if (!std::isfinite(value)) {
    return 0U;
  }
  return static_cast<std::uint8_t>(std::clamp(std::lround(value), 0L, 255L));
}

bool readPackedRgb(
  const u8 * data,
  const sensor_msgs::msg::PointField & field,
  bool big_endian,
  std::uint8_t & r,
  std::uint8_t & g,
  std::uint8_t & b)
{
  if (field.datatype != sensor_msgs::msg::PointField::FLOAT32 &&
    field.datatype != sensor_msgs::msg::PointField::UINT32 &&
    field.datatype != sensor_msgs::msg::PointField::INT32)
  {
    return false;
  }

  const auto packed = readU32(data, big_endian);
  r = static_cast<std::uint8_t>((packed >> 16U) & 0xffU);
  g = static_cast<std::uint8_t>((packed >> 8U) & 0xffU);
  b = static_cast<std::uint8_t>(packed & 0xffU);
  return true;
}

struct ColorFieldLayout
{
  const sensor_msgs::msg::PointField * rgb = nullptr;
  const sensor_msgs::msg::PointField * rgba = nullptr;
  const sensor_msgs::msg::PointField * r = nullptr;
  const sensor_msgs::msg::PointField * g = nullptr;
  const sensor_msgs::msg::PointField * b = nullptr;
};

ColorFieldLayout detectColorFields(const sensor_msgs::msg::PointCloud2 & input)
{
  ColorFieldLayout layout;
  layout.rgb = findField(input, "rgb");
  layout.rgba = findField(input, "rgba");
  layout.r = findField(input, "r");
  layout.g = findField(input, "g");
  layout.b = findField(input, "b");
  return layout;
}

bool readPointColor(
  const sensor_msgs::msg::PointCloud2 & input,
  const ColorFieldLayout & layout,
  std::size_t point_offset,
  pcl::PointXYZRGB & point)
{
  const auto big_endian = input.is_bigendian;
  const auto * rgb_field = layout.rgb;
  if (rgb_field != nullptr && pointFieldInBounds(input, *rgb_field, point_offset)) {
    if (readPackedRgb(
        input.data.data() + point_offset + rgb_field->offset,
        *rgb_field,
        big_endian,
        point.r,
        point.g,
        point.b))
    {
      point.a = 255U;
      return true;
    }
  }

  const auto * rgba_field = layout.rgba;
  if (rgba_field != nullptr && pointFieldInBounds(input, *rgba_field, point_offset)) {
    if (readPackedRgb(
        input.data.data() + point_offset + rgba_field->offset,
        *rgba_field,
        big_endian,
        point.r,
        point.g,
        point.b))
    {
      point.a = 255U;
      return true;
    }
  }

  const auto * r_field = layout.r;
  const auto * g_field = layout.g;
  const auto * b_field = layout.b;
  if (r_field != nullptr && g_field != nullptr && b_field != nullptr &&
    pointFieldInBounds(input, *r_field, point_offset) &&
    pointFieldInBounds(input, *g_field, point_offset) &&
    pointFieldInBounds(input, *b_field, point_offset))
  {
    point.r = colorChannelFromField(
      input.data.data() + point_offset + r_field->offset, *r_field, big_endian);
    point.g = colorChannelFromField(
      input.data.data() + point_offset + g_field->offset, *g_field, big_endian);
    point.b = colorChannelFromField(
      input.data.data() + point_offset + b_field->offset, *b_field, big_endian);
    point.a = 255U;
    return true;
  }

  point.r = 180U;
  point.g = 180U;
  point.b = 180U;
  point.a = 0U;
  return false;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr xyzOnlyCloud(
  const pcl::PointCloud<pcl::PointXYZRGB> & input)
{
  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  output->reserve(input.size());

  for (const auto & point : input.points) {
    pcl::PointXYZ xyz{};
    xyz.x = point.x;
    xyz.y = point.y;
    xyz.z = point.z;
    output->push_back(xyz);
  }

  output->width = static_cast<u32>(output->size());
  output->height = 1U;
  output->is_dense = false;
  return output;
}

void ensureVisibleRgb(pcl::PointCloud<pcl::PointXYZRGB> & cloud)
{
  for (auto & point : cloud.points) {
    if (point.a == 0U) {
      point.r = 180U;
      point.g = 180U;
      point.b = 180U;
    }
    point.a = 255U;
  }
}

}  // namespace

bool toXYZRGBCloud(
  const sensor_msgs::msg::PointCloud2 & input,
  pcl::PointCloud<pcl::PointXYZRGB> & output)
{
  const auto * x_field = findField(input, "x");
  const auto * y_field = findField(input, "y");
  const auto * z_field = findField(input, "z");
  if (x_field == nullptr || y_field == nullptr || z_field == nullptr || input.point_step == 0U) {
    return false;
  }

  const auto point_count = static_cast<std::size_t>(input.width) * input.height;
  output.clear();
  output.reserve(point_count);
  const auto big_endian = input.is_bigendian;
  const auto color_layout = detectColorFields(input);

  for (u32 row = 0U; row < input.height; ++row) {
    for (u32 col = 0U; col < input.width; ++col) {
      const auto point_offset =
        static_cast<std::size_t>(row) * input.row_step +
        static_cast<std::size_t>(col) * input.point_step;
      if (!pointFieldInBounds(input, *x_field, point_offset) ||
        !pointFieldInBounds(input, *y_field, point_offset) ||
        !pointFieldInBounds(input, *z_field, point_offset))
      {
        continue;
      }

      pcl::PointXYZRGB point{};
      point.x = static_cast<float>(
        readNumericField(input.data.data() + point_offset + x_field->offset, *x_field, big_endian));
      point.y = static_cast<float>(
        readNumericField(input.data.data() + point_offset + y_field->offset, *y_field, big_endian));
      point.z = static_cast<float>(
        readNumericField(input.data.data() + point_offset + z_field->offset, *z_field, big_endian));
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      readPointColor(input, color_layout, point_offset, point);
      output.push_back(point);
    }
  }

  output.width = static_cast<u32>(output.size());
  output.height = 1U;
  output.is_dense = false;
  return true;
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr rangeFilteredCloud(
  const pcl::PointCloud<pcl::PointXYZRGB> & input,
  double min_range_m,
  double max_range_m,
  bool apply_range_limits,
  double origin_x,
  double origin_y,
  double origin_z)
{
  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
  output->reserve(input.size());

  const auto safe_min = std::max(0.0, min_range_m);
  const auto min_range_sq = apply_range_limits ?
    static_cast<float>(safe_min * safe_min) :
    0.0F;
  const auto max_range_sq = apply_range_limits && max_range_m > 0.0 ?
    static_cast<float>(max_range_m * max_range_m) :
    std::numeric_limits<float>::infinity();
  const auto origin_x_f = static_cast<float>(origin_x);
  const auto origin_y_f = static_cast<float>(origin_y);
  const auto origin_z_f = static_cast<float>(origin_z);

  for (const auto & point : input.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }

    const auto dx = point.x - origin_x_f;
    const auto dy = point.y - origin_y_f;
    const auto dz = point.z - origin_z_f;
    const auto range_sq = dx * dx + dy * dy + dz * dz;
    if (range_sq < min_range_sq || range_sq > max_range_sq) {
      continue;
    }

    output->push_back(point);
  }

  output->width = static_cast<u32>(output->size());
  output->height = 1U;
  output->is_dense = false;
  return output;
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr outlierFilteredCloud(
  const pcl::PointCloud<pcl::PointXYZRGB>::Ptr & input,
  bool enabled,
  int mean_k,
  double stddev_mul_thresh)
{
  if (!enabled || input->size() <= static_cast<std::size_t>(mean_k)) {
    return input;
  }

  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
  pcl::StatisticalOutlierRemoval<pcl::PointXYZRGB> filter;
  filter.setInputCloud(input);
  filter.setMeanK(mean_k);
  filter.setStddevMulThresh(stddev_mul_thresh);
  filter.filter(*output);
  output->is_dense = false;
  return output;
}

bool hasRealColorSamples(const pcl::PointCloud<pcl::PointXYZRGB> & cloud)
{
  return std::any_of(
    cloud.points.begin(), cloud.points.end(), [](const auto & point) {
      return point.a != 0U;
    });
}

void toROSMsgWithRealColorOnly(
  pcl::PointCloud<pcl::PointXYZRGB> & input,
  sensor_msgs::msg::PointCloud2 & output)
{
  if (hasRealColorSamples(input)) {
    ensureVisibleRgb(input);
    pcl::toROSMsg(input, output);
    return;
  }

  const auto xyz_only = xyzOnlyCloud(input);
  pcl::toROSMsg(*xyz_only, output);
}

}  // namespace mapping_runtime::fusion

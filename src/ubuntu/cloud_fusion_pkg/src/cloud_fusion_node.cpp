#include "cloud_fusion_pkg/cloud_fusion_node.hpp"

#include <algorithm>
#include <cinttypes>
#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "boundary_witness_mesh/boundary_witness_mesh.hpp"
#include "pcl/filters/statistical_outlier_removal.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"

namespace cloud_fusion_pkg
{

namespace bw = boundary_witness_mesh;

namespace
{

/**
 * @brief 体素哈希表使用的三维离散索引。
 */
struct VoxelKey
{
  i64 x;  ///< 体素在 X 方向的离散索引。
  i64 y;  ///< 体素在 Y 方向的离散索引。
  i64 z;  ///< 体素在 Z 方向的离散索引。

  bool operator==(const VoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

/**
 * @brief VoxelKey 的哈希函数。
 */
struct VoxelHash
{
  std::size_t operator()(const VoxelKey & key) const
  {
    std::size_t seed = std::hash<i64>{}(key.x);
    seed ^= std::hash<i64>{}(key.y) + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
    seed ^= std::hash<i64>{}(key.z) + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
    return seed;
  }
};

/**
 * @brief 相机在单个体素中的颜色观测。
 */
struct ColorStats
{
  double sum_r = 0.0;
  double sum_g = 0.0;
  double sum_b = 0.0;
  double sum_r2 = 0.0;
  double sum_g2 = 0.0;
  double sum_b2 = 0.0;
  double sum_x = 0.0;
  double sum_y = 0.0;
  double sum_z = 0.0;
  u32 count = 0U;

  /**
   * @brief 累加一个带 RGB 的相机点颜色。
   */
  void add(const pcl::PointXYZRGB & point)
  {
    const auto r = static_cast<double>(point.r);
    const auto g = static_cast<double>(point.g);
    const auto b = static_cast<double>(point.b);
    sum_r += r;
    sum_g += g;
    sum_b += b;
    sum_r2 += r * r;
    sum_g2 += g * g;
    sum_b2 += b * b;
    sum_x += static_cast<double>(point.x);
    sum_y += static_cast<double>(point.y);
    sum_z += static_cast<double>(point.z);
    ++count;
  }

  /**
   * @brief 判断该体素颜色是否达到最小点数支撑。
   */
  bool hasEnoughSamples(u32 min_pts) const
  {
    return count >= min_pts;
  }

  /**
   * @brief 计算体素 RGB 平均颜色。
   */
  void averageColor(double & r, double & g, double & b) const
  {
    if (count == 0U) {
      return;
    }

    const auto inv = 1.0 / static_cast<double>(count);
    r = sum_r * inv;
    g = sum_g * inv;
    b = sum_b * inv;
  }

  /**
   * @brief 返回 RGB 三通道平均标准差，用于过滤颜色混乱的边缘体素。
   */
  double colorStddev() const
  {
    if (count == 0U) {
      return std::numeric_limits<double>::infinity();
    }

    const auto inv = 1.0 / static_cast<double>(count);
    const auto mean_r = sum_r * inv;
    const auto mean_g = sum_g * inv;
    const auto mean_b = sum_b * inv;
    const auto var_r = std::max(0.0, sum_r2 * inv - mean_r * mean_r);
    const auto var_g = std::max(0.0, sum_g2 * inv - mean_g * mean_g);
    const auto var_b = std::max(0.0, sum_b2 * inv - mean_b * mean_b);
    return std::sqrt((var_r + var_g + var_b) / 3.0);
  }

  /**
   * @brief 返回给定点到相机颜色质心的平方距离。
   */
  double centroidDistanceSq(const pcl::PointXYZRGB & point) const
  {
    if (count == 0U) {
      return std::numeric_limits<double>::infinity();
    }

    const auto inv = 1.0 / static_cast<double>(count);
    const auto dx = static_cast<double>(point.x) - sum_x * inv;
    const auto dy = static_cast<double>(point.y) - sum_y * inv;
    const auto dz = static_cast<double>(point.z) - sum_z * inv;
    return dx * dx + dy * dy + dz * dz;
  }
};

/**
 * @brief LiDAR 在单个体素中的几何观测。
 */
struct GeometryStats
{
  double sum_x = 0.0;
  double sum_y = 0.0;
  double sum_z = 0.0;
  double sum_x2 = 0.0;
  double sum_y2 = 0.0;
  double sum_z2 = 0.0;
  u32 count = 0U;

  void add(const pcl::PointXYZRGB & point)
  {
    const auto x = static_cast<double>(point.x);
    const auto y = static_cast<double>(point.y);
    const auto z = static_cast<double>(point.z);
    sum_x += x;
    sum_y += y;
    sum_z += z;
    sum_x2 += x * x;
    sum_y2 += y * y;
    sum_z2 += z * z;
    ++count;
  }

  bool hasEnoughSamples(u32 min_pts) const
  {
    return count >= min_pts;
  }

  pcl::PointXYZRGB centroid() const
  {
    pcl::PointXYZRGB point{};
    if (count == 0U) {
      return point;
    }

    const auto inv = 1.0 / static_cast<double>(count);
    point.x = static_cast<float>(sum_x * inv);
    point.y = static_cast<float>(sum_y * inv);
    point.z = static_cast<float>(sum_z * inv);
    point.r = 180U;
    point.g = 180U;
    point.b = 180U;
    point.a = 0U;
    return point;
  }

  double centroidDistanceSq(const pcl::PointXYZRGB & point) const
  {
    if (count == 0U) {
      return std::numeric_limits<double>::infinity();
    }

    const auto inv = 1.0 / static_cast<double>(count);
    const auto dx = static_cast<double>(point.x) - sum_x * inv;
    const auto dy = static_cast<double>(point.y) - sum_y * inv;
    const auto dz = static_cast<double>(point.z) - sum_z * inv;
    return dx * dx + dy * dy + dz * dz;
  }

  double spatialStddev() const
  {
    if (count == 0U) {
      return std::numeric_limits<double>::infinity();
    }

    const auto inv = 1.0 / static_cast<double>(count);
    const auto mean_x = sum_x * inv;
    const auto mean_y = sum_y * inv;
    const auto mean_z = sum_z * inv;
    const auto var_x = std::max(0.0, sum_x2 * inv - mean_x * mean_x);
    const auto var_y = std::max(0.0, sum_y2 * inv - mean_y * mean_y);
    const auto var_z = std::max(0.0, sum_z2 * inv - mean_z * mean_z);
    return std::sqrt((var_x + var_y + var_z) / 3.0);
  }
};

/**
 * @brief 体素层：空间离散后的多传感器观测容器。
 *
 * 体素只负责把同一空间小块内的 LiDAR 几何和 Camera 颜色放到同一个单元里，
 * 不在这一层直接决定是否融合；真正的可靠性判断交给后面的元感知层。
 */
struct VoxelCell
{
  GeometryStats lidar;  ///< 该体素内的 LiDAR 几何观测。
  GeometryStats camera_geometry;  ///< 该体素内的相机几何观测。
  ColorStats camera;  ///< 该体素内的相机颜色观测。
};

using VoxelGrid = std::unordered_map<VoxelKey, VoxelCell, VoxelHash>;
using LidarVoxelKeys = std::vector<VoxelKey>;
using CameraVoxelKeys = std::vector<VoxelKey>;

/**
 * @brief 元感知层：对体素观测可靠性做自评估。
 *
 * 每个分数都在 [0, 1] 内，综合置信度越高，表示相机颜色越适合赋给当前
 * LiDAR 体素。这样算法不是盲目融合，而是先评估自身观测质量。
 */
struct MetaScore
{
  double support = 0.0;  ///< 相机颜色点数量支撑度。
  double geometry = 0.0;  ///< 相机颜色质心与 LiDAR 体素质心的一致性。
  double color = 0.0;  ///< 体素内部颜色稳定性。
  double time = 0.0;  ///< LiDAR 帧和相机帧的时间一致性。
  double confidence = 0.0;  ///< 上述元感知分数的综合置信度。
};

/**
 * @brief 体素融合和元感知评价的参数快照。
 *
 * 节点参数进入算法核心前收拢到这个结构里，避免函数签名过长，也让调参项
 * 与元感知评分项一一对应。
 */
struct FusionTuning
{
  double voxel = 0.05;  ///< 体素边长。
  u32 min_lidar = 1U;  ///< 允许输出体素所需的最小 LiDAR 点数。
  u32 min_color = 2U;  ///< 允许参与上色所需的最小相机彩色点数。
  bool enable_camera_geometry = true;  ///< 是否允许相机点云补充几何。
  u32 min_camera_geometry = 4U;  ///< 相机几何体素参与输出所需的最小点数。
  int color_radius = 1;  ///< 查询颜色证据的邻域半径，单位为体素。
  double max_color_std = 55.0;  ///< 颜色标准差上限，过大说明该体素颜色混杂。
  double max_sensor_gap = 0.15;  ///< 相机颜色质心与 LiDAR 体素质心的最大允许距离。
  double frame_score = 1.0;  ///< 由帧时间差得到的整帧时间置信度。
  double min_conf = 0.08;  ///< 颜色真正写入输出点前必须达到的最低综合置信度。
  double camera_geometry_weight = 0.20;  ///< 共享体素中相机几何质心的最大融合权重。
  double camera_only_min_conf = 0.30;  ///< camera-only 体素输出前所需的最低几何置信度。
};

/**
 * @brief 在 PointCloud2 字段列表中查找指定字段。
 */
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

/**
 * @brief 按 PointCloud2 端序读取 16 位无符号整数。
 */
u16 readU16(const u8 * data, bool big_endian)
{
  if (big_endian) {
    return static_cast<u16>((static_cast<u16>(data[0]) << 8U) | data[1]);
  }
  return static_cast<u16>((static_cast<u16>(data[1]) << 8U) | data[0]);
}

/**
 * @brief 按 PointCloud2 端序读取 32 位无符号整数。
 */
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

/**
 * @brief 按 PointCloud2 端序读取 64 位无符号整数。
 */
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

/**
 * @brief 将 PointField 指向的标量值读取为 double。
 */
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

/**
 * @brief 返回 PointField 单个标量数据类型占用的字节数。
 */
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

/**
 * @brief 从独立颜色通道字段中读取并钳制为 8 位颜色值。
 */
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

/**
 * @brief 从 PCL 常见的 packed rgb/rgba 字段中解析 RGB 三通道。
 */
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

/**
 * @brief 检查字段在当前点的二进制数据范围内是否完整可读。
 */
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

/**
 * @brief 单帧点云的颜色字段布局；每帧解析一次，避免每个点重复遍历字段表。
 */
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

/**
 * @brief 从 PointCloud2 当前点读取颜色；无颜色时标记为灰色占位。
 */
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

/**
 * @brief 将任意含 x/y/z 的 PointCloud2 转为内部 XYZRGB 点云。
 */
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

/**
 * @brief 按传感器原点半径过滤 XYZRGB 点云。
 */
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

  // 用平方距离比较可以少做一次 sqrt；origin 支持不在点云坐标原点的传感器安装位。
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

/**
 * @brief 去掉内部点云中的 RGB 占位字段，只保留 XYZ 坐标。
 */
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

/**
 * @brief 对 XYZRGB 点云执行统计离群点剔除。
 */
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

/**
 * @brief 确保输出点云每个点都有可视化端可显示的 RGB 值。
 */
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

/**
 * @brief 判断内部点云是否存在真实读取或融合得到的颜色证据。
 */
bool hasRealColorSamples(const pcl::PointCloud<pcl::PointXYZRGB> & cloud)
{
  return std::any_of(
    cloud.points.begin(), cloud.points.end(), [](const auto & point) {
      return point.a != 0U;
    });
}

/**
 * @brief 仅在存在真实颜色证据时输出 RGB 字段，否则退回 XYZ 点云。
 */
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

/**
 * @brief 根据点坐标计算体素哈希键。
 */
VoxelKey voxelKey(const pcl::PointXYZRGB & point, double inv_leaf)
{
  return VoxelKey{
    static_cast<i64>(std::floor(static_cast<double>(point.x) * inv_leaf)),
    static_cast<i64>(std::floor(static_cast<double>(point.y) * inv_leaf)),
    static_cast<i64>(std::floor(static_cast<double>(point.z) * inv_leaf))};
}

/**
 * @brief 根据相机和 LiDAR 帧时间差计算整帧颜色置信度。
 */
double timeScore(double offset_sec, double tolerance_sec)
{
  if (tolerance_sec <= 0.0) {
    return 1.0;
  }

  const auto normalized = std::clamp(std::abs(offset_sec) / tolerance_sec, 0.0, 1.0);
  return 1.0 - normalized * normalized;
}

/**
 * @brief 当前时间置信度是否还有可能通过元感知颜色阈值。
 */
bool canUseCameraEvidence(const FusionTuning & tuning)
{
  if (tuning.frame_score <= 0.0) {
    return false;
  }

  const auto radius = std::max(0, tuning.color_radius);
  const auto diameter = static_cast<double>(radius * 2 + 1);
  const auto max_possible_conf = tuning.frame_score * diameter * diameter * diameter;
  return max_possible_conf >= tuning.min_conf;
}

/**
 * @brief 体素层：把 LiDAR 几何观测聚合进体素网格。
 */
void addLidarToVoxels(
  const pcl::PointCloud<pcl::PointXYZRGB> & cloud,
  double voxel_size,
  VoxelGrid & voxels,
  LidarVoxelKeys & lidar_keys)
{
  if (cloud.empty() || voxel_size <= 0.0) {
    return;
  }

  const auto inv_leaf = 1.0 / voxel_size;
  for (const auto & point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    const auto key = voxelKey(point, inv_leaf);
    const auto result = voxels.try_emplace(key);
    if (result.second) {
      lidar_keys.push_back(key);
    }
    result.first->second.lidar.add(point);
  }
}

/**
 * @brief 体素层：把相机颜色观测聚合进体素网格。
 */
void addCameraToVoxels(
  const pcl::PointCloud<pcl::PointXYZRGB> & cloud,
  double voxel_size,
  VoxelGrid & voxels,
  CameraVoxelKeys & camera_keys)
{
  if (cloud.empty() || voxel_size <= 0.0) {
    return;
  }

  const auto inv_leaf = 1.0 / voxel_size;
  for (const auto & point : cloud.points) {
    if (!std::isfinite(point.x) ||
      !std::isfinite(point.y) ||
      !std::isfinite(point.z))
    {
      continue;
    }
    const auto key = voxelKey(point, inv_leaf);
    auto & cell = voxels[key];
    if (cell.camera_geometry.count == 0U) {
      camera_keys.push_back(key);
    }
    cell.camera_geometry.add(point);
    if (point.a != 0U) {
      cell.camera.add(point);
    }
  }
}

/**
 * @brief 元感知层：评估相机体素颜色能否解释当前 LiDAR 体素。
 */
MetaScore evaluateMeta(
  const ColorStats & camera,
  const pcl::PointXYZRGB & lidar_centroid,
  const FusionTuning & tuning)
{
  MetaScore score;
  score.time = tuning.frame_score;

  // 元感知第一关：没有足够彩色点支撑，或整帧时间已经不可信，则拒绝颜色证据。
  if (!camera.hasEnoughSamples(tuning.min_color) || score.time <= 0.0) {
    return score;
  }

  // 元感知第二关：颜色方差过大通常出现在物体边缘、遮挡混合或深度噪声处。
  const auto color_stddev = camera.colorStddev();
  if (tuning.max_color_std > 0.0 && color_stddev > tuning.max_color_std) {
    return score;
  }

  // 元感知第三关：相机颜色质心必须能在几何上解释当前 LiDAR 体素质心。
  const auto dist_sq = camera.centroidDistanceSq(lidar_centroid);
  if (tuning.max_sensor_gap > 0.0) {
    if (dist_sq > tuning.max_sensor_gap * tuning.max_sensor_gap) {
      return score;
    }
    const auto sigma_sq = std::max(tuning.max_sensor_gap * tuning.max_sensor_gap, 1.0e-6);
    score.geometry = std::exp(-0.5 * dist_sq / sigma_sq);
  } else {
    score.geometry = 1.0;
  }
  score.support = std::min(
    1.0,
    static_cast<double>(camera.count) /
    static_cast<double>(std::max<u32>(tuning.min_color * 2U, 1U)));
  score.color = tuning.max_color_std > 0.0 ?
    std::clamp(1.0 - color_stddev / tuning.max_color_std, 0.05, 1.0) :
    1.0;

  // 综合置信度采用乘积形式：任一维度不可靠，最终上色权重都会被压低。
  score.confidence = score.support * score.geometry * score.color * score.time;
  return score;
}

/**
 * @brief 元感知层：从邻域颜色体素中为一个 LiDAR 体素求可信颜色。
 */
bool applyMetaColor(
  const VoxelGrid & voxels,
  const VoxelKey & center,
  pcl::PointXYZRGB & point,
  const FusionTuning & tuning)
{
  if (voxels.empty() || tuning.voxel <= 0.0) {
    return false;
  }

  const auto search_radius = std::max(0, tuning.color_radius);
  double weight_sum = 0.0;
  double sum_r = 0.0;
  double sum_g = 0.0;
  double sum_b = 0.0;

  for (int dx = -search_radius; dx <= search_radius; ++dx) {
    for (int dy = -search_radius; dy <= search_radius; ++dy) {
      for (int dz = -search_radius; dz <= search_radius; ++dz) {
        const VoxelKey key{center.x + dx, center.y + dy, center.z + dz};
        const auto iter = voxels.find(key);
        if (iter == voxels.end()) {
          continue;
        }

        const auto score = evaluateMeta(
          iter->second.camera,
          point,
          tuning);
        if (score.confidence <= 0.0) {
          continue;
        }

        // 多个邻域颜色体素同时可信时，按元感知置信度做加权平均，减少体素边界空洞。
        double r = 0.0;
        double g = 0.0;
        double b = 0.0;
        iter->second.camera.averageColor(r, g, b);
        sum_r += r * score.confidence;
        sum_g += g * score.confidence;
        sum_b += b * score.confidence;
        weight_sum += score.confidence;
      }
    }
  }

  if (weight_sum < tuning.min_conf) {
    return false;
  }

  const auto inv_weight = 1.0 / weight_sum;
  point.r = static_cast<std::uint8_t>(std::clamp(std::lround(sum_r * inv_weight), 0L, 255L));
  point.g = static_cast<std::uint8_t>(std::clamp(std::lround(sum_g * inv_weight), 0L, 255L));
  point.b = static_cast<std::uint8_t>(std::clamp(std::lround(sum_b * inv_weight), 0L, 255L));
  point.a = 255U;
  return true;
}

/**
 * @brief 评估相机几何体素自身是否稳定，供 camera-only 输出和共享体素补偿使用。
 */
double cameraGeometryConfidence(const GeometryStats & camera, const FusionTuning & tuning)
{
  if (!tuning.enable_camera_geometry ||
    !camera.hasEnoughSamples(tuning.min_camera_geometry) ||
    tuning.frame_score <= 0.0 ||
    tuning.voxel <= 0.0)
  {
    return 0.0;
  }

  const auto spatial_stddev = camera.spatialStddev();
  const auto stddev_limit = std::max(tuning.voxel * 1.5, 1.0e-6);
  if (!std::isfinite(spatial_stddev) || spatial_stddev > stddev_limit) {
    return 0.0;
  }

  const auto support = std::min(
    1.0,
    static_cast<double>(camera.count) /
    static_cast<double>(std::max<u32>(tuning.min_camera_geometry * 2U, 1U)));
  const auto stability = std::clamp(1.0 - spatial_stddev / stddev_limit, 0.05, 1.0);
  return support * stability * tuning.frame_score;
}

/**
 * @brief 用相机几何质心对共享体素做小权重补偿，LiDAR 始终保持主导。
 */
bool applyCameraGeometrySupplement(
  const GeometryStats & camera,
  pcl::PointXYZRGB & point,
  const FusionTuning & tuning)
{
  const auto base_confidence = cameraGeometryConfidence(camera, tuning);
  if (base_confidence <= 0.0) {
    return false;
  }

  double geometry_score = 1.0;
  const auto dist_sq = camera.centroidDistanceSq(point);
  if (tuning.max_sensor_gap > 0.0) {
    if (dist_sq > tuning.max_sensor_gap * tuning.max_sensor_gap) {
      return false;
    }
    const auto sigma_sq = std::max(tuning.max_sensor_gap * tuning.max_sensor_gap, 1.0e-6);
    geometry_score = std::exp(-0.5 * dist_sq / sigma_sq);
  }

  const auto weight = std::clamp(tuning.camera_geometry_weight, 0.0, 0.5) *
    base_confidence * geometry_score;
  if (weight <= 0.0) {
    return false;
  }

  const auto camera_centroid = camera.centroid();
  point.x = static_cast<float>(
    static_cast<double>(point.x) * (1.0 - weight) +
    static_cast<double>(camera_centroid.x) * weight);
  point.y = static_cast<float>(
    static_cast<double>(point.y) * (1.0 - weight) +
    static_cast<double>(camera_centroid.y) * weight);
  point.z = static_cast<float>(
    static_cast<double>(point.z) * (1.0 - weight) +
    static_cast<double>(camera_centroid.z) * weight);
  return true;
}

/**
 * @brief 生成 camera-only 近场补充体素；无 RGB 时输出灰色几何点。
 */
bool makeCameraOnlyPoint(
  const VoxelCell & cell,
  const FusionTuning & tuning,
  pcl::PointXYZRGB & point)
{
  const auto confidence = cameraGeometryConfidence(cell.camera_geometry, tuning);
  if (confidence < tuning.camera_only_min_conf) {
    return false;
  }

  point = cell.camera_geometry.centroid();

  const auto color_score = evaluateMeta(cell.camera, point, tuning);
  if (color_score.confidence >= tuning.min_conf) {
    double r = 0.0;
    double g = 0.0;
    double b = 0.0;
    cell.camera.averageColor(r, g, b);
    point.r = static_cast<std::uint8_t>(std::clamp(std::lround(r), 0L, 255L));
    point.g = static_cast<std::uint8_t>(std::clamp(std::lround(g), 0L, 255L));
    point.b = static_cast<std::uint8_t>(std::clamp(std::lround(b), 0L, 255L));
    point.a = 255U;
  }

  return true;
}

/**
 * @brief 先建体素层，再用元感知层生成融合点云。
 */
pcl::PointCloud<pcl::PointXYZRGB>::Ptr buildVoxelFusionCloud(
  const pcl::PointCloud<pcl::PointXYZRGB> & lidar_cloud,
  const pcl::PointCloud<pcl::PointXYZRGB> * camera_cloud,
  const FusionTuning & tuning)
{
  auto output = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
  if (tuning.voxel <= 0.0) {
    // voxel <= 0 保持“关闭体素化”的历史语义：跳过体素融合，但继续发布输入几何。
    *output = lidar_cloud;
    if (camera_cloud != nullptr) {
      output->reserve(lidar_cloud.size() + camera_cloud->size());
      *output += *camera_cloud;
    }
    output->width = static_cast<u32>(output->size());
    output->height = 1U;
    output->is_dense = false;
    return output;
  }
  if (lidar_cloud.empty()) {
    return output;
  }

  VoxelGrid voxels;
  LidarVoxelKeys lidar_keys;
  CameraVoxelKeys camera_keys;
  const auto use_camera_color = camera_cloud != nullptr && canUseCameraEvidence(tuning);
  const auto use_camera_geometry =
    camera_cloud != nullptr && tuning.enable_camera_geometry && tuning.frame_score > 0.0;
  const auto use_camera = use_camera_color || use_camera_geometry;
  voxels.reserve(lidar_cloud.size() + (use_camera ? camera_cloud->size() : 0U));
  lidar_keys.reserve(lidar_cloud.size());
  if (use_camera) {
    camera_keys.reserve(camera_cloud->size());
  }

  // 第一阶段只建体素观测层：LiDAR 决定几何主体，相机只提供可选颜色证据。
  addLidarToVoxels(lidar_cloud, tuning.voxel, voxels, lidar_keys);
  if (use_camera) {
    addCameraToVoxels(*camera_cloud, tuning.voxel, voxels, camera_keys);
  }

  output->reserve(lidar_keys.size() + camera_keys.size());
  for (const auto & key : lidar_keys) {
    const auto item = voxels.find(key);
    if (item == voxels.end()) {
      continue;
    }

    const auto & cell = item->second;
    if (!cell.lidar.hasEnoughSamples(tuning.min_lidar)) {
      continue;
    }

    auto point = cell.lidar.centroid();
    if (use_camera_geometry) {
      // 相机几何只做小权重补偿；LiDAR 仍决定共享体素的主几何。
      applyCameraGeometrySupplement(cell.camera_geometry, point, tuning);
    }
    if (use_camera_color) {
      // 第二阶段才执行元感知判断；判断失败时保留灰色 LiDAR 体素，不强行贴色。
      applyMetaColor(
        voxels,
        key,
        point,
        tuning);
    }
    output->push_back(point);
  }

  if (use_camera_geometry) {
    for (const auto & key : camera_keys) {
      const auto item = voxels.find(key);
      if (item == voxels.end()) {
        continue;
      }
      const auto & cell = item->second;
      if (cell.lidar.count > 0U) {
        continue;
      }

      pcl::PointXYZRGB point{};
      if (makeCameraOnlyPoint(cell, tuning, point)) {
        output->push_back(point);
      }
    }
  }

  output->width = static_cast<u32>(output->size());
  output->height = 1U;
  output->is_dense = false;
  return output;
}

struct BoundaryWitnessSummary
{
  bool valid = false;
  bw::StepState step;
  size_t point_count = 0U;
};

int boundaryWitnessAxisIndex(const std::string & axis)
{
  if (axis == "y" || axis == "Y") {
    return 1;
  }
  if (axis == "z" || axis == "Z") {
    return 2;
  }
  return 0;
}

double boundaryWitnessAxisHalfExtent(const bw::Vec3 & half_extent, int axis_index)
{
  if (axis_index == 1) {
    return half_extent.y;
  }
  if (axis_index == 2) {
    return half_extent.z;
  }
  return half_extent.x;
}

void shiftBoundaryWitnessCenter(bw::Vec3 & center, int axis_index, double delta)
{
  if (axis_index == 1) {
    center.y += delta;
    return;
  }
  if (axis_index == 2) {
    center.z += delta;
    return;
  }
  center.x += delta;
}

BoundaryWitnessSummary summarizeBoundaryWitnessCloud(
  const sensor_msgs::msg::PointCloud2 & cloud,
  double resource_points,
  double min_support_points,
  double safety_scale)
{
  BoundaryWitnessSummary summary;
  const auto * x_field = findField(cloud, "x");
  const auto * y_field = findField(cloud, "y");
  const auto * z_field = findField(cloud, "z");
  if (x_field == nullptr || y_field == nullptr || z_field == nullptr ||
    cloud.point_step == 0U || cloud.data.empty())
  {
    return summary;
  }

  bw::Vec3 min_bound{
    std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity()};
  bw::Vec3 max_bound{
    -std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity()};
  for (u32 row = 0U; row < cloud.height; ++row) {
    const size_t row_offset = static_cast<size_t>(row) * cloud.row_step;
    for (u32 col = 0U; col < cloud.width; ++col) {
      const size_t point_offset = row_offset + static_cast<size_t>(col) * cloud.point_step;
      if (point_offset + cloud.point_step > cloud.data.size()) {
        continue;
      }
      if (!pointFieldInBounds(cloud, *x_field, point_offset) ||
        !pointFieldInBounds(cloud, *y_field, point_offset) ||
        !pointFieldInBounds(cloud, *z_field, point_offset))
      {
        continue;
      }

      const u8 * point_data = cloud.data.data();
      pcl::PointXYZRGB point;
      point.x = static_cast<float>(
        readNumericField(
          point_data + point_offset + x_field->offset, *x_field,
          cloud.is_bigendian));
      point.y = static_cast<float>(
        readNumericField(
          point_data + point_offset + y_field->offset, *y_field,
          cloud.is_bigendian));
      point.z = static_cast<float>(
        readNumericField(
          point_data + point_offset + z_field->offset, *z_field,
          cloud.is_bigendian));
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      min_bound.x = std::min(min_bound.x, static_cast<double>(point.x));
      min_bound.y = std::min(min_bound.y, static_cast<double>(point.y));
      min_bound.z = std::min(min_bound.z, static_cast<double>(point.z));
      max_bound.x = std::max(max_bound.x, static_cast<double>(point.x));
      max_bound.y = std::max(max_bound.y, static_cast<double>(point.y));
      max_bound.z = std::max(max_bound.z, static_cast<double>(point.z));
      ++summary.point_count;
    }
  }

  if (summary.point_count == 0U || !std::isfinite(min_bound.x) ||
    !std::isfinite(min_bound.y) || !std::isfinite(min_bound.z) ||
    !std::isfinite(max_bound.x) || !std::isfinite(max_bound.y) ||
    !std::isfinite(max_bound.z))
  {
    return summary;
  }

  const double safe_resource_points = std::max(1.0, resource_points);
  const double safe_support_points = std::max(1.0, min_support_points);
  summary.valid = true;
  summary.step.center = bw::Vec3{
    0.5 * (min_bound.x + max_bound.x),
    0.5 * (min_bound.y + max_bound.y),
    0.5 * (min_bound.z + max_bound.z)};
  summary.step.half_extent = bw::Vec3{
    std::max(0.001, 0.5 * (max_bound.x - min_bound.x)),
    std::max(0.001, 0.5 * (max_bound.y - min_bound.y)),
    std::max(0.001, 0.5 * (max_bound.z - min_bound.z))};
  summary.step.resource = std::clamp(
    static_cast<double>(summary.point_count) / safe_resource_points,
    0.0,
    1.0);
  summary.step.safety = std::clamp(
    safety_scale * static_cast<double>(summary.point_count) / safe_support_points,
    0.0,
    1.0);
  return summary;
}

double maxBoundaryWitnessResourcePressure(
  const std::vector<bw::WitnessSketch> & sketches)
{
  double pressure = 0.0;
  for (size_t i = 0; i < sketches.size(); ++i) {
    for (size_t j = i + 1U; j < sketches.size(); ++j) {
      const size_t steps = std::min(
        sketches[i].resource_lo_hi.size(),
        sketches[j].resource_lo_hi.size());
      for (size_t k = 0; k < steps; ++k) {
        pressure = std::max(
          pressure,
          sketches[i].resource_lo_hi[k].hi + sketches[j].resource_lo_hi[k].hi);
      }
    }
  }
  return pressure;
}

void addRuntimeBoundaryWitnessPlans(
  bw::EdgeNode & edge,
  const bw::StepState & observed,
  const std::string & axis,
  double shrink_ratio,
  double min_gap,
  double shift_direction)
{
  const double safe_shrink = std::clamp(shrink_ratio, 0.1, 1.0);
  edge.addCandidate(bw::makeSingleStepPlan(0, "observed", observed, 0.0));

  auto shrink = observed;
  shrink.half_extent = bw::Vec3{
    std::max(0.001, observed.half_extent.x * safe_shrink),
    std::max(0.001, observed.half_extent.y * safe_shrink),
    std::max(0.001, observed.half_extent.z * safe_shrink)};
  shrink.resource = std::clamp(observed.resource * safe_shrink, 0.0, 1.0);
  shrink.safety = std::clamp(observed.safety + 0.10, 0.0, 1.0);
  edge.addCandidate(bw::makeSingleStepPlan(1, "shrink-boundary", shrink, 0.35));

  auto separator = shrink;
  const int axis_index = boundaryWitnessAxisIndex(axis);
  const double shift =
    shift_direction * (boundaryWitnessAxisHalfExtent(observed.half_extent, axis_index) + min_gap);
  shiftBoundaryWitnessCenter(separator.center, axis_index, shift);
  separator.resource = std::clamp(observed.resource * safe_shrink * safe_shrink, 0.0, 1.0);
  separator.safety = std::clamp(observed.safety + 0.20, 0.0, 1.0);
  edge.addCandidate(bw::makeSingleStepPlan(2, "separator-shift", separator, 0.70));
}

std::string summarizeBoundaryWitnessAssignments(
  const bw::GlobalSeparatorPolicy & policy)
{
  std::ostringstream oss;
  for (size_t i = 0; i < policy.assignments.size(); ++i) {
    if (i > 0U) {
      oss << "; ";
    }
    const auto & assignment = policy.assignments[i];
    oss << "edge " << assignment.edge_id << "->plan " << assignment.assigned_plan_id
        << " shrink=" << assignment.boundary_shrink;
  }
  return oss.str();
}

}  // namespace

CloudFusionNode::CloudFusionNode(const rclcpp::NodeOptions & options)
: Node("cloud_fusion_node", options),
  sync_policy_(declare_parameter<double>("max_sync_interval_sec", 0.1)),
  lidar_received_count_(0),
  camera_received_count_(0),
  fused_published_count_(0),
  unmatched_lidar_count_(0),
  unmatched_no_camera_count_(0),
  unmatched_out_of_sync_count_(0),
  camera_tf_failure_count_(0),
  fusion_failure_count_(0),
  camera_geometry_without_color_count_(0),
  boundary_witness_scan_count_(0),
  boundary_witness_conflict_count_(0),
  boundary_witness_adaptive_frame_count_(0),
  boundary_witness_suppressed_camera_count_(0),
  cloud_id_(0)
{
  const auto lidar_cloud_topic =
    declare_parameter<std::string>("lidar_cloud_topic", "/fusion/cloud");
  const auto camera_cloud_topic =
    declare_parameter<std::string>("camera_cloud_topic", "/depth_camera/points");
  const auto output_cloud_topic =
    declare_parameter<std::string>("output_cloud_topic", "/fusion/cloud/fused");
  const auto output_model_cloud_topic =
    declare_parameter<std::string>("output_model_cloud_topic", "/model/cloud");

  output_frame_id_ = declare_parameter<std::string>("output_frame_id", "");
  cloud_type_ = declare_parameter<std::string>("cloud_type", "fused_cloud");
  enable_camera_fusion_ = declare_parameter<bool>("enable_camera_fusion", true);
  enable_camera_geometry_fusion_ =
    declare_parameter<bool>("enable_camera_geometry_fusion", true);
  publish_model_cloud_ = declare_parameter<bool>("publish_model_cloud", true);
  camera_buffer_size_ = static_cast<std::size_t>(
    std::max<i64>(1, declare_parameter<int>("camera_buffer_size", 5)));
  camera_buffer_max_age_sec_ =
    declare_parameter<double>("camera_buffer_max_age_sec", 1.0);
  lidar_min_range_m_ = declare_parameter<double>("lidar_min_range_m", 0.1);
  lidar_max_range_m_ = declare_parameter<double>("lidar_max_range_m", 120.0);
  camera_min_range_m_ = declare_parameter<double>("camera_min_range_m", 0.2);
  camera_max_range_m_ = declare_parameter<double>("camera_max_range_m", 8.0);
  lidar_origin_frame_ =
    declare_parameter<std::string>("lidar_range_origin_frame_id", "lidar_link");
  camera_origin_frame_ =
    declare_parameter<std::string>("camera_range_origin_frame_id", "camera_depth_frame");
  voxel_size_m_ = declare_parameter<double>("fusion_voxel_leaf_size_m", 0.05);
  min_lidar_pts_ = declare_parameter<int>("min_lidar_voxel_points", 1);
  min_color_pts_ = declare_parameter<int>("min_color_voxel_points", 2);
  min_camera_geometry_pts_ =
    declare_parameter<int>("min_camera_geometry_voxel_points", 4);
  color_search_radius_ = declare_parameter<int>("color_voxel_neighbor_radius", 1);
  max_color_stddev_ = declare_parameter<double>("max_color_stddev", 55.0);
  max_sensor_offset_m_ = declare_parameter<double>("max_sensor_centroid_offset_m", 0.15);
  color_time_tol_sec_ = declare_parameter<double>("color_time_tolerance_sec", 0.1);
  min_color_conf_ = declare_parameter<double>("min_color_confidence", 0.08);
  camera_geometry_weight_ = declare_parameter<double>("camera_geometry_weight", 0.20);
  camera_only_min_conf_ = declare_parameter<double>("camera_only_min_confidence", 0.30);
  sor_enabled_ =
    declare_parameter<bool>("enable_statistical_outlier_removal", true);
  sor_mean_k_ = declare_parameter<int>("sor_mean_k", 12);
  sor_stddev_ = declare_parameter<double>("sor_stddev_mul_thresh", 1.0);
  log_period_sec_ = declare_parameter<double>("statistics_log_period_sec", 5.0);
  enable_boundary_witness_mesh_ =
    declare_parameter<bool>("enable_boundary_witness_mesh", true);
  boundary_witness_axis_ = declare_parameter<std::string>("boundary_witness_axis", "x");
  boundary_witness_frame_stride_ = declare_parameter<int>("boundary_witness_frame_stride", 10);
  boundary_witness_eps_boundary_m_ =
    declare_parameter<double>("boundary_witness_eps_boundary_m", 0.05);
  boundary_witness_eps_resource_ =
    declare_parameter<double>("boundary_witness_eps_resource", 0.03);
  boundary_witness_shared_capacity_ =
    declare_parameter<double>("boundary_witness_shared_capacity", 1.25);
  boundary_witness_min_gap_m_ = declare_parameter<double>("boundary_witness_min_gap_m", 0.02);
  boundary_witness_weak_safety_threshold_ =
    declare_parameter<double>("boundary_witness_weak_safety_threshold", 0.12);
  boundary_witness_resource_points_ =
    declare_parameter<double>("boundary_witness_resource_point_capacity", 120000.0);
  boundary_witness_min_support_points_ =
    declare_parameter<double>("boundary_witness_min_support_points", 1000.0);
  boundary_witness_shrink_ratio_ =
    declare_parameter<double>("boundary_witness_separator_shrink_ratio", 0.72);
  boundary_witness_log_period_sec_ =
    declare_parameter<double>("boundary_witness_log_period_sec", 5.0);
  boundary_witness_adaptive_control_ =
    declare_parameter<bool>("boundary_witness_adaptive_control", true);
  boundary_witness_adaptive_cooldown_frames_ =
    declare_parameter<int>("boundary_witness_adaptive_cooldown_frames", 5);
  boundary_witness_conflict_min_conf_multiplier_ =
    declare_parameter<double>("boundary_witness_conflict_min_conf_multiplier", 2.5);
  boundary_witness_conflict_sensor_gap_multiplier_ =
    declare_parameter<double>("boundary_witness_conflict_sensor_gap_multiplier", 0.65);
  boundary_witness_hard_skip_shrink_m_ =
    declare_parameter<double>("boundary_witness_hard_skip_shrink_m", 0.50);
  boundary_witness_hard_skip_resource_ =
    declare_parameter<double>("boundary_witness_hard_skip_resource", 1.80);
  const double tf_lookup_timeout_sec =
    std::max(0.0, declare_parameter<double>("tf_lookup_timeout_sec", 0.05));

  lidar_min_range_m_ = std::max(0.0, lidar_min_range_m_);
  camera_min_range_m_ = std::max(0.0, camera_min_range_m_);
  camera_buffer_max_age_sec_ = std::max(0.0, camera_buffer_max_age_sec_);
  if (lidar_max_range_m_ > 0.0 && lidar_max_range_m_ <= lidar_min_range_m_) {
    RCLCPP_WARN(get_logger(), "lidar_max_range_m <= lidar_min_range_m，已关闭激光最大距离过滤。");
    lidar_max_range_m_ = 0.0;
  }
  if (camera_max_range_m_ > 0.0 && camera_max_range_m_ <= camera_min_range_m_) {
    RCLCPP_WARN(get_logger(), "camera_max_range_m <= camera_min_range_m，已关闭相机最大距离过滤。");
    camera_max_range_m_ = 0.0;
  }
  voxel_size_m_ = std::max(0.0, voxel_size_m_);
  min_lidar_pts_ = std::max(1, min_lidar_pts_);
  min_color_pts_ = std::max(1, min_color_pts_);
  min_camera_geometry_pts_ = std::max(1, min_camera_geometry_pts_);
  color_search_radius_ = std::clamp(color_search_radius_, 0, 2);
  max_color_stddev_ = std::max(0.0, max_color_stddev_);
  max_sensor_offset_m_ = std::max(0.0, max_sensor_offset_m_);
  color_time_tol_sec_ = std::max(0.0, color_time_tol_sec_);
  min_color_conf_ = std::clamp(min_color_conf_, 0.0, 1.0);
  camera_geometry_weight_ = std::clamp(camera_geometry_weight_, 0.0, 0.5);
  camera_only_min_conf_ = std::clamp(camera_only_min_conf_, 0.0, 1.0);
  if (voxel_size_m_ <= 0.0) {
    RCLCPP_WARN(
      get_logger(),
      "fusion_voxel_leaf_size_m <= 0; voxel fusion is disabled and input geometry "
      "will pass through.");
  }
  sor_mean_k_ = std::max(3, sor_mean_k_);
  sor_stddev_ = std::max(0.1, sor_stddev_);
  log_period_sec_ = std::max(0.0, log_period_sec_);
  if (boundary_witness_axis_ != "x" && boundary_witness_axis_ != "y" &&
    boundary_witness_axis_ != "z" && boundary_witness_axis_ != "X" &&
    boundary_witness_axis_ != "Y" && boundary_witness_axis_ != "Z")
  {
    RCLCPP_WARN(
      get_logger(),
      "boundary_witness_axis must be x/y/z; falling back to x.");
    boundary_witness_axis_ = "x";
  }
  boundary_witness_frame_stride_ = std::max(1, boundary_witness_frame_stride_);
  boundary_witness_eps_boundary_m_ = std::max(0.0, boundary_witness_eps_boundary_m_);
  boundary_witness_eps_resource_ = std::max(0.0, boundary_witness_eps_resource_);
  boundary_witness_shared_capacity_ = std::max(0.01, boundary_witness_shared_capacity_);
  boundary_witness_min_gap_m_ = std::max(0.0, boundary_witness_min_gap_m_);
  boundary_witness_weak_safety_threshold_ =
    std::clamp(boundary_witness_weak_safety_threshold_, 0.0, 1.0);
  boundary_witness_resource_points_ = std::max(1.0, boundary_witness_resource_points_);
  boundary_witness_min_support_points_ = std::max(1.0, boundary_witness_min_support_points_);
  boundary_witness_shrink_ratio_ = std::clamp(boundary_witness_shrink_ratio_, 0.1, 1.0);
  boundary_witness_log_period_sec_ = std::max(0.0, boundary_witness_log_period_sec_);
  boundary_witness_adaptive_cooldown_frames_ =
    std::max(0, boundary_witness_adaptive_cooldown_frames_);
  boundary_witness_conflict_min_conf_multiplier_ =
    std::max(1.0, boundary_witness_conflict_min_conf_multiplier_);
  boundary_witness_conflict_sensor_gap_multiplier_ =
    std::clamp(boundary_witness_conflict_sensor_gap_multiplier_, 0.05, 1.0);
  boundary_witness_hard_skip_shrink_m_ = std::max(0.0, boundary_witness_hard_skip_shrink_m_);
  boundary_witness_hard_skip_resource_ = std::max(0.0, boundary_witness_hard_skip_resource_);
  boundary_witness_cooldown_remaining_ = 0;

  transformer_ = std::make_unique<CloudTransformer>(*this, tf_lookup_timeout_sec);

  const auto qos = rclcpp::SensorDataQoS();
  fused_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_cloud_topic, qos);

  if (publish_model_cloud_) {
    model_cloud_pub_ = create_publisher<robot_interfaces::msg::ModelCloud>(
      output_model_cloud_topic, qos);
  }

  lidar_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    lidar_cloud_topic,
    qos,
    std::bind(&CloudFusionNode::lidarCloudCallback, this, std::placeholders::_1));

  if (enable_camera_fusion_) {
    camera_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      camera_cloud_topic,
      qos,
      std::bind(&CloudFusionNode::cameraCloudCallback, this, std::placeholders::_1));
  }

  RCLCPP_INFO(
    get_logger(),
    "Cloud fusion started: lidar='%s', camera='%s', output='%s'",
    lidar_cloud_topic.c_str(),
    enable_camera_fusion_ ? camera_cloud_topic.c_str() : "(disabled)",
    output_cloud_topic.c_str());
  RCLCPP_INFO(
    get_logger(),
    "fusion mode='voxel_meta_dual_geometry', voxel=%.3f, lidar_min=%d, "
    "color_min=%d, camera_geom=%s(min=%d,weight=%.2f,only_conf=%.2f), "
    "color_radius=%d, max_color_std=%.1f, max_sensor_offset=%.3f, "
    "time_tol=%.3f, min_conf=%.2f, camera_buffer=%zu(age=%.2f), sor=%s(k=%d,std=%.2f), "
    "tf_timeout=%.3f, lidar_range=[%.2f, %.2f]@'%s', camera_range=[%.2f, %.2f]@'%s'",
    voxel_size_m_,
    min_lidar_pts_,
    min_color_pts_,
    enable_camera_geometry_fusion_ ? "true" : "false",
    min_camera_geometry_pts_,
    camera_geometry_weight_,
    camera_only_min_conf_,
    color_search_radius_,
    max_color_stddev_,
    max_sensor_offset_m_,
    color_time_tol_sec_,
    min_color_conf_,
    camera_buffer_size_,
    camera_buffer_max_age_sec_,
    sor_enabled_ ? "true" : "false",
    sor_mean_k_,
    sor_stddev_,
    tf_lookup_timeout_sec,
    lidar_min_range_m_,
    lidar_max_range_m_,
    lidar_origin_frame_.empty() ? "<cloud_origin>" : lidar_origin_frame_.c_str(),
    camera_min_range_m_,
    camera_max_range_m_,
    camera_origin_frame_.empty() ? "<cloud_origin>" : camera_origin_frame_.c_str());
  RCLCPP_INFO(
    get_logger(),
    "boundary witness mesh=%s(axis=%s,stride=%d,epsB=%.3f,epsR=%.3f,"
    "capacity=%.2f,min_gap=%.3f,adaptive=%s)",
    enable_boundary_witness_mesh_ ? "enabled" : "disabled",
    boundary_witness_axis_.c_str(),
    boundary_witness_frame_stride_,
    boundary_witness_eps_boundary_m_,
    boundary_witness_eps_resource_,
    boundary_witness_shared_capacity_,
    boundary_witness_min_gap_m_,
    boundary_witness_adaptive_control_ ? "true" : "false");
}

void CloudFusionNode::cameraCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  ++camera_received_count_;
  if (!msg) {
    return;
  }

  std::lock_guard<std::mutex> lock(camera_mutex_);
  camera_cloud_buffer_.push_back(std::move(msg));
  while (camera_cloud_buffer_.size() > camera_buffer_size_) {
    camera_cloud_buffer_.pop_front();
  }
}

bool CloudFusionNode::mergeClouds(
  const sensor_msgs::msg::PointCloud2 & lidar_cloud,
  const sensor_msgs::msg::PointCloud2 & camera_cloud,
  double camera_time_offset_sec,
  const BoundaryWitnessDecision & boundary_decision,
  sensor_msgs::msg::PointCloud2 & fused_cloud)
{
  pcl::PointCloud<pcl::PointXYZRGB> lidar_xyzrgb;
  pcl::PointCloud<pcl::PointXYZRGB> camera_xyzrgb;

  if (!toXYZRGBCloud(lidar_cloud, lidar_xyzrgb)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert lidar cloud to XYZRGB for fusion.");
    return false;
  }

  const FusionTuning tuning{
    voxel_size_m_,
    static_cast<u32>(min_lidar_pts_),
    static_cast<u32>(min_color_pts_),
    enable_camera_geometry_fusion_ && !boundary_decision.suppress_camera,
    static_cast<u32>(min_camera_geometry_pts_),
    color_search_radius_,
    max_color_stddev_,
    max_sensor_offset_m_ * boundary_decision.sensor_gap_multiplier,
    std::clamp(
      timeScore(camera_time_offset_sec, color_time_tol_sec_) *
      boundary_decision.frame_score_multiplier,
      0.0,
      1.0),
    std::clamp(min_color_conf_ * boundary_decision.min_conf_multiplier, 0.0, 1.0),
    camera_geometry_weight_,
    std::clamp(
      camera_only_min_conf_ * boundary_decision.min_conf_multiplier,
      0.0,
      1.0)};

  if (boundary_decision.adaptive) {
    RCLCPP_DEBUG_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(1, static_cast<int>(boundary_witness_log_period_sec_ * 1000.0)),
      "BWM adaptive fusion: min_conf=%.3f sensor_gap=%.3f frame_score=%.3f reason='%s'",
      tuning.min_conf,
      tuning.max_sensor_gap,
      tuning.frame_score,
      boundary_decision.reason.c_str());
  }

  const pcl::PointCloud<pcl::PointXYZRGB> * camera_ptr = nullptr;
  const bool need_camera_cloud =
    tuning.voxel <= 0.0 ||
    canUseCameraEvidence(tuning) ||
    (tuning.enable_camera_geometry && tuning.frame_score > 0.0);
  if (need_camera_cloud) {
    if (!toXYZRGBCloud(camera_cloud, camera_xyzrgb)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Cannot convert camera cloud to XYZRGB for fusion.");
      return false;
    }
    if (!hasRealColorSamples(camera_xyzrgb)) {
      ++camera_geometry_without_color_count_;
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "Camera cloud has no RGB fields; using camera geometry only for this frame.");
    }
    camera_ptr = &camera_xyzrgb;
  }

  auto fused_ptr = buildVoxelFusionCloud(lidar_xyzrgb, camera_ptr, tuning);

  // 体素层和元感知层已经完成融合判断；这里仅做可选离群体素剔除。
  fused_ptr = outlierFilteredCloud(
    fused_ptr,
    sor_enabled_,
    sor_mean_k_,
    sor_stddev_);

  toROSMsgWithRealColorOnly(*fused_ptr, fused_cloud);
  fused_cloud.header = lidar_cloud.header;
  return true;
}

bool CloudFusionNode::rangeFilter(
  const sensor_msgs::msg::PointCloud2 & input_cloud,
  double min_range_m,
  double max_range_m,
  const std::string & origin_frame,
  const char * source_name,
  sensor_msgs::msg::PointCloud2 & output_cloud)
{
  pcl::PointCloud<pcl::PointXYZRGB> input_xyzrgb;
  if (!toXYZRGBCloud(input_cloud, input_xyzrgb)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert %s cloud to XYZRGB for range filtering.",
      source_name);
    return false;
  }

  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_z = 0.0;
  bool apply_range_limits = true;

  if (!origin_frame.empty()) {
    // 距离阈值应围绕真实传感器原点计算，而不是围绕输出坐标系原点计算。
    apply_range_limits = transformer_->lookupFrameOrigin(
      input_cloud.header.frame_id,
      origin_frame,
      input_cloud.header.stamp,
      origin_x,
      origin_y,
      origin_z);
    if (!apply_range_limits) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Cannot resolve %s range origin frame '%s' in cloud frame '%s'; skipping distance limits.",
        source_name,
        origin_frame.c_str(),
        input_cloud.header.frame_id.c_str());
    }
  }

  const auto filtered = rangeFilteredCloud(
    input_xyzrgb,
    min_range_m,
    max_range_m,
    apply_range_limits,
    origin_x,
    origin_y,
    origin_z);
  toROSMsgWithRealColorOnly(*filtered, output_cloud);
  output_cloud.header = input_cloud.header;
  return true;
}

bool CloudFusionNode::postprocessSingle(
  const sensor_msgs::msg::PointCloud2 & input_cloud,
  sensor_msgs::msg::PointCloud2 & output_cloud)
{
  pcl::PointCloud<pcl::PointXYZRGB> input_xyzrgb;
  if (!toXYZRGBCloud(input_cloud, input_xyzrgb)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Cannot convert single-source cloud to XYZRGB.");
    return false;
  }

  const FusionTuning tuning{
    voxel_size_m_,
    static_cast<u32>(min_lidar_pts_),
    static_cast<u32>(min_color_pts_),
    false,
    static_cast<u32>(min_camera_geometry_pts_),
    color_search_radius_,
    max_color_stddev_,
    max_sensor_offset_m_,
    1.0,
    min_color_conf_,
    camera_geometry_weight_,
    camera_only_min_conf_};
  auto working = buildVoxelFusionCloud(input_xyzrgb, nullptr, tuning);
  working = outlierFilteredCloud(
    working,
    sor_enabled_,
    sor_mean_k_,
    sor_stddev_);

  toROSMsgWithRealColorOnly(*working, output_cloud);
  output_cloud.header = input_cloud.header;
  return true;
}

void CloudFusionNode::lidarCloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  const auto callback_start = std::chrono::steady_clock::now();
  ++lidar_received_count_;

  sensor_msgs::msg::PointCloud2 range_filtered_lidar;
  const auto * lidar_input = msg.get();
  if (rangeFilter(
      *msg,
      lidar_min_range_m_,
      lidar_max_range_m_,
      lidar_origin_frame_,
      "lidar",
      range_filtered_lidar))
  {
    lidar_input = &range_filtered_lidar;
  }

  sensor_msgs::msg::PointCloud2 transformed_lidar;
  const sensor_msgs::msg::PointCloud2 * lidar_cloud = lidar_input;
  if (!output_frame_id_.empty() && lidar_input->header.frame_id != output_frame_id_) {
    if (!transformer_->transform(*lidar_input, output_frame_id_, transformed_lidar)) {
      return;
    }
    lidar_cloud = &transformed_lidar;
  }

  sensor_msgs::msg::PointCloud2::ConstSharedPtr camera_snapshot;
  bool use_camera = false;
  double camera_time_offset_sec = 0.0;

  if (enable_camera_fusion_) {
    // 只在互斥区里选择共享指针；后续 TF 和 PCL 处理都使用同一帧只读点云。
    std::lock_guard<std::mutex> lock(camera_mutex_);
    const rclcpp::Time lidar_stamp(msg->header.stamp);
    if (camera_buffer_max_age_sec_ > 0.0) {
      camera_cloud_buffer_.erase(
        std::remove_if(
          camera_cloud_buffer_.begin(),
          camera_cloud_buffer_.end(),
          [lidar_stamp, this](const auto & cloud) {
            if (!cloud) {
              return true;
            }
            const rclcpp::Time camera_stamp(cloud->header.stamp);
            return (lidar_stamp - camera_stamp).seconds() > camera_buffer_max_age_sec_;
          }),
        camera_cloud_buffer_.end());
    }

    if (camera_cloud_buffer_.empty()) {
      ++unmatched_no_camera_count_;
    } else {
      std::vector<rclcpp::Time> camera_stamps;
      camera_stamps.reserve(camera_cloud_buffer_.size());
      for (const auto & cloud : camera_cloud_buffer_) {
        camera_stamps.emplace_back(cloud->header.stamp);
      }

      const auto selected_index = sync_policy_.selectClosest(lidar_stamp, camera_stamps);
      if (selected_index.has_value()) {
        const auto & selected = camera_cloud_buffer_[*selected_index];
        const rclcpp::Time camera_stamp(selected->header.stamp);
        camera_time_offset_sec =
          std::abs(static_cast<double>((camera_stamp - lidar_stamp).nanoseconds())) * 1.0e-9;
        camera_snapshot = selected;
        use_camera = true;
      } else {
        ++unmatched_out_of_sync_count_;
      }
    }
  }
  if (enable_camera_fusion_ && !use_camera) {
    ++unmatched_lidar_count_;
  }

  sensor_msgs::msg::PointCloud2 output_cloud;
  sensor_msgs::msg::PointCloud2 boundary_camera_cloud;
  const sensor_msgs::msg::PointCloud2 * boundary_camera_cloud_ptr = nullptr;
  BoundaryWitnessDecision boundary_decision;
  if (use_camera) {
    sensor_msgs::msg::PointCloud2 range_filtered_camera;
    sensor_msgs::msg::PointCloud2 transformed_camera;
    // 相机和雷达分别先按各自原点过滤，再统一变换到雷达输出帧做融合。
    const bool camera_ready = rangeFilter(
      *camera_snapshot,
      camera_min_range_m_,
      camera_max_range_m_,
      camera_origin_frame_,
      "camera",
      range_filtered_camera) &&
      transformer_->transform(
      range_filtered_camera, lidar_cloud->header.frame_id,
      transformed_camera);
    if (!camera_ready) {
      ++camera_tf_failure_count_;
    }
    if (camera_ready) {
      boundary_camera_cloud = transformed_camera;
      boundary_camera_cloud_ptr = &boundary_camera_cloud;
      boundary_decision = analyzeBoundaryWitnessMesh(
        *lidar_cloud,
        boundary_camera_cloud_ptr,
        camera_time_offset_sec);
    }
    if (boundary_decision.suppress_camera) {
      ++boundary_witness_suppressed_camera_count_;
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        std::max(1, static_cast<int>(boundary_witness_log_period_sec_ * 1000.0)),
        "BWM suppressed camera fusion: suppressed=%" PRIu64 " reason='%s'",
        static_cast<std::uint64_t>(boundary_witness_suppressed_camera_count_),
        boundary_decision.reason.c_str());
      if (!postprocessSingle(*lidar_cloud, output_cloud)) {
        output_cloud = *lidar_cloud;
      }
    } else {
      const bool merged_with_camera =
        camera_ready &&
        mergeClouds(
        *lidar_cloud,
        transformed_camera,
        camera_time_offset_sec,
        boundary_decision,
        output_cloud);

      if (merged_with_camera) {
        output_cloud.header.stamp = msg->header.stamp;
        output_cloud.header.frame_id = lidar_cloud->header.frame_id;
      } else {
        if (camera_ready) {
          ++fusion_failure_count_;
        }
        // 相机侧失败不影响主雷达链路，退化为单源点云输出。
        if (!postprocessSingle(*lidar_cloud, output_cloud)) {
          output_cloud = *lidar_cloud;
        }
      }
    }
  } else {
    if (!postprocessSingle(*lidar_cloud, output_cloud)) {
      output_cloud = *lidar_cloud;
    }
  }

  fused_cloud_pub_->publish(output_cloud);
  ++fused_published_count_;
  const auto process_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - callback_start).count();
  if (log_period_sec_ > 0.0) {
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(
        1,
        static_cast<int>(log_period_sec_ * 1000.0)),
      "融合统计: lidar=%" PRIu64 " camera=%" PRIu64 " published=%" PRIu64
      " unmatched=%" PRIu64 "(none=%" PRIu64 ",sync=%" PRIu64 ")"
      " camera_tf_fail=%" PRIu64 " fusion_fail=%" PRIu64 " no_rgb=%" PRIu64
      " output_points=%u process_ms=%.2f bwm_adaptive=%" PRIu64
      " bwm_suppressed=%" PRIu64,
      static_cast<std::uint64_t>(lidar_received_count_),
      static_cast<std::uint64_t>(camera_received_count_),
      static_cast<std::uint64_t>(fused_published_count_),
      static_cast<std::uint64_t>(unmatched_lidar_count_),
      static_cast<std::uint64_t>(unmatched_no_camera_count_),
      static_cast<std::uint64_t>(unmatched_out_of_sync_count_),
      static_cast<std::uint64_t>(camera_tf_failure_count_),
      static_cast<std::uint64_t>(fusion_failure_count_),
      static_cast<std::uint64_t>(camera_geometry_without_color_count_),
      output_cloud.width * output_cloud.height,
      process_ms,
      static_cast<std::uint64_t>(boundary_witness_adaptive_frame_count_),
      static_cast<std::uint64_t>(boundary_witness_suppressed_camera_count_));
  }
  publishModelCloud(output_cloud);
}

CloudFusionNode::BoundaryWitnessDecision CloudFusionNode::analyzeBoundaryWitnessMesh(
  const sensor_msgs::msg::PointCloud2 & lidar_cloud,
  const sensor_msgs::msg::PointCloud2 * camera_cloud,
  double camera_time_offset_sec)
{
  BoundaryWitnessDecision decision;
  if (!enable_boundary_witness_mesh_ || camera_cloud == nullptr) {
    return decision;
  }

  const bool scan_frame =
    boundary_witness_frame_stride_ <= 1 ||
    fused_published_count_ % static_cast<u64>(boundary_witness_frame_stride_) == 0U;
  if (!scan_frame) {
    if (boundary_witness_adaptive_control_ && boundary_witness_cooldown_remaining_ > 0) {
      decision = boundary_witness_last_decision_;
      decision.scanned = false;
      decision.adaptive = true;
      decision.reason = boundary_witness_last_decision_.reason + " (cooldown)";
      --boundary_witness_cooldown_remaining_;
      ++boundary_witness_adaptive_frame_count_;
      return decision;
    }
    return decision;
  }

  decision.scanned = true;
  std::vector<bw::EdgeNode> edges;
  std::map<int, int> default_plan;
  size_t camera_point_count = 0U;

  const auto lidar_summary = summarizeBoundaryWitnessCloud(
    lidar_cloud,
    boundary_witness_resource_points_,
    boundary_witness_min_support_points_,
    1.0);
  if (lidar_summary.valid) {
    bw::EdgeNode lidar_edge(0, "lidar", 1);
    addRuntimeBoundaryWitnessPlans(
      lidar_edge,
      lidar_summary.step,
      boundary_witness_axis_,
      boundary_witness_shrink_ratio_,
      boundary_witness_min_gap_m_,
      -1.0);
    default_plan[lidar_edge.id()] = 0;
    edges.push_back(lidar_edge);
  }

  if (camera_cloud != nullptr) {
    const double camera_safety_scale = timeScore(camera_time_offset_sec, color_time_tol_sec_);
    const auto camera_summary = summarizeBoundaryWitnessCloud(
      *camera_cloud,
      boundary_witness_resource_points_,
      boundary_witness_min_support_points_,
      camera_safety_scale);
    if (camera_summary.valid) {
      camera_point_count = camera_summary.point_count;
      bw::EdgeNode camera_edge(1, "camera", 1);
      addRuntimeBoundaryWitnessPlans(
        camera_edge,
        camera_summary.step,
        boundary_witness_axis_,
        boundary_witness_shrink_ratio_,
        boundary_witness_min_gap_m_,
        1.0);
      default_plan[camera_edge.id()] = 0;
      edges.push_back(camera_edge);
    }
  }

  if (edges.size() < 2U) {
    return decision;
  }

  ++boundary_witness_scan_count_;
  std::vector<bw::WitnessSketch> sketches;
  sketches.reserve(edges.size());
  for (const auto & edge : edges) {
    sketches.push_back(
      edge.buildSoundSketch(
        default_plan.at(edge.id()),
        boundary_witness_eps_boundary_m_,
        boundary_witness_eps_resource_));
  }

  bw::CloudCoordinator coordinator(
    boundary_witness_shared_capacity_,
    boundary_witness_min_gap_m_,
    boundary_witness_weak_safety_threshold_);
  const auto conflicts = coordinator.detectConflicts(sketches);
  if (conflicts.empty()) {
    boundary_witness_cooldown_remaining_ = 0;
    boundary_witness_last_decision_ = BoundaryWitnessDecision{};
    RCLCPP_DEBUG_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(1, static_cast<int>(boundary_witness_log_period_sec_ * 1000.0)),
      "Boundary Witness Mesh scan ok: scans=%" PRIu64
      " lidar_points=%zu camera_points=%zu axis=%s",
      static_cast<std::uint64_t>(boundary_witness_scan_count_),
      lidar_summary.point_count,
      camera_point_count,
      boundary_witness_axis_.c_str());
    return decision;
  }

  decision.conflict = true;
  ++boundary_witness_conflict_count_;
  const auto frontier = coordinator.exactificationFrontier(conflicts);
  std::map<int, std::vector<bw::ExactWitness>> exacts;
  for (int edge_id : frontier) {
    for (const auto & edge : edges) {
      if (edge.id() == edge_id) {
        for (const auto & plan : edge.candidates()) {
          exacts[edge_id].push_back(edge.buildExactWitness(plan.plan_id));
        }
      }
    }
  }
  const auto policy = coordinator.synthesize(edges, conflicts, exacts, default_plan);
  const double resource_pressure = maxBoundaryWitnessResourcePressure(sketches);

  std::ostringstream cert_summary;
  for (size_t i = 0; i < conflicts.size(); ++i) {
    if (i > 0U) {
      cert_summary << "; ";
    }
    cert_summary << conflicts[i].edge_a << "v" << conflicts[i].edge_b << "@["
                 << bw::joinInts(conflicts[i].risky_steps) << "]";
  }

  decision.adaptive = boundary_witness_adaptive_control_;
  if (decision.adaptive) {
    decision.min_conf_multiplier = boundary_witness_conflict_min_conf_multiplier_;
    decision.sensor_gap_multiplier = boundary_witness_conflict_sensor_gap_multiplier_;
    decision.frame_score_multiplier = 0.75;
  }
  decision.objective = policy.objective;
  decision.total_shrink = policy.total_shrink;
  const double assignment_count = std::max<size_t>(1U, policy.assignments.size());
  const double avg_shrink = policy.feasible ? policy.total_shrink / assignment_count :
    std::numeric_limits<double>::infinity();
  decision.suppress_camera = decision.adaptive &&
    (!policy.feasible ||
    avg_shrink >= boundary_witness_hard_skip_shrink_m_ ||
    resource_pressure >= boundary_witness_hard_skip_resource_);

  std::ostringstream reason;
  reason << "certs={" << cert_summary.str() << "}, resource=" << resource_pressure
         << ", avg_shrink=" << avg_shrink;
  decision.reason = reason.str();

  if (decision.adaptive) {
    boundary_witness_last_decision_ = decision;
    boundary_witness_cooldown_remaining_ = boundary_witness_adaptive_cooldown_frames_;
    ++boundary_witness_adaptive_frame_count_;
  }

  if (policy.feasible) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(
        1,
        static_cast<int>(boundary_witness_log_period_sec_ * 1000.0)),
      "Boundary Witness Mesh conflict: scans=%" PRIu64 " conflicts=%" PRIu64
      " certs={%s}, exact_edges=%d, objective=%.3f, shrink=%.3f, "
      "resource=%.3f, adaptive=%s, suppress_camera=%s, assignments={%s}",
      static_cast<std::uint64_t>(boundary_witness_scan_count_),
      static_cast<std::uint64_t>(boundary_witness_conflict_count_),
      cert_summary.str().c_str(),
      policy.exact_messages,
      policy.objective,
      policy.total_shrink,
      resource_pressure,
      decision.adaptive ? "true" : "false",
      decision.suppress_camera ? "true" : "false",
      summarizeBoundaryWitnessAssignments(policy).c_str());
  } else {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      std::max(1, static_cast<int>(boundary_witness_log_period_sec_ * 1000.0)),
      "Boundary Witness Mesh conflict has no feasible separator: scans=%" PRIu64
      " conflicts=%" PRIu64 " "
      "certs={%s}",
      static_cast<std::uint64_t>(boundary_witness_scan_count_),
      static_cast<std::uint64_t>(boundary_witness_conflict_count_),
      cert_summary.str().c_str());
  }
  return decision;
}

void CloudFusionNode::publishModelCloud(const sensor_msgs::msg::PointCloud2 & cloud)
{
  if (!publish_model_cloud_ || !model_cloud_pub_) {
    return;
  }

  robot_interfaces::msg::ModelCloud model_cloud;
  model_cloud.header = cloud.header;
  model_cloud.cloud = cloud;
  model_cloud.cloud_type = cloud_type_;
  model_cloud.cloud_id = cloud_id_++;
  model_cloud_pub_->publish(std::move(model_cloud));
}

}  // namespace cloud_fusion_pkg

#ifndef CLOUD_FUSION_PKG_DISABLE_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cloud_fusion_pkg::CloudFusionNode>());
  rclcpp::shutdown();
  return 0;
}
#endif

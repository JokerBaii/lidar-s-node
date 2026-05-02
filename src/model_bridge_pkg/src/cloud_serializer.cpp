#include "model_bridge_pkg/cloud_serializer.hpp"

#include <algorithm>
#include <sstream>
#include <string>

namespace model_bridge_pkg
{

namespace
{

void appendUint32BE(std::vector<u8> & output, u32 value)
{
  // 包头长度固定使用网络字节序，便于非 C++ 客户端按同一协议解析。
  output.push_back(static_cast<u8>((value >> 24) & 0xff));
  output.push_back(static_cast<u8>((value >> 16) & 0xff));
  output.push_back(static_cast<u8>((value >> 8) & 0xff));
  output.push_back(static_cast<u8>(value & 0xff));
}

u32 crc32(const std::vector<u8> & data)
{
  // CRC 只覆盖 payload，接收端可以先读完 header 再校验点云原始字节。
  u32 crc = 0xffffffffU;
  for (const auto byte : data) {
    crc ^= static_cast<u32>(byte);
    for (int bit = 0; bit < 8; ++bit) {
      const u32 mask = 0U - (crc & 1U);
      crc = (crc >> 1U) ^ (0xedb88320U & mask);
    }
  }
  return ~crc;
}

std::string sanitize(std::string value)
{
  // header 是逐行文本格式，字段值里的换行必须去掉，否则会破坏键值解析。
  std::replace(value.begin(), value.end(), '\n', ' ');
  std::replace(value.begin(), value.end(), '\r', ' ');
  return value;
}

std::string fieldsToString(const sensor_msgs::msg::PointCloud2 & cloud)
{
  std::ostringstream out;
  for (std::size_t i = 0; i < cloud.fields.size(); ++i) {
    const auto & field = cloud.fields[i];
    if (i != 0U) {
      out << ';';
    }
    out << sanitize(field.name) << ':' << field.offset << ':'
        << static_cast<int>(field.datatype) << ':' << field.count;
  }
  return out.str();
}

}  // namespace

std::vector<u8> CloudSerializer::serialize(
  const robot_interfaces::msg::ModelCloud & msg)
{
  const auto & cloud = msg.cloud;

  std::ostringstream header;
  header << "magic=MSMP\n";
  header << "version=1\n";
  header << "cloud_id=" << msg.cloud_id << '\n';
  header << "cloud_type=" << sanitize(msg.cloud_type) << '\n';
  header << "stamp_sec=" << msg.header.stamp.sec << '\n';
  header << "stamp_nanosec=" << msg.header.stamp.nanosec << '\n';
  header << "frame_id=" << sanitize(msg.header.frame_id) << '\n';
  header << "height=" << cloud.height << '\n';
  header << "width=" << cloud.width << '\n';
  header << "point_step=" << cloud.point_step << '\n';
  header << "row_step=" << cloud.row_step << '\n';
  header << "is_bigendian=" << (cloud.is_bigendian ? 1 : 0) << '\n';
  header << "is_dense=" << (cloud.is_dense ? 1 : 0) << '\n';
  header << "fields=" << fieldsToString(cloud) << '\n';
  header << "payload_bytes=" << cloud.data.size() << '\n';
  header << "payload_crc32=" << crc32(cloud.data) << '\n';

  const auto header_text = header.str();

  std::vector<u8> packet;
  packet.reserve(sizeof(u32) + header_text.size() + cloud.data.size());
  // 数据包格式: 4 字节 header 长度 + UTF-8 文本 header + PointCloud2 原始 data。
  appendUint32BE(packet, static_cast<u32>(header_text.size()));
  packet.insert(packet.end(), header_text.begin(), header_text.end());
  packet.insert(packet.end(), cloud.data.begin(), cloud.data.end());
  return packet;
}

robot_interfaces::msg::ModelCloud CloudSerializer::fromPointCloud(
  const sensor_msgs::msg::PointCloud2 & cloud,
  const std::string & cloud_type,
  u32 cloud_id)
{
  robot_interfaces::msg::ModelCloud model_cloud;
  model_cloud.header = cloud.header;
  model_cloud.cloud = cloud;
  model_cloud.cloud_type = cloud_type;
  model_cloud.cloud_id = cloud_id;
  return model_cloud;
}

}  // namespace model_bridge_pkg

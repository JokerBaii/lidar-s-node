#include "model_bridge_pkg/cloud_serializer.hpp"

#include <algorithm>
#include <sstream>
#include <string>

namespace model_bridge_pkg
{

namespace
{

void appendUint32BE(std::vector<uint8_t> & output, uint32_t value)
{
  output.push_back(static_cast<uint8_t>((value >> 24) & 0xff));
  output.push_back(static_cast<uint8_t>((value >> 16) & 0xff));
  output.push_back(static_cast<uint8_t>((value >> 8) & 0xff));
  output.push_back(static_cast<uint8_t>(value & 0xff));
}

std::string sanitize(std::string value)
{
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

std::vector<uint8_t> CloudSerializer::serialize(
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

  const auto header_text = header.str();

  std::vector<uint8_t> packet;
  packet.reserve(sizeof(uint32_t) + header_text.size() + cloud.data.size());
  appendUint32BE(packet, static_cast<uint32_t>(header_text.size()));
  packet.insert(packet.end(), header_text.begin(), header_text.end());
  packet.insert(packet.end(), cloud.data.begin(), cloud.data.end());
  return packet;
}

robot_interfaces::msg::ModelCloud CloudSerializer::fromPointCloud(
  const sensor_msgs::msg::PointCloud2 & cloud,
  const std::string & cloud_type,
  uint32_t cloud_id)
{
  robot_interfaces::msg::ModelCloud model_cloud;
  model_cloud.header = cloud.header;
  model_cloud.cloud = cloud;
  model_cloud.cloud_type = cloud_type;
  model_cloud.cloud_id = cloud_id;
  return model_cloud;
}

}  // namespace model_bridge_pkg

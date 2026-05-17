#include <cstddef>
#include <cstdint>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "model_bridge_pkg/cloud_serializer.hpp"

namespace
{

model_bridge_pkg::u32 readUint32BE(const std::vector<model_bridge_pkg::u8> & packet)
{
  return (static_cast<model_bridge_pkg::u32>(packet[0]) << 24U) |
         (static_cast<model_bridge_pkg::u32>(packet[1]) << 16U) |
         (static_cast<model_bridge_pkg::u32>(packet[2]) << 8U) |
         static_cast<model_bridge_pkg::u32>(packet[3]);
}

model_bridge_pkg::u32 crc32(const std::vector<model_bridge_pkg::u8> & data)
{
  model_bridge_pkg::u32 crc = 0xffffffffU;
  for (const auto byte : data) {
    crc ^= static_cast<model_bridge_pkg::u32>(byte);
    for (int bit = 0; bit < 8; ++bit) {
      const model_bridge_pkg::u32 mask = 0U - (crc & 1U);
      crc = (crc >> 1U) ^ (0xedb88320U & mask);
    }
  }
  return ~crc;
}

std::map<std::string, std::string> parseHeader(const std::string & header)
{
  std::map<std::string, std::string> fields;
  std::istringstream input(header);
  std::string line;
  while (std::getline(input, line)) {
    const auto split = line.find('=');
    if (split == std::string::npos) {
      continue;
    }
    fields[line.substr(0, split)] = line.substr(split + 1U);
  }
  return fields;
}

sensor_msgs::msg::PointField makeFloatField(const std::string & name, std::uint32_t offset)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field.count = 1U;
  return field;
}

sensor_msgs::msg::PointCloud2 makeCloud()
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp.sec = 12;
  cloud.header.stamp.nanosec = 345U;
  cloud.header.frame_id = "camera\nframe";
  cloud.height = 1U;
  cloud.width = 2U;
  cloud.fields = {makeFloatField("x", 0U), makeFloatField("y", 4U)};
  cloud.is_bigendian = false;
  cloud.point_step = 8U;
  cloud.row_step = 16U;
  cloud.is_dense = true;
  cloud.data = {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U,
    8U, 9U, 10U, 11U, 12U, 13U, 14U, 15U};
  return cloud;
}

}  // namespace

TEST(CloudSerializerTest, SerializesHeaderLengthHeaderFieldsAndPayload)
{
  robot_interfaces::msg::ModelCloud msg;
  msg.header.stamp.sec = 12;
  msg.header.stamp.nanosec = 345U;
  msg.header.frame_id = "camera\nframe";
  msg.cloud = makeCloud();
  msg.cloud_type = "fused\rcloud";
  msg.cloud_id = 42U;

  const auto packet = model_bridge_pkg::CloudSerializer::serialize(msg);

  ASSERT_GE(packet.size(), 4U);
  const auto header_size = static_cast<std::size_t>(readUint32BE(packet));
  ASSERT_EQ(packet.size(), 4U + header_size + msg.cloud.data.size());

  const std::string header(packet.begin() + 4, packet.begin() + 4 + header_size);
  const auto header_fields = parseHeader(header);
  EXPECT_EQ(header_fields.at("magic"), "MSMP");
  EXPECT_EQ(header_fields.at("version"), "1");
  EXPECT_EQ(header_fields.at("cloud_id"), "42");
  EXPECT_EQ(header_fields.at("cloud_type"), "fused cloud");
  EXPECT_EQ(header_fields.at("frame_id"), "camera frame");
  EXPECT_EQ(header_fields.at("height"), "1");
  EXPECT_EQ(header_fields.at("width"), "2");
  EXPECT_EQ(header_fields.at("point_step"), "8");
  EXPECT_EQ(header_fields.at("row_step"), "16");
  EXPECT_EQ(header_fields.at("payload_bytes"), std::to_string(msg.cloud.data.size()));
  EXPECT_EQ(header_fields.at("payload_crc32"), std::to_string(crc32(msg.cloud.data)));
  EXPECT_EQ(header_fields.at("fields"), "x:0:7:1;y:4:7:1");

  const std::vector<model_bridge_pkg::u8> payload(
    packet.begin() + 4 + header_size,
    packet.end());
  EXPECT_EQ(payload, msg.cloud.data);
}

TEST(CloudSerializerTest, WrapsPointCloudWithoutChangingPayload)
{
  const auto cloud = makeCloud();
  const auto wrapped =
    model_bridge_pkg::CloudSerializer::fromPointCloud(cloud, "raw_pointcloud2", 7U);

  EXPECT_EQ(wrapped.header, cloud.header);
  EXPECT_EQ(wrapped.cloud, cloud);
  EXPECT_EQ(wrapped.cloud_type, "raw_pointcloud2");
  EXPECT_EQ(wrapped.cloud_id, 7U);
}

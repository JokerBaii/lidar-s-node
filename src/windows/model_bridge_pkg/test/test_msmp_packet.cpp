#include <cstddef>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "model_bridge_pkg/cloud_serializer.hpp"
#include "model_bridge_pkg/msmp_packet.hpp"
#include "model_bridge_pkg/tcp_sender.hpp"

#ifndef _WIN32
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace
{

sensor_msgs::msg::PointField makeFloatField(const std::string & name, std::uint32_t offset)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field.count = 1U;
  return field;
}

sensor_msgs::msg::PointCloud2 makeValidCloud()
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp.sec = 12;
  cloud.header.stamp.nanosec = 345U;
  cloud.header.frame_id = "map";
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

std::vector<model_bridge_pkg::u8> makePacket()
{
  const auto cloud = makeValidCloud();
  const auto model_cloud =
    model_bridge_pkg::CloudSerializer::fromPointCloud(cloud, "fused_cloud", 9U);
  return model_bridge_pkg::CloudSerializer::serialize(model_cloud);
}

}  // namespace

TEST(MsmpPacketTest, ParsesAndValidatesSerializedPacket)
{
  const auto packet = makePacket();

  model_bridge_pkg::MsmpPacketInfo info;
  std::string error;
  ASSERT_TRUE(model_bridge_pkg::parseMsmpPacket(packet, info, error)) << error;

  EXPECT_EQ(info.header.at("magic"), "MSMP");
  EXPECT_EQ(info.header.at("version"), "1");
  EXPECT_EQ(info.header.at("cloud_id"), "9");
  EXPECT_EQ(info.header.at("cloud_type"), "fused_cloud");
  EXPECT_EQ(info.header.at("payload_bytes"), std::to_string(info.payload.size()));
  EXPECT_EQ(info.payload, makeValidCloud().data);
}

TEST(MsmpPacketTest, RejectsCorruptedPayloadCrc)
{
  auto packet = makePacket();
  ASSERT_FALSE(packet.empty());
  packet.back() ^= 0xffU;

  model_bridge_pkg::MsmpPacketInfo info;
  std::string error;
  EXPECT_FALSE(model_bridge_pkg::parseMsmpPacket(packet, info, error));
  EXPECT_EQ(error, "payload CRC32 mismatch");
}

#ifndef _WIN32
TEST(TcpSenderLoopbackTest, SendsParseableMsmpPacket)
{
  const int server_fd = ::socket(AF_INET, SOCK_STREAM, 0);
  ASSERT_GE(server_fd, 0);

  const int yes = 1;
  ASSERT_EQ(::setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes)), 0);

  sockaddr_in addr {};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = 0;
  ASSERT_EQ(::bind(server_fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)), 0);
  ASSERT_EQ(::listen(server_fd, 1), 0);

  socklen_t addr_len = sizeof(addr);
  ASSERT_EQ(::getsockname(server_fd, reinterpret_cast<sockaddr *>(&addr), &addr_len), 0);
  const auto port = static_cast<model_bridge_pkg::u16>(ntohs(addr.sin_port));

  std::vector<model_bridge_pkg::u8> received;
  std::thread server_thread([server_fd, &received]() {
      const int client_fd = ::accept(server_fd, nullptr, nullptr);
      if (client_fd >= 0) {
        std::vector<model_bridge_pkg::u8> buffer(4096U);
        while (true) {
          const auto count = ::recv(client_fd, buffer.data(), buffer.size(), 0);
          if (count <= 0) {
            break;
          }
          received.insert(
            received.end(),
            buffer.begin(),
            buffer.begin() + static_cast<std::ptrdiff_t>(count));
        }
        ::close(client_fd);
      }
      ::close(server_fd);
    });

  const auto packet = makePacket();
  model_bridge_pkg::TcpSender sender;
  sender.configure("127.0.0.1", port);
  EXPECT_TRUE(sender.send(packet));
  sender.close();
  server_thread.join();

  model_bridge_pkg::MsmpPacketInfo info;
  std::string error;
  ASSERT_TRUE(model_bridge_pkg::parseMsmpPacket(received, info, error)) << error;
  EXPECT_EQ(info.header.at("cloud_id"), "9");
  EXPECT_EQ(info.payload, makeValidCloud().data);
}
#endif

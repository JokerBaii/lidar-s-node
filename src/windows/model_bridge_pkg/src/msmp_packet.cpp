#include "model_bridge_pkg/msmp_packet.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace model_bridge_pkg
{

namespace
{

u32 readUint32BE(const std::vector<u8> & data)
{
  return (static_cast<u32>(data[0]) << 24U) |
         (static_cast<u32>(data[1]) << 16U) |
         (static_cast<u32>(data[2]) << 8U) |
         static_cast<u32>(data[3]);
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

bool requireField(
  const std::map<std::string, std::string> & fields,
  const std::string & name,
  std::string & error)
{
  if (fields.find(name) != fields.end()) {
    return true;
  }
  error = "missing header field '" + name + "'";
  return false;
}

bool parseUnsignedField(
  const std::map<std::string, std::string> & fields,
  const std::string & name,
  std::uint64_t & value,
  std::string & error)
{
  if (!requireField(fields, name, error)) {
    return false;
  }

  try {
    std::size_t consumed = 0U;
    const auto parsed = std::stoull(fields.at(name), &consumed, 10);
    if (consumed != fields.at(name).size()) {
      error = "invalid numeric header field '" + name + "'";
      return false;
    }
    value = parsed;
    return true;
  } catch (const std::exception &) {
    error = "invalid numeric header field '" + name + "'";
    return false;
  }
}

bool checkedProduct(
  std::uint64_t lhs,
  std::uint64_t rhs,
  std::uint64_t & product)
{
  if (lhs != 0U && rhs > std::numeric_limits<std::uint64_t>::max() / lhs) {
    return false;
  }
  product = lhs * rhs;
  return true;
}

}  // namespace

u32 msmpCrc32(const std::vector<u8> & data)
{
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

bool parseMsmpPacket(
  const std::vector<u8> & packet,
  MsmpPacketInfo & info,
  std::string & error)
{
  info = MsmpPacketInfo{};
  error.clear();

  if (packet.size() < 4U) {
    error = "packet shorter than MSMP header length prefix";
    return false;
  }

  const auto header_size = static_cast<std::size_t>(readUint32BE(packet));
  if (header_size == 0U || header_size > packet.size() - 4U) {
    error = "invalid MSMP header length";
    return false;
  }

  const std::string header_text(packet.begin() + 4, packet.begin() + 4 + header_size);
  auto header = parseHeader(header_text);

  if (!requireField(header, "magic", error) || header["magic"] != "MSMP") {
    if (error.empty()) {
      error = "invalid MSMP magic";
    }
    return false;
  }
  if (!requireField(header, "version", error) || header["version"] != "1") {
    if (error.empty()) {
      error = "unsupported MSMP version";
    }
    return false;
  }
  if (!requireField(header, "fields", error) || header["fields"].empty()) {
    if (error.empty()) {
      error = "empty PointCloud2 fields layout";
    }
    return false;
  }

  std::uint64_t payload_bytes = 0U;
  std::uint64_t payload_crc = 0U;
  std::uint64_t height = 0U;
  std::uint64_t width = 0U;
  std::uint64_t point_step = 0U;
  std::uint64_t row_step = 0U;
  if (!parseUnsignedField(header, "payload_bytes", payload_bytes, error) ||
    !parseUnsignedField(header, "payload_crc32", payload_crc, error) ||
    !parseUnsignedField(header, "height", height, error) ||
    !parseUnsignedField(header, "width", width, error) ||
    !parseUnsignedField(header, "point_step", point_step, error) ||
    !parseUnsignedField(header, "row_step", row_step, error))
  {
    return false;
  }

  const auto payload_offset = 4U + header_size;
  const auto actual_payload_bytes = packet.size() - payload_offset;
  if (payload_bytes != actual_payload_bytes) {
    error = "payload byte count does not match header";
    return false;
  }

  std::vector<u8> payload(packet.begin() + payload_offset, packet.end());
  if (payload_crc > std::numeric_limits<u32>::max() ||
    static_cast<u32>(payload_crc) != msmpCrc32(payload))
  {
    error = "payload CRC32 mismatch";
    return false;
  }

  if (payload_bytes > 0U) {
    if (height == 0U || width == 0U || point_step == 0U || row_step == 0U) {
      error = "nonempty payload has invalid PointCloud2 dimensions";
      return false;
    }

    std::uint64_t min_row_bytes = 0U;
    if (!checkedProduct(width, point_step, min_row_bytes) || min_row_bytes > row_step) {
      error = "PointCloud2 row_step is smaller than width * point_step";
      return false;
    }

    std::uint64_t expected_payload_bytes = 0U;
    if (!checkedProduct(height, row_step, expected_payload_bytes) ||
      expected_payload_bytes != payload_bytes)
    {
      error = "PointCloud2 row_step * height does not match payload size";
      return false;
    }
  }

  info.header = std::move(header);
  info.payload = std::move(payload);
  return true;
}

}  // namespace model_bridge_pkg

#pragma once

#include <map>
#include <string>
#include <vector>

#include "model_bridge_pkg/types.hpp"

namespace model_bridge_pkg
{

struct MsmpPacketInfo
{
  std::map<std::string, std::string> header;
  std::vector<u8> payload;
};

u32 msmpCrc32(const std::vector<u8> & data);

bool parseMsmpPacket(
  const std::vector<u8> & packet,
  MsmpPacketInfo & info,
  std::string & error);

}  // namespace model_bridge_pkg

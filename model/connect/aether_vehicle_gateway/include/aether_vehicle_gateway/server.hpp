#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace aether_vehicle_gateway
{
class Api;

class Server
{
public:
  Server(Api & api, const std::vector<std::string> & addresses, std::uint16_t port,
    const std::filesystem::path & directory, const std::vector<std::string> & interfaces,
    bool automatic, bool publish_discovery);
  ~Server();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}

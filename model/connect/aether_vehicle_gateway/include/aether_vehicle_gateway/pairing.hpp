#pragma once

#include "aether_vehicle_gateway/store.hpp"

#include <chrono>
#include <deque>
#include <string>
#include <unordered_map>

namespace aether_vehicle_gateway
{
class Pairing
{
public:
  struct Start
  {
    std::string exchange_id, ke2, error;
  };

  static bool enabled(Store & store);
  Start start(Store & store, const std::string & vehicle, const std::string & terminal,
    const std::string & fingerprint, const std::string & ke1);
  bool finish(Store & store, const std::string & vehicle, const std::string & terminal,
    const std::string & exchange, const std::string & ke3);

private:
  using Clock = std::chrono::steady_clock;
  struct Exchange
  {
    std::string terminal, generation, context, state;
    Clock::time_point expires;
  };
  std::string generation_, registration_;
  std::deque<Clock::time_point> attempts_;
  std::unordered_map<std::string, Exchange> exchanges_;
};
}

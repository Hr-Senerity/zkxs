#include "aether_vehicle_gateway/pairing.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>

namespace
{
struct Bytes
{
  const char * data;
  std::size_t len;
};
extern "C" std::size_t aether_opaque_register(Bytes, Bytes, char *, std::size_t);
extern "C" std::size_t aether_opaque_start(Bytes, Bytes, Bytes, Bytes, char *, std::size_t);
extern "C" bool aether_opaque_finish(Bytes, Bytes, Bytes, Bytes);

Bytes bytes(std::string_view value) {return {value.data(), value.size()};}

std::optional<std::string> decode(std::string_view text, std::size_t limit)
{
  constexpr std::string_view digits = "0123456789abcdef";
  if (text.empty() || text.size() % 2 || text.size() > limit * 2) {
    return std::nullopt;
  }
  std::string output;
  for (std::size_t index = 0; index < text.size(); index += 2) {
    const auto high = digits.find(text[index]);
    const auto low = digits.find(text[index + 1]);
    if (high == digits.npos || low == digits.npos) {
      return std::nullopt;
    }
    output.push_back(static_cast<char>((high << 4) | low));
  }
  return output;
}

std::string hex(std::string_view input)
{
  constexpr std::string_view digits = "0123456789abcdef";
  std::string output;
  output.reserve(input.size() * 2);
  for (const unsigned char byte : input) {
    output.push_back(digits[byte >> 4]);
    output.push_back(digits[byte & 15]);
  }
  return output;
}

std::optional<aether_vehicle_gateway::Store::Row> code(aether_vehicle_gateway::Store & store)
{
  return store.one("SELECT c.value,g.value FROM config c,config g "
    "WHERE c.key='pair_code_v1' AND g.key='pair_generation_v1'");
}
}

namespace aether_vehicle_gateway
{
using namespace std::chrono_literals;

bool Pairing::enabled(Store & store) {return code(store).has_value();}

Pairing::Start Pairing::start(Store & store, const std::string & vehicle,
  const std::string & terminal, const std::string & fingerprint, const std::string & ke1)
{
  const auto configured = code(store);
  const auto request = decode(ke1, 512);
  const auto pin = decode(fingerprint, 32);
  if (!configured) {
    return {{}, {}, "PAIRING_UNAVAILABLE"};
  }
  if (!request || !pin || pin->size() != 32) {
    return {{}, {}, "INVALID_ARGUMENT"};
  }
  const auto now = Clock::now();
  std::erase_if(exchanges_, [now](const auto & item) {return now >= item.second.expires;});
  while (!attempts_.empty() && now - attempts_.front() >= 30s) {
    attempts_.pop_front();
  }
  if (attempts_.size() >= 12 || exchanges_.size() >= 32) {
    return {{}, {}, "RATE_LIMITED"};
  }
  attempts_.push_back(now);
  std::array<char, 4096> output{};
  const auto & generation = configured->at(1);
  if (generation_ != generation) {
    auto n = aether_opaque_register(bytes(configured->front()), bytes(vehicle),
        output.data(), output.size());
    if (!n) {
      return {{}, {}, "PAIRING_UNAVAILABLE"};
    }
    registration_.assign(output.data(), n);
    generation_ = generation;
    exchanges_.clear();
  }
  auto context = std::string("zkxs-pair-opaque-v1") + '\0' + vehicle + '\0' +
    terminal + '\0' + *pin;
  const auto size = aether_opaque_start(bytes(registration_), bytes(vehicle), bytes(context),
      bytes(*request), output.data(), output.size());
  if (size < 3) {
    return {{}, {}, "INVALID_ARGUMENT"};
  }
  const auto state_size = (static_cast<unsigned char>(output[0]) << 8) |
    static_cast<unsigned char>(output[1]);
  if (!state_size || static_cast<std::size_t>(state_size) >= size - 2) {
    return {{}, {}, "PAIRING_UNAVAILABLE"};
  }
  auto id = random_hex(16);
  exchanges_.emplace(id, Exchange{terminal, generation, std::move(context),
      std::string(output.data() + 2, state_size), Clock::now() + 30s});
  return {std::move(id), hex({output.data() + 2 + state_size, size - 2 - state_size}), {}};
}

bool Pairing::finish(Store & store, const std::string & vehicle, const std::string & terminal,
  const std::string & exchange, const std::string & ke3)
{
  auto entry = exchanges_.extract(exchange);
  const auto configured = code(store);
  const auto proof = decode(ke3, 512);
  if (entry.empty() || !configured || !proof) {
    return false;
  }
  const auto & state = entry.mapped();
  return state.terminal == terminal && state.generation == configured->at(1) &&
         Clock::now() < state.expires &&
         aether_opaque_finish(bytes(state.state), bytes(vehicle), bytes(state.context), bytes(*proof));
}
}

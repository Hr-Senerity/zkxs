#include "track_sdk/protocol.hpp"

int main()
{
  using namespace track_sdk;
  static_assert(command_size == 18 && state_size == 40 && heartbeat_size == 14);
  // Independent V2 vectors, also checked against the STM32 C encoder/decoder.
  constexpr std::array<uint8_t, 18> xyz{
    0xa5, 0x5a, 2, 0x24, 0, 0, 0x80, 0x3e, 0, 0, 0, 0x3e, 0, 0, 0, 0xbf, 0x5e, 0x81};
  constexpr std::array<uint8_t, 18> track{
    0xa5, 0x5a, 2, 0x24, 0, 0, 0x80, 0x3e, 0, 0, 0, 0, 0, 0, 0, 0xbf, 0x18, 0x42};
  return command(.25f, .125f, -.5f) == xyz && command(.25f, 0.f, -.5f) == track ? 0 : 1;
}

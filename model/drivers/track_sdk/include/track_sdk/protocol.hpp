#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace track_sdk
{
using Clock = std::chrono::steady_clock;
constexpr uint8_t command_type = 0x21;
constexpr uint8_t state_type = 0x22;
constexpr uint8_t heartbeat_type = 0x23;

struct Frame
{
  uint8_t type{};
  uint16_t sequence{};
  std::array<uint8_t, 34> payload{};
};

struct State
{
  float left{}, right{};
  std::array<int16_t, 3> acceleration{}, gyro{};
  uint16_t measurement_valid{}, battery_mv{};
  uint8_t safety_state{}, safety_valid{}, left_temperature{}, right_temperature{};
  int16_t left_current{}, right_current{};
  uint8_t fault_state{}, fault_valid{};
};

uint16_t crc(std::span<const uint8_t> bytes);
bool newer(uint16_t value, uint16_t previous);
State decode_state(const Frame & frame);
uint64_t generation(const Frame & frame);
std::array<uint8_t, 16> command(uint16_t sequence, float velocity, float yaw);

struct ParseRejects
{
  uint64_t prefix{}, timed_out{}, crc{};
};

class Parser
{
public:
  std::vector<Frame> read(std::span<const uint8_t> bytes, Clock::time_point now,
    ParseRejects & rejects);
private:
  std::vector<uint8_t> pending_;
  std::optional<Clock::time_point> candidate_;
};
}

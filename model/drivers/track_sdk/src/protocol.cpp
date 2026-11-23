#include "track_sdk/protocol.hpp"

#include <algorithm>
#include <bit>

namespace track_sdk
{
namespace
{
template<class T>
T little_endian(const uint8_t * bytes)
{
  T value = 0;
  for (unsigned i = 0; i < sizeof(T); ++i) {
    value = static_cast<T>(value | (static_cast<uint64_t>(bytes[i]) << (8 * i)));
  }
  return value;
}

template<class T>
void store_le(T value, uint8_t * bytes)
{
  for (unsigned i = 0; i < sizeof(T); ++i) {
    bytes[i] = static_cast<uint8_t>(value >> (8 * i));
  }
}
}

uint16_t crc(std::span<const uint8_t> bytes)
{
  uint16_t value = 0xffff;
  for (const auto byte : bytes) {
    value ^= static_cast<uint16_t>(byte) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      value = static_cast<uint16_t>((value << 1) ^ ((value & 0x8000) ? 0x1021 : 0));
    }
  }
  return value;
}

bool newer(uint16_t value, uint16_t previous)
{
  const auto delta = static_cast<uint16_t>(value - previous);
  return delta != 0 && delta < 0x8000;
}

State decode_state(const Frame & frame)
{
  const auto * bytes = frame.payload.data();
  const auto signed_word = [bytes](unsigned index) {
      return std::bit_cast<int16_t>(little_endian<uint16_t>(bytes + index));
    };
  State state;
  state.left = std::bit_cast<float>(little_endian<uint32_t>(bytes));
  state.right = std::bit_cast<float>(little_endian<uint32_t>(bytes + 4));
  for (unsigned axis = 0; axis < 3; ++axis) {
    state.acceleration[axis] = signed_word(8 + 2 * axis);
    state.gyro[axis] = signed_word(14 + 2 * axis);
  }
  state.measurement_valid = little_endian<uint16_t>(bytes + 20);
  state.safety_state = bytes[22];
  state.safety_valid = bytes[23];
  state.battery_mv = little_endian<uint16_t>(bytes + 24);
  state.left_current = signed_word(26);
  state.right_current = signed_word(28);
  state.left_temperature = bytes[30];
  state.right_temperature = bytes[31];
  state.fault_state = bytes[32];
  state.fault_valid = bytes[33];
  return state;
}

uint64_t generation(const Frame & frame)
{
  return little_endian<uint64_t>(frame.payload.data());
}

std::array<uint8_t, 16> command(uint16_t sequence, float velocity, float yaw)
{
  std::array<uint8_t, 16> bytes{0xa5, 0x5a, 1, command_type};
  store_le(sequence, bytes.data() + 4);
  store_le(std::bit_cast<uint32_t>(velocity), bytes.data() + 6);
  store_le(std::bit_cast<uint32_t>(yaw), bytes.data() + 10);
  store_le(crc(std::span(bytes).subspan(2, 12)), bytes.data() + 14);
  return bytes;
}

std::vector<Frame> Parser::read(std::span<const uint8_t> bytes, Clock::time_point now,
  ParseRejects & rejects)
{
  using namespace std::chrono_literals;
  pending_.insert(pending_.end(), bytes.begin(), bytes.end());
  std::vector<Frame> frames;
  while (!pending_.empty()) {
    const auto first = std::find(pending_.begin(), pending_.end(), 0xa5);
    if (first != pending_.begin()) {
      candidate_.reset();
      pending_.erase(pending_.begin(), first);
      if (pending_.empty()) {
        break;
      }
    }
    if (!candidate_) {
      candidate_ = now;
    }
    const auto size = pending_.size();
    const auto type = size >= 4 ? pending_[3] : 0;
    const bool bad_prefix = (size >= 2 && pending_[1] != 0x5a) ||
      (size >= 3 && pending_[2] != 1) ||
      (size >= 4 && type != state_type && type != heartbeat_type);
    const auto length = type == state_type ? 42u : 16u;
    if (bad_prefix || now - *candidate_ > 50ms) {
      if (bad_prefix) {
        ++rejects.prefix;
      } else {
        ++rejects.timed_out;
      }
      pending_.erase(pending_.begin());
    } else if (size < length) {
      break;
    } else if (crc(std::span(pending_).subspan(2, length - 4)) !=
      little_endian<uint16_t>(pending_.data() + length - 2))
    {
      ++rejects.crc;
      pending_.erase(pending_.begin());
    } else {
      auto & frame = frames.emplace_back();
      frame.type = type;
      frame.sequence = little_endian<uint16_t>(pending_.data() + 4);
      std::copy_n(pending_.begin() + 6, length - 8, frame.payload.begin());
      pending_.erase(pending_.begin(), pending_.begin() + length);
    }
    candidate_.reset();
  }
  return frames;
}
}

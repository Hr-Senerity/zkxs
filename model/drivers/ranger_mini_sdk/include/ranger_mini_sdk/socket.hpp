#pragma once
#include "ranger_mini_sdk/core.hpp"
namespace rm3 {
struct Bus {
  Bus() = default;
  ~Bus();
  Bus(const Bus&)=delete;
  Bus& operator=(const Bus&)=delete;
  void open(const std::string &, bool write);
  // 0 = no more data, -1 = invalid/stale frame, 1 = accepted transport
  int read(Frame &,Time &age);
  void send(Frame);
 private:
  int fd_=-1,lock_=-1;
  bool write_{};
};
}  // namespace rm3

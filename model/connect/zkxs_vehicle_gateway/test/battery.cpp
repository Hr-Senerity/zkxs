#include "zkxs_vehicle_gateway/battery.hpp"

#include <stdexcept>
#include <string>

int main()
{
  using namespace std::chrono_literals;
  using zkxs_vehicle_gateway::BatteryReading;
  using Status = BatteryReading::Status;
  BatteryReading reading;
  BatteryReading::Clock::time_point received{};
  std::int64_t stamp = 10000000000LL;
  Status status;
  status.name = "track_sdk/serial";
  status.hardware_id = "STM32";
  status.message = "FEEDBACK_READY";
  status.values.resize(1);
  auto set = [&](const std::string & value, std::optional<double> expected) {
      status.values[0].value = value;
      ++stamp;
      reading.update(status, stamp, stamp, received);
      if (reading.read(stamp, received) != expected) {
        throw std::runtime_error("unexpected battery value for " + value);
      }
    };
  status.values[0].key = "battery_mv";
  set("24600", std::nullopt);
  status.values[0].key = "battery_pct";
  set("0", 0);
  set("100", 100);
  set("82.5", 82.5);
  for (const auto * invalid : {"unknown", "", "32%", "NaN", "inf", "-1", "100.01", "4e1"}) {
    set(invalid, std::nullopt);
  }
  set("75", 75);
  status.hardware_id = "other";
  set("11", 75);
  status.hardware_id = "STM32";
  status.name = "zkxs/lidar_pipeline";
  set("21", 75);
  status.name = "track_sdk/serial";
  status.message = "BOARD_OFFLINE";
  set("20", std::nullopt);
  status.message = "FEEDBACK_INCOMPLETE";
  status.level = Status::WARN;
  set("20", 20);
  status.values.push_back(status.values.front());
  set("20", std::nullopt);
  status.values.resize(1);
  set("45", 45);
  status.values[0].key = "battery_mv";
  set("24200", std::nullopt);
  status.values[0].key = "battery_pct";
  set("30", 30);
  status.values[0].value = "60";
  reading.update(status, stamp - 1, stamp, received + 1s);
  if (reading.read(stamp, received + 1999ms) != 30 ||
    reading.read(stamp, received + 2s) || reading.read(stamp + 2000000000LL, received))
  {
    throw std::runtime_error("out-of-order report or expiry");
  }
  received += 3s;
  stamp += 3000000000LL;
  set("54", 54);
  reading.update(status, stamp + 1, stamp, received);
  if (reading.read(stamp, received)) {throw std::runtime_error("future timestamp");}
  set("81", 81);
  reading.update(status, 0, stamp, received);
  if (reading.read(stamp, received)) {throw std::runtime_error("missing timestamp");}
}

#include "track_sdk/battery.hpp"

#include <stdexcept>

int main()
{
  using track_sdk::BatteryEstimate;
  auto require = [](bool ok) {
      if (!ok) {throw std::runtime_error("unexpected battery estimate");}
    };
  BatteryEstimate battery({20650, 21500, 22400, 22480, 25550}, {0, 5, 47, 58, 100});
  require(battery.configured() && !battery.take_percent());
  auto check = [&](uint16_t mv, int expected) {
      battery.observe(mv, true);
      require(battery.take_percent() == expected);
      require(!battery.take_percent());
    };
  check(16500, 0);
  check(20649, 0);
  check(20650, 0);
  check(20820, 1);
  check(21500, 5);
  check(22400, 47);
  check(22440, 53);
  check(25550, 100);
  check(25600, 100);
  battery.observe(22300, true);
  battery.observe(22580, true);
  require(battery.take_percent() == 53);  // Average voltage before interpolation.
  battery.observe(22400, true);
  battery.observe(22400, false);
  require(!battery.take_percent());
  check(25550, 100);
  battery.observe(22400, true);
  battery.reset();
  require(!battery.take_percent());
  battery.observe(0, true);
  require(!battery.take_percent());
  battery.observe(UINT16_MAX, true);
  require(!battery.take_percent());
  require(!BatteryEstimate({}, {}).configured());
  require(!BatteryEstimate({16500, 25550}, {0}).configured());
  require(!BatteryEstimate({16500, 16500}, {0, 100}).configured());
  require(!BatteryEstimate({16500, 22400, 25550}, {0, 100, 100}).configured());
}

#include "ranger_mini_sdk/core.hpp"
#include <algorithm>
#include <cmath>

namespace rm3 {
namespace {
int word(const Frame &f, int i) { return 256 * f.data[i] + f.data[i+1]; }
double signed_si(const Frame &f, int i) {
  return static_cast<int16_t>(word(f,i)) / 1000.;
}
void put(Frame &f, int i, double v) {
  const auto raw = static_cast<uint16_t>(static_cast<int16_t>(std::trunc(v * 1000.)));
  f.data[i] = raw >> 8;
  f.data[i+1] = raw & 255;
}
}
bool recent(Time now, Time then, Time window) {
  return then > 0 && now >= then && now - then < window;
}
bool State::receive(const Frame &f, Time t, const Config &cfg) {
  if (t <= 0 || f.dlc != (f.id == 0x291 ? 3 : 8)) return false;
  const auto &b = f.data;
  switch (f.id) {
    case 0x211:
      system = b[0];
      control = b[1];
      mv = word(f,2)*100;
      if (mv >= 65535) mv = 0;
      // RM3 manual pp.12-14. Do not decode this as a legacy 16-bit fault field.
      faults = (uint32_t(word(f,4)) << 16) | uint32_t(word(f,6));
      sys_at = t;
      return true;
    case 0x221:
      body_speed = signed_si(f,0);
      spin = signed_si(f,2);
      steer = signed_si(f,6);
      motion_at = t;
      return true;
    case 0x271:
    case 0x281: {
      const bool turn = f.id == 0x271;
      const auto &map = turn ? cfg.angle_map : cfg.speed_map;
      Four values{};
      for (int i=0; i<4; ++i) {
        if (map[i] < -4 || map[i] > 4 || map[i] == 0) return false;
        const auto raw = signed_si(f, 2*(std::abs(map[i])-1));
        values[i] = (map[i] < 0 ? -raw : raw) - (turn ? cfg.angle_zero[i] : 0);
        if (std::abs(values[i]) > (turn ? 1.75 : 4.0)) return false;
      }
      if (turn) {angle = values; angles_at = t;}
      else {speed = values; wheels_at = t;}
      return true;
    }
    case 0x291:
      if (b[0]>3 || b[1]>1 || b[2]>1) return false;
      mode = static_cast<Mode>(b[0]);
      changing = b[1] != 0;
      drive_mode = b[2];
      mode_at = t;
      return true;
    case 0x361:
      soc = b[0]<=100 ? b[0] : -1;
      soh = b[1]<=100 ? b[1] : -1;
      bms_mv = word(f,2)*10;
      if (bms_mv >= 65535) bms_mv = 0;
      // Signed, big-endian. Keep the controller's current polarity.
      bms_current_ma = static_cast<int16_t>(word(f,4))*100;
      bms_temperature_deci_c = static_cast<int16_t>(word(f,6));
      battery_at = t;
      return true;
    default: return false;
  }
}
Time State::oldest_required() const {
  return std::min({sys_at,motion_at,angles_at,wheels_at,mode_at});
}
bool State::usable(Time t) const {
  return fresh(t) && recent(t,oldest_required(),motion_budget);
}
bool State::fresh(Time t) const {
  return recent(t,sys_at) && recent(t,motion_at) && recent(t,mode_at) &&
    recent(t,wheels_at) && recent(t,angles_at) && std::abs(wheels_at-angles_at)<=30*ms;
}
bool State::still(Time t, const Config &cfg) const {
  return wheels_within(t,cfg.stop);
}
bool State::wheels_within(Time t,double limit) const {
  return recent(t,wheels_at) && std::all_of(speed.begin(),speed.end(),
    [&](double v){return std::abs(v)<=limit;});
}
bool State::sound(Time t) const {
  return fresh(t) && system==0 && faults==0 && (mode==Mode::steer || mode==Mode::pivot);
}
Frame request_mode(Mode mode, const Config &cfg) {
  if (mode!=Mode::steer && mode!=Mode::pivot) return {};
  return {0x141,static_cast<uint8_t>(cfg.dlc),{static_cast<uint8_t>(mode)}};
}
Frame request_can(const Config &cfg) {
  return {0x421,static_cast<uint8_t>(cfg.dlc),{1}};
}
Frame encode(const Target &t) {
  Frame f{0x111,8,{}};
  if (t.mode==Mode::pivot && std::abs(t.wz)<=3.259) put(f,2,t.wz);
  if (t.mode==Mode::steer && std::abs(t.inner)<=.698 && std::abs(t.vx)<=2 &&
      (std::abs(t.inner)<=.349 || std::abs(t.vx)<=.7)) {
    put(f,0,t.vx);
    put(f,6,t.inner);
  }
  return f;
}
}  // namespace rm3

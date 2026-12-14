#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace zkxs_velocity_arbiter
{
using Nanoseconds = int64_t;

enum class Source : uint8_t {none, navigation, vision, teleop};
enum class State : uint8_t {locked, waiting_for_stop, waiting_for_command, driving};
enum class NavigationCommand : uint8_t {standard, planned, recovery};

struct Time
{
  Nanoseconds steady, ros;
};

struct Limits
{
  Nanoseconds authorization_timeout, health_timeout, command_timeout;
  Nanoseconds max_future, stop_dwell;
  double max_forward, max_reverse, max_yaw;
  double vision_forward, vision_reverse, vision_yaw;
  double teleop_forward, teleop_reverse, teleop_yaw;
  Nanoseconds navigation_first_command_timeout{5000000000LL};
  Nanoseconds vision_first_command_timeout{5000000000LL};
  double planned_reverse_speed{0.12}, planned_reverse_yaw{1.0};

  void validate() const;
};

struct Velocity
{
  double forward{0}, yaw{0};
};

struct Command
{
  Nanoseconds stamp;
  std::array<double, 6> twist;
  uint64_t epoch{0}, sequence{0};
  bool deadman{false};
  bool frame_valid{true};
};

struct Output
{
  Velocity velocity;
  State state;
  Source source;
  uint64_t epoch;
  bool estop_latched, health_fresh, standstill;
  const char * reason;
  uint64_t estop_generation;
  bool estop_active, drive_healthy;
};

class Arbiter
{
public:
  explicit Arbiter(Limits limits);
  void health(Time now, Nanoseconds stamp, bool healthy, bool estop, bool standstill,
    uint8_t chassis_sources = 0, bool automatic = true, bool local_reset = false,
    bool parking = false);
  const char * set_soft_estop(Time now, bool active, uint64_t expected_generation);
  bool soft_estop() const {return soft_estop_;}
  void authorize(Time now, Nanoseconds stamp, uint64_t epoch, Source source, bool handoff_complete);
  void command(Time now, Source source, const Command & command,
    NavigationCommand navigation = NavigationCommand::standard);
  bool reset_estop(Time now);
  const char * reset_estop_checked(Time now, std::optional<uint64_t> expected_generation,
    bool clear_app_soft = false);
  Output tick(Time now);

private:
  struct Sample
  {
    Nanoseconds stamp, received;
  };

  bool fresh(const Sample & sample, Time now, Nanoseconds timeout) const;
  bool health_fresh(Time now) const;
  void check(Time now);
  void revoke(const char * reason);
  void wait_after_navigation_stop();
  bool stopped(Time now) const;
  Velocity limit(const Command & command) const;

  Limits limits_;
  Source source_{Source::none};
  State state_{State::locked};
  uint64_t epoch_{0}, last_sequence_{0};
  uint64_t estop_generation_{0};
  bool seen_sequence_{false}, healthy_{false}, estop_active_{false}, estop_latched_{false};
  bool parking_healthy_{false};
  bool soft_estop_{false};
  bool reset_healthy_{false}, local_latch_{false}, local_parking_{false};
  uint8_t chassis_sources_{0};
  bool standstill_{false}, handoff_complete_{false};
  const char * reason_{"NO_AUTHORIZATION"};
  std::optional<Sample> health_, authorization_, command_, zero_, stopped_since_, armed_;
  std::optional<Nanoseconds> latest_ros_, navigation_stop_at_, recovery_started_at_;
  Nanoseconds authorization_floor_{0};
  Velocity velocity_;
};
}

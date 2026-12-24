#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace rm3 {
using Time = int64_t;  // ns. Receipt intervals use CLOCK_MONOTONIC; command stamps use ROS time.
constexpr Time ms = 1000000;
constexpr Time timeout = 100 * ms;
// Earlier motion veto. Raw protocol freshness and the 3 s online timer are unchanged.
constexpr Time motion_budget = 85 * ms;
using Four = std::array<double, 4>;
struct Frame {
  uint32_t id{};
  uint8_t dlc{};
  std::array<uint8_t, 8> data{};
};
enum class Mode : uint8_t { steer, crab, pivot, park, unknown = 255 };
struct Config {
  // Wheel order: FL, FR, RL, RR. Each entry is a signed 1-based wire channel.
  // RM3 manual pp.19-21 lists RF, RR, LR, LF on the wire for both frames.
  // Channel signs and zero offsets still require per-vehicle verification.
  std::array<int, 4> speed_map{4,1,3,2}, angle_map{4,1,3,2};
  Four angle_zero{};
  double front = .247, rear = .247, track = .370, radius = .10;
  double forward = .30, reverse = .15, yaw = .50, rpm = 45;
  double stop = .005, deadband = .002, residual = .08;
  double max_angle = .68, min_radius = .50, steer_rate = .60;
  double tolerance = .06;
  // Schmitt thresholds on the requested twist only. Do not use these to infer standstill.
  double linear_off=.002, linear_on=.005, yaw_off=.005, yaw_on=.015;
  int dlc = 1;
  // Absolute per-wheel m/s while a mode request is in flight.
  double switch_wheel_tolerance=stop;
  // RM3 opt-in. Continuous low-speed NAV steering only.
  bool nav_track_small_corrections=false;
  bool valid() const;
  double wheel_limit() const;
};
struct State {
  uint8_t system = 255, control = 255;
  uint32_t faults{};
  Mode mode = Mode::unknown;
  bool changing = true;
  int mv{}, bms_mv{}, soc = -1, soh = -1;
  int bms_current_ma{}, bms_temperature_deci_c{};
  uint8_t drive_mode = 255;  // 0=current, 1=voltage. Independent of motion mode.
  double body_speed{}, spin{}, steer{};
  Four angle{}, speed{};
  Time sys_at{}, motion_at{}, angles_at{}, wheels_at{}, mode_at{}, battery_at{};
  bool receive(const Frame &, Time, const Config &);
  bool fresh(Time) const;
  Time oldest_required() const;
  bool usable(Time) const;
  bool wheels_within(Time, double limit) const;
  bool still(Time, const Config &) const;
  static constexpr uint32_t stop_mask = 0x80u;
  bool estop() const { return (faults & stop_mask) != 0; }
  // The single physical stop is an input, not a second chassis fault.
  // Keep the original CAN word for diagnostics and the motion veto in sound().
  bool chassis_fault() const { return system != 0 || (faults & ~stop_mask) != 0; }
  bool sound(Time) const;
  bool feedback_ok(Time t) const {
    return usable(t) && !chassis_fault() &&
      (mode==Mode::steer || mode==Mode::pivot || (mode==Mode::park && !changing));
  }
};
bool recent(Time now, Time then, Time window = timeout);
Frame request_mode(Mode, const Config &);
Frame request_can(const Config &);
struct Twist { double vx{}, vy{}, wz{}; };
struct Pose { double x{}, y{}, yaw{}; };
struct Target {
  Mode mode = Mode::unknown;
  double vx{}, wz{}, inner{};
  bool curvature_limited{};
};
std::optional<Target> limit(double, double, const Config &);
Frame encode(const Target &);
std::optional<Twist> forward(const State &, const Config &);
Pose integrate(Pose, Twist, double);

struct Comparison {
  Mode mode;
  double difference;  // 0x221 minus wheel estimate, m/s (steer) or rad/s (pivot)
  Time skew;
};
std::optional<Comparison> compare_feedback(const State &, const Twist &, Time);

struct SwitchLog {
  uint64_t requests{}, confirmed{}, timeouts{}, aborted{}, settled_aborts{};
  Four abort_speed{};
  Mode target=Mode::unknown;
  Time started{}, elapsed{};
  const char *result="none";
};
struct Command {
  Time stamp{}, received{};
  bool frame_ok{};
  double x{}, y{}, w{};
};
struct Grant {
  Time stamp{}, received{};
  uint64_t epoch{};
  uint32_t source{};
  bool driving{}, healthy{}, fresh{}, estop{}, latched{};
  uint8_t requested{};
  bool valid() const;
};
struct Action {
  Frame frame{};
  const char *reason = "idle";
};
class Controller {
 public:
  explicit Controller(Config cfg);
  // Feed every received state, including transient faults between ticks.
  void observe(const State &, Time);
  void revoke(uint64_t epoch, const char *reason="revoked", Time now=0);
  const SwitchLog &switch_log() const {return switch_log_;}
  void reset_fault();
  bool settle_abort(const State &, Time, bool locked_soft_stop, uint64_t epoch);
  uint64_t prepared_epoch() const { return prepared_epoch_; }
  Mode requested_mode() const { return requested_; }
  bool aligned(const State &s, Mode mode) const;
  bool preparing() const { return pending_!=Mode::unknown; }
  Action step(const State &, const Command &, const Grant &, Time mono, Time ros);
  struct SteeringStats {
    uint64_t requests{},slew_zero{},alignment_zero{},tracked{},unpaired_stops{};
    uint64_t curvature_limited{};
  };
  const SteeringStats &steering_stats() const { return steering_stats_; }
  bool blocked() const {return failed_;}
 private:
  Time pair_start_{}, pair_stamp_{}, ready_steady_{};
  Config cfg_;
  SwitchLog switch_log_;
  uint64_t prepared_epoch_{};
  Mode requested_=Mode::unknown;
  Time preparation_start_{}, aligned_since_{}, ready_after_{};
  bool moved_{};
  Mode candidate_=Mode::unknown;
  Time candidate_at_{};
  bool linear_active_{}, yaw_active_{};
  void finish_switch(Time, const char *, bool confirmed=false, bool timeout_hit=false);
  std::optional<Target> filter(const Command &);
  uint64_t floor_{}, active_{};
  uint32_t owner_{};
  Time permit_{}, last_ros_{}, last_tick_{}, stopped_{}, settle_{}, switching_{};
  Time high_water_{}, sent_{}, stamp_{}, received_{}, steering_at_{};
  Mode pending_ = Mode::unknown;
  bool failed_{}, driving_{}, allowed_{};
  bool wheel_abort_{};
  Time quiet_from_{}, quiet_sample_{};
  double last_inner_{},previous_nav_vx_{};
  SteeringStats steering_stats_;
  bool steering_matches(const State &,double inner,double tolerance) const;
  Action stop(const State &, Time, const char *);
};
}  // namespace rm3

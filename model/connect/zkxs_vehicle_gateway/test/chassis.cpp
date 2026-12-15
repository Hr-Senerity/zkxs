#include "zkxs_vehicle_gateway/chassis.hpp"

#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace chassis = zkxs_vehicle_gateway::chassis;
#define CHECK(condition) do {if (!(condition)) {throw std::runtime_error(#condition);}} while (false)

int main()
{
  CHECK(chassis::mode_id("steering") == 0);
  CHECK(chassis::mode_id("crab") == 1);
  CHECK(chassis::mode_id("pivot") == 2);
  CHECK(!chassis::bit(chassis::mode_id("unknown")));
  using Modes = std::vector<std::string>;
  for (const auto kind : {"tracked", "differential_drive", "omnidirectional", "ackermann"}) {
    const auto modes = chassis::supported(kind, Modes{"steering"});
    CHECK(!chassis::valid(chassis::steering, 0., 0., 1., modes));
    CHECK(!chassis::valid(chassis::pivot, 0., 0., 1., modes));
    CHECK(chassis::valid(chassis::steering, 0., 0., 0., modes));
    CHECK(chassis::valid(chassis::steering, .1, 0., 1., modes));
  }
  const auto d6 = chassis::supported("tracked", Modes{"steering", "pivot"});
  CHECK(chassis::valid(chassis::steering, 0., 0., 1., d6));
  CHECK(!chassis::valid(chassis::steering, .1, .1, 0., d6));
  CHECK(!chassis::valid(chassis::pivot, .1, 0., .1, d6));
  CHECK(!chassis::valid(chassis::crab, 0., .1, 0., d6));
  CHECK(!chassis::supported("tracked", Modes{"steering", "crab"}));
  CHECK(!chassis::supported("tracked", Modes{"pivot", "pivot"}));
  CHECK(!chassis::supported("four_wheel_steering", Modes{"steering"}));
  CHECK(!chassis::supported("unknown", Modes{"steering"}));
  CHECK(!chassis::valid(chassis::crab, .1, .1, 1., 7));
  CHECK(!chassis::valid(chassis::crab, .1, std::numeric_limits<double>::infinity(), 0., 7));
  CHECK(chassis::valid(chassis::crab, .1, -.2, 0., 7));
  CHECK(chassis::valid(chassis::pivot, 0., 0., .1, d6));
  struct Feedback
  {
    uint64_t driver_instance{1};
    bool board_feedback{true}, board_online{true}, state_fresh{true};
    std::string chassis_type{"tracked"};
    Modes control_modes{"steering", "pivot"};
  } drive;
  CHECK(chassis::available(drive) == d6);
  drive.state_fresh = false;
  CHECK(!chassis::available(drive));
  drive.state_fresh = true;
  drive.driver_instance = 0;
  CHECK(!chassis::available(drive));
}

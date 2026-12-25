#include "aether_vehicle_gateway/chassis.hpp"

#include <stdexcept>
#include <string>
#include <vector>

namespace chassis = aether_vehicle_gateway::chassis;
#define CHECK(condition) do {if (!(condition)) {throw std::runtime_error(#condition);}} while (false)

int main()
{
  CHECK(chassis::mode_id("steering") == 0);
  CHECK(chassis::mode_id("crab") == 1);
  CHECK(chassis::mode_id("pivot") == 2);
  CHECK(!chassis::bit(chassis::mode_id("unknown")));
  using Modes = std::vector<std::string>;
  const auto mini = chassis::bit(chassis::steering) | chassis::bit(chassis::pivot);
  CHECK(chassis::supported(Modes{"pivot", "steering"}) == mini);
  CHECK(chassis::supported(Modes{"crab"}) == chassis::bit(chassis::crab));
  CHECK(!chassis::supported(Modes{}));
  CHECK(!chassis::supported(Modes{"steering", "unknown"}));
  CHECK(!chassis::supported(Modes{"crab", "crab"}));
  struct Feedback
  {
    uint64_t driver_instance{1};
    bool board_feedback{true}, board_online{true}, state_fresh{true};
    std::string chassis_type{"diff_t"};
    Modes control_modes{"steering"};
  } drive;
  CHECK(chassis::available(drive) == chassis::bit(chassis::steering));
  drive.board_feedback = false;
  CHECK(!chassis::identified(drive));
  CHECK(!chassis::available(drive));
  drive.board_feedback = true;
  drive.chassis_type = "new_platform";
  drive.control_modes = {"crab"};
  CHECK(chassis::available(drive) == chassis::bit(chassis::crab));
  drive.chassis_type = " ";
  CHECK(!chassis::available(drive));
  drive.chassis_type = "4WD";
  drive.control_modes = {"steering"};
  CHECK(chassis::available(drive) == chassis::bit(chassis::steering));
  drive.control_modes = {"steering", "pivot"};
  CHECK(chassis::available(drive) == mini);
  drive.board_feedback = false;
  CHECK(!chassis::available(drive));
  drive.board_feedback = true;
  drive.board_online = false;
  CHECK(!chassis::available(drive));
  drive.board_online = true;
  drive.state_fresh = false;
  CHECK(!chassis::available(drive));
  drive.control_modes = {"steering"};
  drive.chassis_type = "diff_t";
  drive.state_fresh = false;
  CHECK(!chassis::identified(drive));
  CHECK(!chassis::available(drive));
  drive.state_fresh = true;
  drive.driver_instance = 0;
  CHECK(!chassis::available(drive));
}

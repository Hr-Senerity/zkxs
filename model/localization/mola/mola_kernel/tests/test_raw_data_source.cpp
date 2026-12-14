// SPDX-License-Identifier: GPL-3.0
// A frontend reattaches to its existing source when a localization session resets.
#include <mola_kernel/interfaces/FrontEndBase.h>
#include <mola_kernel/interfaces/RawDataSourceBase.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/obs/CObservationPointCloud.h>

#include <memory>
#include <string>

namespace
{
struct Source final : mola::RawDataSourceBase
{
  using mola::RawDataSourceBase::sendObservationsToFrontEnds;
  mrpt::rtti::CObject* clone() const override { return nullptr; }
  void initialize_rds(const mola::Yaml&) override {}
  void spinOnce() override {}
};

struct Frontend final : mola::FrontEndBase
{
  mrpt::rtti::CObject* clone() const override { return nullptr; }
  void initialize_frontend(const mola::Yaml&) override {}
  void spinOnce() override {}
  void onNewObservation(const mola::CObservation::ConstPtr&) override { ++received; }
  unsigned int received = 0;
};
}  // namespace

int main()
{
  const auto bridge = std::make_shared<Source>();
  Frontend lidar, other;
  lidar.nameServer_ = [bridge](const std::string& name) -> mola::ExecutableBase::Ptr
  { return name == "ros2_bridge" ? bridge : nullptr; };
  mola::Yaml cfg = mola::Yaml::Map();
  cfg["raw_data_source"] = "ros2_bridge";
  bridge->attachToDataConsumer(other);

  for (unsigned int session = 1; session <= 11; ++session)
  {
    lidar.initialize(cfg);
    bridge->sendObservationsToFrontEnds(mrpt::obs::CObservationPointCloud::Create());
    ASSERT_EQUAL_(lidar.received, session);
    ASSERT_EQUAL_(other.received, session);
  }

  // The same consumer can still receive observations from another source.
  Source second;
  second.attachToDataConsumer(lidar);
  second.sendObservationsToFrontEnds(mrpt::obs::CObservationPointCloud::Create());
  ASSERT_EQUAL_(lidar.received, 12U);
  ASSERT_EQUAL_(other.received, 11U);
  return 0;
}

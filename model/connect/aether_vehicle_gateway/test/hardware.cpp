#include "aether_vehicle_gateway/hardware.hpp"
#include "aether_vehicle_gateway/media_profiles.hpp"

#include <iostream>
#include <stdexcept>

using Json = nlohmann::json;

void test_media()
{
  using aether_vehicle_gateway::MediaProfiles;
  auto read = [](const Json & parameters, bool hevc) {
      return MediaProfiles::from_parameters([&](const char * key, bool fallback) {
          return parameters.value(key, fallback);
        }, hevc);
    };
  if (!read(Json::object(), true).describe("").empty() ||
    read({{"enable_media_preview", true}}, true).describe("/lidar/points_raw").size() != 4)
  {
    throw std::logic_error("media defaults changed");
  }
  const MediaProfiles cloud_only{false, false, true};
  for (const auto & [topic, kind] : {std::pair{aether_vehicle_gateway::cloud_preview_topic, "filtered"},
    std::pair{"/lidar/points_raw", "raw"}, std::pair{"/custom/sensor", "custom"}})
  {
    const auto profile = cloud_only.describe(topic).at(0);
    if (profile.at("source_topic") != topic || profile.at("source_kind") != kind ||
      profile.at("stream_id") != "lidar_preview" || profile.at("source") != "lidar")
    {
      throw std::logic_error("incompatible V1 point cloud profile");
    }
  }
  for (unsigned mask = 0; mask < 32; ++mask) {
    const bool enabled = mask & 1, nv12 = mask & 2, depth = mask & 4, cloud = mask & 8, hevc = mask & 16;
    const auto config = read({{"enable_media_preview", enabled}, {"enable_nv12_preview", nv12},
      {"enable_depth_preview", depth}, {"enable_cloud_preview", cloud}}, hevc);
    const auto profiles = config.describe("/lidar/points_filtered");
    Json expected = Json::array();
    if (enabled && depth) {expected.push_back("depth_low");}
    if (enabled && cloud) {expected.push_back("cloud_low");}
    if (enabled && nv12 && hevc) {
      expected.push_back("rgb_hevc");
      expected.push_back("recognition_hevc");
    }
    Json names = Json::array();
    for (const auto & row : profiles) {
      names.push_back(row.at("profile"));
      if (row.at("stream") == "cloud" && row.at("source_kind") != "filtered") {
        throw std::logic_error("incorrect remapped cloud source");
      }
    }
    if (names != expected || config.permits(0) != (enabled && nv12 && hevc) ||
      config.permits(1) != (enabled && depth) || config.permits(2) != (enabled && cloud) ||
      config.permits(3))
    {
      throw std::logic_error("media profile or subscription mismatch");
    }
  }
}

int main()
{
  test_media();
  const Json selection = {{"vehicle_type", "track"}, {"lidar_model", "rs_airy"},
    {"imu_model", "rs_airy"}, {"camera_model", "orbbec_gemini_345lg"}, {"compute_model", "orin_nx"}};
  const Json initial = {{"capabilities", {{"teleop", false}, {"control_modes", Json::array()},
      {"vision_control", false}, {"media_profiles", Json::array()}}},
    {"control", {{"lease_epoch", "7"}}}, {"vision", {{"available_vision_ids", Json::array()}}}};
  auto snapshot = [&](const Json & values) {
      Json state = initial;
      aether_vehicle_gateway::add_hardware(state, [&](const std::string & name) {
          if (!name.starts_with("hardware.")) {
            throw std::logic_error("unexpected parameter name");
          }
          return values.value(name.substr(9), std::string{});
        });
      return state;
    };
  auto expected = initial;
  expected["hardware"] = selection;
  if (snapshot(Json::object()) != initial || snapshot(selection) != expected) {
    throw std::logic_error("unexpected snapshot or changed capabilities");
  }
  for (const auto & [key, unused] : selection.items()) {
    for (const auto & bad : {std::string{}, std::string(" "), std::string(65, 'x')}) {
      auto partial = selection;
      partial[key] = bad;
      try {
        snapshot(partial);
        throw std::logic_error("accepted invalid hardware selection");
      } catch (const std::invalid_argument & e) {
        if (std::string(e.what()).find("hardware." + key) == std::string::npos) {
          throw;
        }
      }
    }
  }
  std::cout << snapshot(selection).dump() << '\n';
}

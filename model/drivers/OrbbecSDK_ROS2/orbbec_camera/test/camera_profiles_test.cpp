#include <gtest/gtest.h>
#include <limits>

#include "orbbec_camera/camera_profiles.hpp"

namespace orbbec_camera {
namespace {

using namespace nv12_d2c;

TEST(CameraProfiles, PidCheckedOnEveryConnection) {
  EXPECT_TRUE(matchesDevicePid(0, 0x0803));
  EXPECT_TRUE(matchesDevicePid(0x0807, GEMINI_336L_PID));
  EXPECT_FALSE(matchesDevicePid(0x0807, GEMINI_345LG_PID));
  EXPECT_FALSE(matchesDevicePid(0x0807, GEMINI_336LG_PID));
  EXPECT_FALSE(matchesDevicePid(0x0807, 0));
  EXPECT_TRUE(matchesDevicePid(0x0813, GEMINI_345LG_PID));
  EXPECT_FALSE(matchesDevicePid(0x0813, GEMINI_336L_PID));
}

TEST(CameraProfiles, ColorRequires720pYuyv30) {
  EXPECT_TRUE(colorProfile(1280, 720, 30, OB_FORMAT_YUYV));
  EXPECT_FALSE(colorProfile(1280, 720, 15, OB_FORMAT_YUYV));
  EXPECT_FALSE(colorProfile(1280, 720, 30, OB_FORMAT_MJPG));
  EXPECT_FALSE(colorProfile(640, 360, 30, OB_FORMAT_YUYV));
}

TEST(CameraProfiles, DepthIsBoundToActualPid) {
  EXPECT_TRUE(depthProfile(GEMINI_345LG_PID, 640, 480, 30, OB_FORMAT_Y16));
  EXPECT_TRUE(depthProfile(GEMINI_336L_PID, 640, 360, 30, OB_FORMAT_Y16));
  EXPECT_FALSE(depthProfile(GEMINI_345LG_PID, 640, 360, 30, OB_FORMAT_Y16));
  EXPECT_FALSE(depthProfile(GEMINI_336L_PID, 640, 480, 30, OB_FORMAT_Y16));
  EXPECT_FALSE(depthProfile(GEMINI_336LG_PID, 640, 360, 30, OB_FORMAT_Y16));
  EXPECT_FALSE(depthProfile(GEMINI_336L_PID, 640, 360, 15, OB_FORMAT_Y16));
  EXPECT_FALSE(depthProfile(GEMINI_336L_PID, 640, 360, 30, OB_FORMAT_Y8));
  EXPECT_FALSE(depthProfile(GEMINI_336L_PID, 1280, 360, 30, OB_FORMAT_Y16));
}

constexpr OBCameraIntrinsic color{800, 800, 640, 360, 1280, 720};
constexpr OBCameraIntrinsic wide{640, 640, 640, 360, 1280, 720};

GridAction checkGrid(int pid, const OBCameraIntrinsic &d, float scale = 1.0f) {
  return gridAction(pid, d, color, scale, OB_DISTORTION_BROWN_CONRADY,
                    OB_DISTORTION_BROWN_CONRADY_K6);
}

TEST(CameraProfiles, Only345LgCanResampleItsCalibratedWiderRaster) {
  EXPECT_EQ(checkGrid(GEMINI_336L_PID, color), GridAction::Direct);
  EXPECT_EQ(checkGrid(GEMINI_345LG_PID, color), GridAction::Direct);
  EXPECT_EQ(checkGrid(GEMINI_345LG_PID, wide), GridAction::Resample);
  EXPECT_EQ(checkGrid(GEMINI_336L_PID, wide), GridAction::Reject);
  EXPECT_EQ(checkGrid(GEMINI_336LG_PID, color), GridAction::Reject);
  auto shifted = color;
  shifted.cx += 0.001f;
  EXPECT_EQ(checkGrid(GEMINI_336L_PID, shifted), GridAction::Reject);
  shifted = wide;
  shifted.cy += 10;
  EXPECT_EQ(checkGrid(GEMINI_345LG_PID, shifted), GridAction::Reject);
  shifted = wide;
  shifted.fx = 700;
  EXPECT_EQ(checkGrid(GEMINI_345LG_PID, shifted), GridAction::Reject);
}

TEST(CameraProfiles, RejectInvalidUnitsDimensionsAndCalibrationEvenIfRastersMatch) {
  for (const int pid : {GEMINI_336L_PID, GEMINI_345LG_PID}) {
    EXPECT_EQ(checkGrid(pid, color, 0.1f), GridAction::Reject);
    EXPECT_EQ(checkGrid(pid, color, std::numeric_limits<float>::quiet_NaN()), GridAction::Reject);
    EXPECT_EQ(gridAction(pid, color, color, 1, OB_DISTORTION_KANNALA_BRANDT4, OB_DISTORTION_NONE),
              GridAction::Reject);
    const auto expect_rejected = [pid](const OBCameraIntrinsic &k) {
      EXPECT_EQ(gridAction(pid, k, k, 1, OB_DISTORTION_NONE, OB_DISTORTION_NONE),
                GridAction::Reject);
    };
    auto invalid = color;
    invalid.height = 360;
    expect_rejected(invalid);
    invalid = color;
    invalid.fx = std::numeric_limits<float>::infinity();
    expect_rejected(invalid);
    invalid = color;
    invalid.fy = 0;
    expect_rejected(invalid);
    invalid = color;
    invalid.cx = -1;
    expect_rejected(invalid);
  }
}

}  // namespace
}  // namespace orbbec_camera

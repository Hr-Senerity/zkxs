#pragma once

#include <cmath>
#include "libobsensor/h/ObTypes.h"
#include "orbbec_camera/constants.h"

namespace orbbec_camera {

inline bool matchesDevicePid(int expected, int actual) {
  return expected == 0 || expected == actual;
}

namespace nv12_d2c {

constexpr int kWidth = 1280;
constexpr int kHeight = 720;

inline bool colorProfile(int width, int height, int fps, OBFormat format) {
  return width == kWidth && height == kHeight && fps == 30 && format == OB_FORMAT_YUYV;
}

inline bool depthProfile(int pid, int width, int height, int fps, OBFormat format) {
  return width == 640 && fps == 30 && format == OB_FORMAT_Y16 &&
         ((pid == GEMINI_345LG_PID && height == 480) || (pid == GEMINI_336L_PID && height == 360));
}

inline bool sameRaster(const OBCameraIntrinsic &d, const OBCameraIntrinsic &c) {
  return d.width == c.width && d.height == c.height && d.fx == c.fx && d.fy == c.fy &&
         d.cx == c.cx && d.cy == c.cy;
}

enum class GridAction { Reject, Direct, Resample };

// After HW D2C the 336L depth grid must match color exactly. Only the 345Lg
// has a verified wider grid that can be corrected using measured intrinsics.
inline GridAction gridAction(int pid, const OBCameraIntrinsic &d, const OBCameraIntrinsic &c,
                             float depth_scale, OBCameraDistortionModel depth_model,
                             OBCameraDistortionModel color_model) {
  const auto valid = [](const OBCameraIntrinsic &k) {
    return k.width == kWidth && k.height == kHeight && std::isfinite(k.fx) &&
           std::isfinite(k.fy) && k.fx > 0 && k.fy > 0 && k.cx >= 0 && k.cx < kWidth &&
           k.cy >= 0 && k.cy < kHeight;
  };
  if ((pid != GEMINI_345LG_PID && pid != GEMINI_336L_PID) || depth_scale != 1.0f ||
      !valid(d) || !valid(c) || depth_model == OB_DISTORTION_KANNALA_BRANDT4 ||
      color_model == OB_DISTORTION_KANNALA_BRANDT4) {
    return GridAction::Reject;
  }
  if (sameRaster(d, c)) return GridAction::Direct;
  if (pid == GEMINI_345LG_PID && std::abs(d.fx / c.fx - 0.8f) <= 0.01f &&
      std::abs(d.fy / c.fy - 0.8f) <= 0.01f && std::abs(d.cx - c.cx) <= kWidth * 0.01f &&
      std::abs(d.cy - c.cy) <= kHeight * 0.01f) {
    return GridAction::Resample;
  }
  return GridAction::Reject;
}

}  // namespace nv12_d2c
}  // namespace orbbec_camera

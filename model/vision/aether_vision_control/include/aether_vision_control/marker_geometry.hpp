#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace aether_vision_control
{
using Corners = std::array<cv::Point2d, 4>;

struct Camera
{
  cv::Matx33d matrix;
  std::vector<double> distortion;
  cv::Size size;
  bool fisheye{};
};

struct Depth
{
  cv::Mat image;
  double meters_per_unit{};
  int64_t stamp_ns{};
};

enum class GeometrySource {invalid, pnp, depth};
enum class GeometryError {none, input, quality, conflict};

struct MarkerGeometry
{
  int64_t stamp_ns{};
  GeometrySource source{GeometrySource::invalid};
  GeometryError error{GeometryError::quality};
  cv::Vec3d center{};
  std::optional<cv::Vec3d> normal;
  double reprojection_px{};
  double depth_fraction{};
  double depth_spread_m{};
  double plane_fraction{};
};

struct Mount
{
  cv::Matx33d rotation;
  cv::Vec3d translation;
};

// Corners are top-left, top-right, bottom-right, bottom-left in marker coordinates.
// Depth is aligned to this color camera; the caller owns its backing storage for this call.
MarkerGeometry estimate_marker(
  const Corners & corners, const Camera & camera, int64_t stamp_ns,
  double side_m, const std::optional<Depth> & depth, const Mount & mount);

// Returns a predicted minimum four-corner margin after a planar body motion.
double projected_margin(
  const Corners & corners, const Camera & camera, const MarkerGeometry & marker,
  const Mount & mount, double x, double y, double yaw);
}

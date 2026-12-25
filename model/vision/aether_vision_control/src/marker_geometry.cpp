#include "aether_vision_control/marker_geometry.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace aether_vision_control
{
namespace
{
constexpr double min_depth = 0.12;
constexpr double max_depth = 8.0;

std::vector<cv::Point2d> rays(const std::vector<cv::Point2d> & pixels, const Camera & camera)
{
  std::vector<cv::Point2d> normalized;
  if (camera.fisheye) {
    cv::fisheye::undistortPoints(pixels, normalized, camera.matrix, camera.distortion);
  } else {
    cv::undistortPoints(pixels, normalized, camera.matrix, camera.distortion);
  }
  return normalized;
}

std::vector<cv::Point2d> project(const std::vector<cv::Point3d> & points, const Camera & camera)
{
  std::vector<cv::Point2d> projected;
  if (camera.fisheye) {
    cv::fisheye::projectPoints(
      points, projected, cv::Vec3d{}, cv::Vec3d{}, camera.matrix, camera.distortion);
  } else {
    cv::projectPoints(
      points, cv::Vec3d{}, cv::Vec3d{}, camera.matrix, camera.distortion, projected);
  }
  return projected;
}

bool valid_depth(double z)
{
  return std::isfinite(z) && z >= min_depth && z <= max_depth;
}

double median(std::vector<double> values)
{
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

cv::Vec3d facing_camera(cv::Vec3d normal, const cv::Vec3d & center)
{
  return normal.dot(center) > 0 ? -normal : normal;
}

MarkerGeometry pnp(
  const Corners & corners, const std::vector<cv::Point2d> & normalized,
  const Camera & camera, double side)
{
  MarkerGeometry result;
  if (!(side > 0 && std::isfinite(side))) {
    return result;
  }
  const auto h = side / 2;
  const std::vector<cv::Point3d> square{{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  std::vector<cv::Vec3d> rotations, translations;
  cv::solvePnPGeneric(square, normalized, cv::Matx33d::eye(), cv::noArray(),
    rotations, translations, false, cv::SOLVEPNP_IPPE_SQUARE);
  // The homography-based seed also covers IPPE's numerical singularity near a half turn.
  cv::Vec3d planar_rotation, planar_translation;
  if (cv::solvePnP(square, normalized, cv::Matx33d::eye(), cv::noArray(),
      planar_rotation, planar_translation, false, cv::SOLVEPNP_ITERATIVE))
  {
    rotations.push_back(planar_rotation);
    translations.push_back(planar_translation);
  }
  std::vector<MarkerGeometry> candidates;
  for (std::size_t i = 0; i < rotations.size(); ++i) {
    if (!valid_depth(translations[i][2])) {
      continue;
    }
    cv::Matx33d rotation;
    cv::Rodrigues(rotations[i], rotation);
    std::vector<cv::Point3d> points;
    for (const auto & corner : square) {
      const cv::Vec3d point = rotation * cv::Vec3d(corner) + translations[i];
      if (point[2] <= 0 || !std::isfinite(cv::norm(point))) {
        break;
      }
      points.emplace_back(point);
    }
    if (points.size() != square.size()) {
      continue;
    }
    const auto pixels = project(points, camera);
    double squared_error = 0;
    for (std::size_t c = 0; c < corners.size(); ++c) {
      const auto difference = pixels[c] - corners[c];
      squared_error += difference.dot(difference);
    }
    const auto error = std::sqrt(squared_error / 4);
    if (error <= 2.0) {
      MarkerGeometry candidate;
      candidate.center = translations[i];
      candidate.normal = facing_camera(
        {rotation(0, 2), rotation(1, 2), rotation(2, 2)}, candidate.center);
      candidate.reprojection_px = error;
      candidate.source = GeometrySource::pnp;
      candidate.error = GeometryError::none;
      candidates.push_back(candidate);
    }
  }
  if (candidates.empty()) {
    return result;
  }
  std::ranges::sort(candidates, {}, &MarkerGeometry::reprojection_px);
  result = candidates.front();
  for (std::size_t i = 1; i < candidates.size(); ++i) {
    const auto & alternate = candidates[i];
    if (alternate.reprojection_px - result.reprojection_px < 0.35 &&
      (cv::norm(*result.normal - *alternate.normal) > 0.17 ||
      cv::norm(result.center - alternate.center) > 0.03))
    {
      return {};
    }
  }
  return result;
}

struct Plane
{
  cv::Vec3d normal;
  double offset{};
  double fraction{};
};

std::optional<Plane> fit_plane(const std::vector<cv::Vec3d> & points, double near_z)
{
  if (points.size() < 24) {
    return std::nullopt;
  }
  const double tolerance = 0.012 + 0.008 * near_z;
  std::minstd_rand random(73);
  std::uniform_int_distribution<std::size_t> sample(0, points.size() - 1);
  std::vector<cv::Vec3d> best;
  double best_error = std::numeric_limits<double>::infinity();
  for (int attempt = 0; attempt < 64; ++attempt) {
    const auto & a = points[sample(random)];
    const auto & b = points[sample(random)];
    const auto & c = points[sample(random)];
    const auto cross = (b - a).cross(c - a);
    const double length = cv::norm(cross);
    if (length < 1e-5) {
      continue;
    }
    const auto normal = cross / length;
    std::vector<cv::Vec3d> inliers;
    double error = 0;
    for (const auto & point : points) {
      const auto residual = std::abs(normal.dot(point - a));
      if (residual <= tolerance) {
        inliers.push_back(point);
        error += residual;
      }
    }
    if (inliers.size() > best.size() || (inliers.size() == best.size() && error < best_error)) {
      best = std::move(inliers);
      best_error = error;
    }
  }
  if (best.size() < 24 || best.size() < 0.68 * points.size()) {
    return std::nullopt;
  }
  cv::Vec3d mean{};
  for (const auto & point : best) {
    mean += point;
  }
  mean /= static_cast<double>(best.size());
  cv::Matx33d covariance = cv::Matx33d::zeros();
  for (const auto & point : best) {
    const auto delta = point - mean;
    covariance += delta * delta.t();
  }
  covariance *= 1.0 / best.size();
  cv::Vec3d eigenvalues;
  cv::Matx33d vectors;
  cv::eigen(covariance, eigenvalues, vectors);
  if (eigenvalues[1] < 0.00004 || eigenvalues[2] > tolerance * tolerance / 3 ||
    eigenvalues[2] > 0.22 * eigenvalues[1])
  {
    return std::nullopt;
  }
  const auto normal = facing_camera({vectors(2, 0), vectors(2, 1), vectors(2, 2)}, mean);
  return Plane{normal, normal.dot(mean), static_cast<double>(best.size()) / points.size()};
}

MarkerGeometry from_depth(
  const Corners & corners, const Camera & camera, const cv::Vec3d & center_ray, const Depth & depth)
{
  MarkerGeometry result;
  if (depth.image.size() != camera.size || !(depth.meters_per_unit > 0) ||
    !std::isfinite(depth.meters_per_unit) ||
    (depth.image.type() != CV_16UC1 && depth.image.type() != CV_32FC1))
  {
    return result;
  }
  const auto center_pixels = project({cv::Point3d(center_ray)}, camera);
  const auto center = center_pixels.front();
  std::vector<cv::Point2f> inner, middle;
  for (const auto & corner : corners) {
    inner.emplace_back(center + 0.72 * (corner - center));
    middle.emplace_back(center + 0.33 * (corner - center));
  }
  const auto box = cv::boundingRect(inner) & cv::Rect(0, 0, camera.size.width, camera.size.height);
  const auto step = std::max(1, std::min(box.width, box.height) / 18);
  std::vector<double> central, distances;
  std::vector<cv::Point2d> pixels;
  std::size_t central_sites = 0, plane_sites = 0;
  for (int y = box.y; y < box.br().y; y += step) {
    for (int x = box.x; x < box.br().x; x += step) {
      const cv::Point2f pixel(x, y);
      if (cv::pointPolygonTest(inner, pixel, false) < 0) {
        continue;
      }
      ++plane_sites;
      const bool central_pixel = cv::pointPolygonTest(middle, pixel, false) >= 0;
      central_sites += central_pixel;
      const auto raw = depth.image.type() == CV_16UC1 ?
        static_cast<double>(depth.image.at<uint16_t>(y, x)) : depth.image.at<float>(y, x);
      const double z = raw * depth.meters_per_unit;
      if (valid_depth(z)) {
        pixels.emplace_back(pixel);
        distances.push_back(z);
        if (central_pixel) {
          central.push_back(z);
        }
      }
    }
  }
  if (central.size() < 6 || central.size() < 0.5 * central_sites) {
    return result;
  }
  const auto z = median(central);
  std::vector<double> deviations;
  for (const double value : central) {
    deviations.push_back(std::abs(z - value));
  }
  result.depth_fraction = static_cast<double>(central.size()) / central_sites;
  result.depth_spread_m = median(deviations);
  if (result.depth_spread_m > 0.06 + 0.025 * z) {
    return result;
  }
  result.center = center_ray * z;
  result.source = GeometrySource::depth;
  result.error = GeometryError::none;
  if (pixels.size() < 0.55 * plane_sites) {
    return result;
  }
  const auto normalized = rays(pixels, camera);
  std::vector<cv::Vec3d> points;
  for (std::size_t i = 0; i < pixels.size(); ++i) {
    if (std::abs(distances[i] - z) <= 0.16 + 0.10 * z) {
      points.emplace_back(normalized[i].x * distances[i], normalized[i].y * distances[i], distances[i]);
    }
  }
  if (points.size() < 0.65 * pixels.size()) {
    return result;
  }
  const auto plane = fit_plane(points, z);
  if (plane && std::abs(plane->normal.dot(center_ray)) > 0.1) {
    const auto intersection = plane->offset / plane->normal.dot(center_ray);
    if (valid_depth(intersection) && std::abs(intersection - z) < 0.04 + 0.03 * z) {
      result.center = center_ray * intersection;
      result.normal = plane->normal;
      result.plane_fraction = plane->fraction;
    }
  }
  return result;
}
}

MarkerGeometry estimate_marker(
  const Corners & corners, const Camera & camera, int64_t stamp_ns,
  double side_m, const std::optional<Depth> & depth, const Mount & mount)
{
  MarkerGeometry invalid;
  invalid.stamp_ns = stamp_ns;
  invalid.error = GeometryError::input;
  if (stamp_ns <= 0 || camera.size.empty() || !cv::checkRange(cv::Mat(camera.matrix)) ||
    camera.matrix(0, 0) <= 0 || camera.matrix(1, 1) <= 0 ||
    !std::ranges::all_of(camera.distortion, [](double d) {return std::isfinite(d);}))
  {
    return invalid;
  }
  std::vector<cv::Point2f> polygon;
  for (std::size_t i = 0; i < corners.size(); ++i) {
    const auto & p = corners[i];
    if (!(p.x >= 0 && p.y >= 0 && p.x < camera.size.width && p.y < camera.size.height) ||
      cv::norm(p - corners[(i + 1) % corners.size()]) < 8)
    {
      return invalid;
    }
    polygon.emplace_back(p);
  }
  if (!cv::isContourConvex(polygon) || cv::contourArea(polygon, true) < 80) {
    return invalid;
  }
  try {
    const auto normalized = rays({corners.begin(), corners.end()}, camera);
    const auto diagonal = normalized[2] - normalized[0];
    const auto other = normalized[3] - normalized[1];
    const auto divisor = diagonal.cross(other);
    if (std::abs(divisor) < 1e-10) {
      return invalid;
    }
    const auto center = normalized[0] +
      diagonal * ((normalized[1] - normalized[0]).cross(other) / divisor);
    const auto depth_result = depth && depth->stamp_ns > 0 &&
      std::abs(stamp_ns - depth->stamp_ns) <= 30000000 ?
      from_depth(corners, camera, {center.x, center.y, 1}, *depth) : MarkerGeometry{};
    MarkerGeometry pose;
    try {
      pose = pnp(corners, normalized, camera, side_m);
    } catch (const cv::Exception &) {
      // Degenerate PnP can still leave a usable depth measurement.
    }
    if (pose.source != GeometrySource::invalid && depth_result.source != GeometrySource::invalid) {
      const auto pnp_x = (mount.rotation * pose.center + mount.translation)[0];
      const auto depth_x = (mount.rotation * depth_result.center + mount.translation)[0];
      if (std::abs(pnp_x - depth_x) > std::max(0.08, 0.10 * std::abs(depth_x))) {
        invalid.error = GeometryError::conflict;
        return invalid;
      }
      pose.depth_fraction = depth_result.depth_fraction;
      pose.depth_spread_m = depth_result.depth_spread_m;
    }
    auto result = pose.source == GeometrySource::invalid ? depth_result : pose;
    result.stamp_ns = stamp_ns;
    return result;
  } catch (const cv::Exception &) {
    return invalid;
  }
}

double projected_margin(
  const Corners & corners, const Camera & camera, const MarkerGeometry & marker,
  const Mount & mount, double x, double y, double yaw)
{
  const auto normalized = rays({corners.begin(), corners.end()}, camera);
  const auto c = std::cos(yaw);
  const auto s = std::sin(yaw);
  const cv::Matx33d inverse(c, s, 0, -s, c, 0, 0, 0, 1);
  std::vector<cv::Point3d> predicted;
  for (const auto & point : normalized) {
    const cv::Vec3d ray(point.x, point.y, 1);
    double z = marker.center[2];
    if (marker.normal && std::abs(marker.normal->dot(ray)) > 0.1) {
      z = marker.normal->dot(marker.center) / marker.normal->dot(ray);
    }
    const auto old_point = mount.rotation * (ray * z) + mount.translation;
    const auto new_point = inverse * (old_point - cv::Vec3d(x, y, 0));
    const auto optical = mount.rotation.t() * (new_point - mount.translation);
    if (optical[2] <= 0.05) {
      return -1;
    }
    predicted.emplace_back(optical);
  }
  double margin = std::numeric_limits<double>::infinity();
  for (const auto & p : project(predicted, camera)) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      return -1;
    }
    margin = std::min({margin, p.x, p.y, camera.size.width - 1 - p.x, camera.size.height - 1 - p.y});
  }
  return margin;
}
}

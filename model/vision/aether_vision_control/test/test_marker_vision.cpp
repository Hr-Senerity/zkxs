#include "aether_vision_control/tracker.hpp"

#include "aether_vision_control/jpeg_gray.hpp"
#include <opencv2/imgcodecs.hpp>
#include <apriltag/apriltag.h>
#include <apriltag/tag36h11.h>
#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>

#include <cmath>
#include <cstdlib>

namespace aether_vision_control
{
namespace
{
const Camera camera{{420, 0, 320, 0, 420, 240, 0, 0, 1}, {}, {640, 480}};
const Mount mount{{0, 0, 1, -1, 0, 0, 0, -1, 0}, {0.04, 0, 0.35}};
constexpr int64_t stamp = 1000000000;
constexpr double side = 0.16;

Corners rendered(cv::Vec3d center, cv::Vec3d outward)
{
  const cv::Vec3d right = cv::normalize(outward.cross(cv::Vec3d(0, 1, 0)));
  Corners corners;
  for (int i = 0; i < 4; ++i) {
    const auto point = center + ((i == 0 || i == 3) ? -side / 2 : side / 2) * right +
      cv::Vec3d(0, i < 2 ? -side / 2 : side / 2, 0);
    corners[i] = {320 + 420 * point[0] / point[2], 240 + 420 * point[1] / point[2]};
  }
  return corners;
}

Observation sight(
  const std::string & identity, cv::Vec3d base_center, cv::Vec3d base_normal, int64_t time)
{
  MarkerGeometry geometry;
  geometry.source = GeometrySource::pnp;
  geometry.center = mount.rotation.t() * (base_center - mount.translation);
  geometry.normal = mount.rotation.t() * base_normal;
  geometry.stamp_ns = time;
  return {{identity, rendered(geometry.center, *geometry.normal)}, geometry};
}

cv::Mat plane_depth(const cv::Vec3d & center, const cv::Vec3d & normal)
{
  cv::Mat depth(camera.size, CV_16UC1);
  for (int y = 0; y < depth.rows; ++y) {
    for (int x = 0; x < depth.cols; ++x) {
      const cv::Vec3d ray((x - 320) / 420.0, (y - 240) / 420.0, 1);
      depth.at<uint16_t>(y, x) = static_cast<uint16_t>(std::round(
        1000 * normal.dot(center) / normal.dot(ray)));
    }
  }
  return depth;
}

TEST(Geometry, PnpDepthPlaneFallbackConflictAndTiming)
{
  const cv::Vec3d center(0.14, -0.01, 1.14);
  const cv::Vec3d normal = cv::normalize(cv::Vec3d(0.38, 0, -1));
  const auto corners = rendered(center, normal);
  const auto pose = estimate_marker(corners, camera, stamp, side, std::nullopt, mount);
  ASSERT_EQ(pose.source, GeometrySource::pnp);
  ASSERT_TRUE(pose.normal);
  EXPECT_LT(cv::norm(pose.center - center), 0.01);
  EXPECT_LT(cv::norm(*pose.normal - normal), 0.03);

  Depth input{plane_depth(center, normal), 0.001, stamp};
  const auto depth = estimate_marker(corners, camera, stamp, 0, input, mount);
  ASSERT_EQ(depth.source, GeometrySource::depth);
  ASSERT_TRUE(depth.normal);
  EXPECT_LT(cv::norm(depth.center - center), 0.01);
  EXPECT_LT(cv::norm(*depth.normal - normal), 0.05);
  auto distorted = corners;
  distorted[3].y += 12;
  EXPECT_EQ(estimate_marker(distorted, camera, stamp, side, input, mount).source,
    GeometrySource::depth);
  EXPECT_EQ(estimate_marker(corners, camera, stamp, side * 2, input, mount).error,
    GeometryError::conflict);
  input.stamp_ns -= 40000000;
  EXPECT_EQ(estimate_marker(corners, camera, stamp, 0, input, mount).source, GeometrySource::invalid);
  input.stamp_ns = stamp;
  input.image.setTo(0);
  EXPECT_EQ(estimate_marker(corners, camera, stamp, 0, input, mount).source, GeometrySource::invalid);
}

std::vector<uint8_t> color_jpeg(const cv::Mat & gray)
{
  cv::Mat color;
  cv::cvtColor(gray, color, cv::COLOR_GRAY2BGR);
  std::vector<uint8_t> bytes;
  EXPECT_TRUE(cv::imencode(".jpg", color, bytes));
  return bytes;
}

TEST(Detection, InvalidJpegNeverBecomesAnImage)
{
  cv::Mat gray(camera.size, CV_8UC1, cv::Scalar(128));
  auto bytes = color_jpeg(gray);
  EXPECT_TRUE(decode_gray_jpeg({}, camera.size).empty());
  EXPECT_TRUE(decode_gray_jpeg(bytes, {640, 481}).empty());
  EXPECT_TRUE(decode_gray_jpeg(bytes, {8192, 8192}).empty());
  bytes.pop_back();
  EXPECT_TRUE(decode_gray_jpeg(bytes, camera.size).empty());
  bytes = {0xff, 0xd8, 0, 0, 0xff, 0xd9};
  EXPECT_TRUE(decode_gray_jpeg(bytes, camera.size).empty());
  ASSERT_TRUE(cv::imencode(".jpg", gray, bytes, {cv::IMWRITE_JPEG_PROGRESSIVE, 1}));
  EXPECT_TRUE(decode_gray_jpeg(bytes, camera.size).empty());
  ASSERT_TRUE(cv::imencode(".jpg", gray, bytes));
  EXPECT_EQ(decode_gray_jpeg(bytes, camera.size).size(), camera.size);
}

TEST(Geometry, Tag36h11BlackSquare50mm)
{
  // The 10-cell raster includes one white cell per edge. Only 8 cells span the black square.
  auto * family = tag36h11_create();
  auto * tag = apriltag_to_image(family, 7);
  ASSERT_NE(tag, nullptr);
  const auto raster = cv::Mat(tag->height, tag->width, CV_8UC1, tag->buf, tag->stride).clone();
  std::free(tag->buf);
  std::free(tag);
  tag36h11_destroy(family);
  ASSERT_EQ(raster.size(), cv::Size(10, 10));
  Detector detector;
  for (int cell : {3, 5}) {
    SCOPED_TRACE(cell);
    const int width = 10 * cell;
    const cv::Rect box(320 - width / 2, 240 - width / 2, width, width);
    cv::Mat canvas(camera.size, CV_8UC1, cv::Scalar(255));
    cv::resize(raster, canvas(box), box.size(), 0, 0, cv::INTER_NEAREST);
    const auto tags = detector.detect(Feature::april_tag, canvas);
    ASSERT_EQ(tags.size(), 1u);
    const auto & corners = tags.front().corners;
    EXPECT_NEAR(cv::norm(corners[1] - corners[0]), 8 * cell, 0.6);
    // At fx=420 px a 50 mm black square spans 24 or 40 px at these optical depths.
    const double z = cell == 3 ? 0.875 : 0.525;
    // Isolate metric calibration from the planar ambiguity of subpixel detector corners.
    const double radius = 4 * cell;
    const Corners ideal{{{320 - radius, 240 - radius}, {320 + radius, 240 - radius},
      {320 + radius, 240 + radius}, {320 - radius, 240 + radius}}};
    const auto pose = estimate_marker(ideal, camera, stamp, 0.05, {}, mount);
    ASSERT_EQ(pose.source, GeometrySource::pnp);
    EXPECT_NEAR(pose.center[2], z, 0.001);
    const Depth depth{plane_depth({0, 0, z}, {0, 0, -1}), 0.001, stamp};
    const auto decoded = estimate_marker(corners, camera, stamp, 0.05, depth, mount);
    ASSERT_NE(decoded.source, GeometrySource::invalid);
    ASSERT_TRUE(decoded.normal);
    EXPECT_NEAR(decoded.center[2], z, 0.015);
    const auto prefix = "black_" + std::to_string(8 * cell) + "px_";
    RecordProperty(prefix + "pnp_m", std::to_string(pose.center[2]));
    RecordProperty(prefix + "decoded_m", std::to_string(decoded.center[2]));
    RecordProperty(prefix + "source", decoded.source == GeometrySource::pnp ? "pnp" : "depth");
    EXPECT_EQ(estimate_marker(ideal, camera, stamp, 0.16, depth, mount).error,
      GeometryError::conflict);
  }
}

TEST(Detection, ReadsActualTagAndRawQrIncludingDuplicateIdentities)
{
  Detector detector;
  cv::Mat canvas(camera.size, CV_8UC1, cv::Scalar(255));
  auto * family = tag36h11_create();
  auto * tag = apriltag_to_image(family, 7);
  ASSERT_NE(tag, nullptr);
  const cv::Mat tiny(tag->height, tag->width, CV_8UC1, tag->buf, tag->stride);
  cv::resize(tiny, canvas(cv::Rect(200, 120, 200, 200)), {200, 200}, 0, 0, cv::INTER_NEAREST);
  std::free(tag->buf);
  std::free(tag);
  tag36h11_destroy(family);
  const auto tags = detector.detect(Feature::april_tag, canvas);
  ASSERT_EQ(tags.size(), 1u);
  EXPECT_EQ(tags.front().identity, "7");
  EXPECT_EQ(estimate_marker(tags.front().corners, camera, stamp, side, {}, mount).source,
    GeometrySource::pnp);

  const auto mono = decode_gray_jpeg(color_jpeg(canvas), camera.size);
  ASSERT_FALSE(mono.empty());
  EXPECT_EQ(mono.type(), CV_8UC1);
  const auto compressed_tags = detector.detect(Feature::april_tag, mono);
  ASSERT_EQ(compressed_tags.size(), 1u);
  EXPECT_EQ(compressed_tags.front().identity, tags.front().identity);

  canvas.setTo(255);
  cv::Mat qr;
  cv::QRCodeEncoder::create()->encode("P2-QR-A", qr);
  cv::resize(qr, canvas(cv::Rect(80, 120, 180, 180)), {180, 180}, 0, 0, cv::INTER_NEAREST);
  cv::resize(qr, canvas(cv::Rect(380, 120, 180, 180)), {180, 180}, 0, 0, cv::INTER_NEAREST);
  const auto codes = detector.detect(Feature::qr, canvas);
  ASSERT_EQ(codes.size(), 2u);
  EXPECT_EQ(codes[0].identity, "P2-QR-A");
  EXPECT_EQ(codes[1].identity, "P2-QR-A");
  const auto qr_gray = decode_gray_jpeg(color_jpeg(canvas), camera.size);
  ASSERT_FALSE(qr_gray.empty());
  const auto compressed_codes = detector.detect(Feature::qr, qr_gray);
  ASSERT_EQ(compressed_codes.size(), 2u);
  EXPECT_EQ(compressed_codes[0].identity, codes[0].identity);
  EXPECT_EQ(compressed_codes[1].identity, codes[1].identity);
}

TEST(Tracking, AprilSettlesOnceAndQrResumesOnlySameIdentity)
{
  Tracker tracker;
  const cv::Vec3d normal(-1, 0, 0);
  tracker.reset(Feature::april_tag);
  const auto near = sight("0", {0.66, 0, 0.35}, normal, stamp);
  EXPECT_GT(tracker.update({near}, camera, mount, 0.60, true, stamp).forward, 0);
  const auto wrong = sight("1", {1.0, 0, 0.35}, normal, stamp + 1);
  EXPECT_EQ(tracker.update({wrong}, camera, mount, 0.60, false, stamp + 1).forward, 0);
  ASSERT_TRUE(tracker.identity());
  EXPECT_EQ(*tracker.identity(), "0");
  for (const auto now : {stamp + 100000000, stamp + 260000000}) {
    const auto at_stop = sight("0", {0.61, 0, 0.35}, normal, now);
    EXPECT_EQ(tracker.update({at_stop, wrong}, camera, mount, 0.60, true, now).forward, 0);
  }
  ASSERT_EQ(tracker.state(), TrackingState::completed);
  const auto far = sight("0", {1.2, 0, 0.35}, normal, stamp + 300000000);
  EXPECT_EQ(tracker.update({far}, camera, mount, 0.60, true, stamp + 300000000).forward, 0);

  tracker.reset(Feature::qr);
  EXPECT_EQ(tracker.update({far, far}, camera, mount, 0.60, true, far.geometry.stamp_ns).forward, 0);
  EXPECT_GT(tracker.update({far}, camera, mount, 0.60, true, far.geometry.stamp_ns).forward, 0);
  const auto next = stamp + 400000000;
  const auto stopped = sight("0", {0.62, 0, 0.35}, normal, next);
  EXPECT_EQ(tracker.update({stopped}, camera, mount, 0.60, true, next).forward, 0);
  EXPECT_EQ(tracker.state(), TrackingState::tracking);
  EXPECT_EQ(tracker.update({wrong}, camera, mount, 0.60, false, next + 1).forward, 0);
  const auto resumes = sight("0", {1.2, 0.1, 0.35}, normal, next + 100000000);
  EXPECT_GT(tracker.update({resumes}, camera, mount, 0.60, false,
    resumes.geometry.stamp_ns).forward, 0);
  EXPECT_EQ(tracker.update({resumes, resumes}, camera, mount, 0.60, false,
    resumes.geometry.stamp_ns).forward, 0);
}

TEST(Tracking, AprilClosesTheLoopFromBothObliqueSides)
{
  for (const double sign : {-1, 1}) {
    Tracker tracker;
    tracker.reset(Feature::april_tag);
    double x = 0, y = 0, yaw = 0;
    Motion previous{};
    const cv::Vec3d center(1.35, sign * 0.28, 0.35);
    const cv::Vec3d outward = cv::normalize(cv::Vec3d(-1, sign * 0.25, 0));
    double minimum_margin = 640;
    for (int iteration = 0; iteration < 400 && tracker.state() != TrackingState::completed; ++iteration) {
      const auto now = stamp + iteration * 100000000LL;
      const cv::Matx33d local(
        std::cos(yaw), std::sin(yaw), 0, -std::sin(yaw), std::cos(yaw), 0, 0, 0, 1);
      const auto observation = sight("0", local * (center - cv::Vec3d(x, y, 0)), local * outward, now);
      minimum_margin = std::min(minimum_margin,
        projected_margin(observation.detection.corners, camera, observation.geometry, mount, 0, 0, 0));
      const auto motion = tracker.update({observation}, camera, mount, 0.60,
        previous.forward == 0 && previous.yaw_rate == 0, now);
      x += 0.1 * motion.forward * std::cos(yaw + 0.05 * motion.yaw_rate);
      y += 0.1 * motion.forward * std::sin(yaw + 0.05 * motion.yaw_rate);
      yaw += 0.1 * motion.yaw_rate;
      previous = motion;
    }
    EXPECT_EQ(tracker.state(), TrackingState::completed) << x << ", " << y << ", " << yaw;
    EXPECT_GT(minimum_margin, 0);
    EXPECT_LT(cv::norm(cv::Vec2d(x, y) - cv::Vec2d(
      (center + 0.60 * outward)[0], (center + 0.60 * outward)[1])), 0.07);
    EXPECT_NEAR(yaw, std::atan2(-outward[1], -outward[0]), 0.08);
  }
}

TEST(Tracking, QrAtTheImageEdgeTurnsInwardWithoutRushingForward)
{
  Tracker tracker;
  tracker.reset(Feature::qr);
  const auto edge = sight("A", {0.94, 0.58, 0.35}, {-1, 0, 0}, stamp);
  const auto margin = projected_margin(edge.detection.corners, camera, edge.geometry, mount, 0, 0, 0);
  ASSERT_GT(margin, 0);
  ASSERT_LT(margin, 22);
  const auto motion = tracker.update({edge}, camera, mount, 0.60, true, stamp);
  EXPECT_GT(motion.yaw_rate, 0);
  const auto midpoint = sight("A", {0.94, 0, 0.35}, {-1, 0, 0}, stamp + 1);
  EXPECT_LT(motion.forward, tracker.update({midpoint}, camera, mount, 0.60, true, stamp + 1).forward);
}
}
}

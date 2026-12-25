#include "aether_vision_control/tracker.hpp"

#include <ZXing/ReadBarcode.h>
#include <apriltag/apriltag.h>
#include <apriltag/tag36h11.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace aether_vision_control
{
namespace
{
// For a square pose, any clockwise cyclic shift gives the same center and normal.
Corners clockwise(Corners points)
{
  cv::Point2d center{};
  for (const auto & point : points) {
    center += point * 0.25;
  }
  std::ranges::sort(points, [&](const auto & a, const auto & b) {
    return std::atan2(a.y - center.y, a.x - center.x) <
           std::atan2(b.y - center.y, b.x - center.x);
  });
  return points;
}
}

struct Detector::April
{
  apriltag_family_t * family = tag36h11_create();
  apriltag_detector_t * detector = apriltag_detector_create();

  April()
  {
    apriltag_detector_add_family_bits(detector, family, 1);
    detector->nthreads = 1;
    detector->quad_decimate = 1;
  }

  ~April()
  {
    apriltag_detector_destroy(detector);
    tag36h11_destroy(family);
  }
};

Detector::Detector() : april_(std::make_unique<April>()) {}
Detector::~Detector() = default;

std::vector<Detection> Detector::detect(Feature feature, const cv::Mat & mono)
{
  std::vector<Detection> found;
  if (mono.empty() || mono.type() != CV_8UC1 ||
    mono.step > static_cast<std::size_t>(std::numeric_limits<int>::max()))
  {
    return found;
  }
  if (feature == Feature::april_tag) {
    image_u8_t image{mono.cols, mono.rows, static_cast<int>(mono.step), mono.data};
    const std::unique_ptr<zarray_t, decltype(&apriltag_detections_destroy)> results(
      apriltag_detector_detect(april_->detector, &image), apriltag_detections_destroy);
    for (int i = 0; i < zarray_size(results.get()); ++i) {
      const apriltag_detection_t * tag;
      zarray_get(results.get(), i, &tag);
      if (tag->decision_margin < 20) {
        continue;
      }
      Corners points;
      for (std::size_t corner = 0; corner < points.size(); ++corner) {
        points[corner] = {tag->p[corner][0], tag->p[corner][1]};
      }
      found.push_back({std::to_string(tag->id), clockwise(points)});
    }
  } else if (feature == Feature::qr) {
    const auto options = ZXing::ReaderOptions().setFormats(ZXing::BarcodeFormat::QRCode);
    const ZXing::ImageView image(
      mono.data, mono.cols, mono.rows, ZXing::ImageFormat::Lum, static_cast<int>(mono.step));
    for (const auto & decoded : ZXing::ReadBarcodes(image, options)) {
      if (!decoded.isValid()) {
        continue;
      }
      Corners points;
      for (std::size_t i = 0; i < points.size(); ++i) {
        const auto p = decoded.position()[i];
        points[i] = {static_cast<double>(p.x), static_cast<double>(p.y)};
      }
      const auto & bytes = decoded.bytes();
      found.push_back({std::string(bytes.begin(), bytes.end()), clockwise(points)});
    }
  }
  return found;
}
}

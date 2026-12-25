#include "aether_vision_control/vision_node.hpp"

#include <cmath>

namespace aether_vision_control
{
void VisionNode::recognize(const Result & result)
{
  if (!recognition_pub_ || !recognition_pub_->get_subscription_count()) {return;}
  const auto & src = *result.notice;
  Recognition out;
  out.vehicle_id = vehicle_;
  out.camera_id = src.camera_id;
  out.generation = src.generation;
  out.seq = src.seq;
  out.stamp_ns = src.stamp_ns;
  out.width = src.width;
  out.height = src.height;
  out.vision_id = static_cast<uint32_t>(feature_);
  out.endpoint_id = endpoint_;
  out.command_generation = generation_;
  out.status = result.failed ? Recognition::INVALID : Recognition::NO_TARGET;
  for (const auto & observation : result.observations) {
    if (out.targets.size() >= 16) {break;}
    const auto & detection = observation.detection;
    aether_nv12_frame::msg::VisionTarget target;
    // QR identity is private to the tracker, including when it is binary.
    target.label = feature_ == Feature::april_tag ? "tag36h11:" + detection.identity : "QR";
    bool visible = true;
    for (size_t i = 0; i < detection.corners.size(); ++i) {
      const auto & point = detection.corners[i];
      if (!(point.x >= 0 && point.y >= 0 && point.x < src.width && point.y < src.height)) {
        visible = false;
        break;
      }
      target.corners_xy[2 * i] = static_cast<float>(point.x);
      target.corners_xy[2 * i + 1] = static_cast<float>(point.y);
    }
    if (!visible) {
      if (out.targets.empty()) {out.status = Recognition::INVALID;}
      continue;
    }
    const auto & geometry = observation.geometry;
    if (geometry.source != GeometrySource::invalid && geometry.stamp_ns == src.stamp_ns) {
      const auto center = result.mount.rotation * geometry.center + result.mount.translation;
      const auto distance = static_cast<float>(center[0]);
      if (std::isfinite(distance) && distance > 0) {
        target.distance_valid = true;
        target.distance_m = distance;
      }
    }
    // Neither detector supplies a calibrated probability. Leave confidence invalid.
    out.targets.push_back(std::move(target));
    out.status = Recognition::OK;
  }
  recognition_pub_->publish(out);
}
}  // namespace aether_vision_control

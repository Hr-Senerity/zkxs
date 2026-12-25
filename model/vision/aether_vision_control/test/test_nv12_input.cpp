// Isolated input comparison. No camera subscriptions, velocity or task endpoints.
#include "aether_vision_control/tracker.hpp"
#include "aether_vision_control/nv12_luma.hpp"
#include "aether_nv12_frame/cpu.hpp"
#include "aether_nv12_frame/descriptor.hpp"

#include <apriltag/apriltag.h>
#include <apriltag/tag36h11.h>
#include <chrono>
#include <cstdlib>
#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect.hpp>
#include <sys/mman.h>
#include <thread>
#include <unistd.h>

namespace aether_vision_control
{
namespace
{
namespace nv = aether_nv12_frame;
using namespace std::chrono_literals;

TEST(Nv12Input, FailedSyncOrReturnNeverCallsDetector)
{
  struct View {
    bool ok;
    bool finished{};
    uint8_t bytes[4]{};
    const uint8_t * y() const {return bytes;}
    bool finish() {finished = true; return ok;}
  };
  struct Owner {
    View & view;
    nv::Format format() const {return {"camera", "optical", 2, 2, 0, 4, 2, 2};}
    bool released{}, disconnected{};
    bool release(const nv::Frame &) {
      EXPECT_TRUE(view.finished);
      released = true;
      return false;
    }
    void disconnect() {disconnected = true;}
  };
  cv::Mat buffer(2, 2, CV_8UC1);
  for (bool sync_ok : {false, true}) {
    View view{sync_ok};
    Owner owner{view};
    bool called = false;
    EXPECT_FALSE(consume_luma(buffer, view, owner, nv::Frame{1, 1, 1, 0},
      [&](const cv::Mat &) {called = true;}));
    EXPECT_TRUE(view.finished);
    EXPECT_EQ(owner.released, sync_ok);
    EXPECT_TRUE(owner.disconnected);
    EXPECT_FALSE(called);
  }
}

TEST(Nv12Input, SameFrameLumaDepthAndChroma)
{
  const nv::Format format{"camera", "color_optical", 640, 480, 64, 338048, 704, 768};
  const size_t bytes = format.uv_offset + 240 * format.uv_pitch;
  char tmp[] = "/tmp/vision-input-XXXXXX";
  ASSERT_NE(mkdtemp(tmp), nullptr);
  const auto path = std::string(tmp) + "/pool";
  const auto fd = memfd_create("vision-nv12", MFD_CLOEXEC);
  ASSERT_GE(fd, 0);
  ASSERT_EQ(ftruncate(fd, bytes), 0);
  auto * data = static_cast<uint8_t *>(mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));
  ASSERT_NE(data, MAP_FAILED);
  {
    nv::Producer producer(path, format, {fd});
    std::jthread pump([&](std::stop_token stop) {
      while (!stop.stop_requested()) {
        producer.service();
        std::this_thread::sleep_for(1ms);
      }
    });
    nv::Reader reader;
    ASSERT_TRUE(reader.connect(path));
    Detector detector;
    const Camera camera{{420, 0, 320, 0, 420, 240, 0, 0, 1}, {}, {640, 480}};
    const Mount mount{{0, 0, 1, -1, 0, 0, 0, -1, 0}, {0.04, 0, 0.35}};
    cv::Mat buffer;
    const uint8_t * first_buffer = nullptr;
    uint64_t seq = 0;
    for (auto feature : {Feature::april_tag, Feature::qr}) {
      cv::Mat reference(480, 640, CV_8UC1, cv::Scalar(255));
      if (feature == Feature::april_tag) {
        auto * family = tag36h11_create();
        auto * tag = apriltag_to_image(family, 7);
        ASSERT_NE(tag, nullptr);
        const cv::Mat tiny(tag->height, tag->width, CV_8UC1, tag->buf, tag->stride);
        cv::resize(tiny, reference(cv::Rect(295, 215, 50, 50)), {50, 50}, 0, 0, cv::INTER_NEAREST);
        std::free(tag->buf);
        std::free(tag);
        tag36h11_destroy(family);
      } else {
        cv::Mat qr;
        cv::QRCodeEncoder::create()->encode("synthetic", qr);
        cv::resize(qr, reference(cv::Rect(220, 140, 200, 200)), {200, 200}, 0, 0, cv::INTER_NEAREST);
      }
      auto expected = detector.detect(feature, reference);
      ASSERT_EQ(expected.size(), 1u);
      std::optional<uint32_t> slot;
      for (int retry = 0; retry < 200 && !slot; ++retry) {
        slot = producer.reserve();
        if (!slot) {std::this_thread::sleep_for(1ms);}
      }
      ASSERT_TRUE(slot);
      cv::Mat y(480, 640, CV_8UC1, data + format.y_offset, format.y_pitch);
      cv::Mat uv(240, 320, CV_8UC2, data + format.uv_offset, format.uv_pitch);
      reference.convertTo(y, CV_8U, 219. / 255., 16.);
      uv.setTo(cv::Scalar(128, 128));
      // BT.601 limited red patch outside detection ROI.
      y(cv::Rect(0, 0, 16, 16)).setTo(82);
      uv(cv::Rect(0, 0, 8, 8)).setTo(cv::Scalar(90, 240));
      ++seq;
      const auto published = producer.publish(*slot, seq, 1000000000 + 33000000 * seq);
      auto descriptor = nv::describe(format, published);
      auto invalid = descriptor;
      invalid.uv_pitch++;
      EXPECT_FALSE(nv::claim_frame(reader, invalid));
      buffer.create(camera.size, CV_8UC1);
      if (!first_buffer) {first_buffer = buffer.data;}
      EXPECT_EQ(first_buffer, buffer.data);
      auto grant = nv::claim_frame(reader, descriptor);
      ASSERT_EQ(grant, published);
      nv::CpuView cpu(reader.fd(grant->slot), reader.format(), nv::Backend::test_memfd);
      const cv::Mat mono(480, 640, CV_8UC1, const_cast<uint8_t *>(cpu.y()), format.y_pitch);
      const cv::Mat chroma(240, 320, CV_8UC2, const_cast<uint8_t *>(cpu.uv()), format.uv_pitch);
      cv::Mat bgr;
      cv::cvtColorTwoPlane(mono, chroma, bgr, cv::COLOR_YUV2BGR_NV12);
      EXPECT_LT(cv::norm(bgr.at<cv::Vec3b>(0, 0), cv::Vec3b(0, 0, 255)), 4);
      const cv::Mat snapshot = y.clone();
      std::vector<Detection> actual;
      const auto detect = [&](const cv::Mat & private_y) {
          EXPECT_EQ(cpu.y(), nullptr);
          EXPECT_FALSE(reader.holds(*grant));
          ASSERT_TRUE(private_y.isContinuous());
          EXPECT_EQ(private_y.step[0], format.width);
          EXPECT_EQ(private_y.data, first_buffer);
          // The only slot must be writable before detection, even if detection stalls.
          std::optional<uint32_t> reused;
          for (int retry = 0; retry < 200 && !reused; ++retry) {
            reused = producer.reserve();
            if (!reused) {std::this_thread::sleep_for(1ms);}
          }
          ASSERT_EQ(reused, slot);
          y.setTo(0);
          producer.cancel(*reused);
          EXPECT_EQ(cv::norm(private_y, snapshot, cv::NORM_INF), 0);
          actual = detector.detect(feature, private_y);
        };
      ASSERT_TRUE(consume_luma(buffer, cpu, reader, *grant, detect));
      ASSERT_EQ(actual.size(), 1u);
      EXPECT_TRUE(actual[0].identity == expected[0].identity);
      for (size_t i = 0; i < 4; ++i) {
        EXPECT_LT(cv::norm(actual[0].corners[i] - expected[0].corners[i]), 0.5);
      }
      const Depth depth{cv::Mat(480, 640, CV_16UC1, cv::Scalar(525)), .001, grant->stamp_ns};
      const double side = feature == Feature::april_tag ? 0.05 : 0.0;
      const auto estimate = estimate_marker(actual[0].corners, camera, grant->stamp_ns, side, depth, mount);
      ASSERT_NE(estimate.source, GeometrySource::invalid);
      EXPECT_NEAR(estimate.center[2], .525, .015);
      EXPECT_EQ(estimate.stamp_ns, published.stamp_ns);
      EXPECT_EQ(producer.stats().in_flight, 0u);
      EXPECT_FALSE(nv::claim_frame(reader, descriptor));
    }
  }
  EXPECT_EQ(munmap(data, bytes), 0);
  EXPECT_EQ(close(fd), 0);
  EXPECT_EQ(unlink((path + ".lock").c_str()), 0);
  EXPECT_EQ(rmdir(tmp), 0);
}
}  // namespace
}  // namespace aether_vision_control

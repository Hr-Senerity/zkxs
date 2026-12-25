#include "aether_vision_control/jpeg_gray.hpp"

#include <csetjmp>
#include <cstdio>
#include <jpeglib.h>

namespace aether_vision_control
{
namespace
{
// Keep all owned state outside the setjmp frame. libjpeg may otherwise exit the process.
struct Decoder
{
  jpeg_decompress_struct source{};
  jpeg_error_mgr errors{};
  std::jmp_buf failure;
  cv::Mat pixels;

  ~Decoder() {jpeg_destroy_decompress(&source);}

  bool read(std::span<const uint8_t> bytes, cv::Size expected)
  {
    source.err = jpeg_std_error(&errors);
    errors.error_exit = [](j_common_ptr state) {
        std::longjmp(static_cast<Decoder *>(state->client_data)->failure, 1);
      };
    errors.output_message = [](j_common_ptr) {};
    source.client_data = this;
    if (setjmp(failure)) {
      return false;
    }
    jpeg_create_decompress(&source);
    jpeg_mem_src(&source, bytes.data(), bytes.size());
    if (jpeg_read_header(&source, TRUE) != JPEG_HEADER_OK ||
      source.image_width != static_cast<JDIMENSION>(expected.width) ||
      source.image_height != static_cast<JDIMENSION>(expected.height) ||
      source.data_precision != 8 || jpeg_has_multiple_scans(&source) ||
      (source.num_components != 1 && source.num_components != 3))
    {
      return false;
    }
    source.out_color_space = JCS_GRAYSCALE;
    if (!jpeg_start_decompress(&source) || source.output_components != 1 ||
      source.output_width != source.image_width || source.output_height != source.image_height)
    {
      return false;
    }
    pixels.create(expected, CV_8UC1);
    while (source.output_scanline < source.output_height) {
      JSAMPROW row = pixels.ptr(source.output_scanline);
      if (jpeg_read_scanlines(&source, &row, 1) != 1) {
        return false;
      }
    }
    return jpeg_finish_decompress(&source) && !errors.num_warnings;
  }
};
}  // namespace

cv::Mat decode_gray_jpeg(std::span<const uint8_t> data, cv::Size expected)
{
  if (expected.width <= 0 || expected.height <= 0 || expected.width > 4096 ||
    expected.height > 4096 || data.size() < 4 || data.size() > 8 * 1024 * 1024 ||
    data[0] != 0xff || data[1] != 0xd8 || data[data.size() - 2] != 0xff || data.back() != 0xd9)
  {
    return {};
  }
  Decoder decoder;
  return decoder.read(data, expected) ? decoder.pixels : cv::Mat{};
}
}  // namespace aether_vision_control

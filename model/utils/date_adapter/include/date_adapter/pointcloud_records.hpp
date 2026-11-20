#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace date_adapter
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

inline void validate_cloud_layout(const PointCloud2 & cloud)
{
  if (cloud.point_step == 0 || std::uint64_t{cloud.width} * cloud.point_step > cloud.row_step ||
    std::uint64_t{cloud.height} * cloud.row_step != cloud.data.size())
  {
    throw std::invalid_argument("Invalid PointCloud2 point_step, row_step or data size");
  }
}

inline std::size_t field_size(std::uint8_t type)
{
  switch (type) {
    case PointField::INT8:
    case PointField::UINT8: return 1;
    case PointField::INT16:
    case PointField::UINT16: return 2;
    case PointField::INT32:
    case PointField::UINT32:
    case PointField::FLOAT32: return 4;
    case PointField::FLOAT64: return 8;
    default: return 0;
  }
}

inline const PointField & find_float_field(const PointCloud2 & cloud, const char * name)
{
  const PointField * found = nullptr;
  for (const auto & field : cloud.fields) {
    if (field.name != name) {
      continue;
    }
    if (found || field.count != 1 ||
      (field.datatype != PointField::FLOAT32 && field.datatype != PointField::FLOAT64) ||
      std::uint64_t{field.offset} + field_size(field.datatype) > cloud.point_step)
    {
      throw std::invalid_argument(std::string("Invalid or duplicate PointCloud2 field: ") + name);
    }
    found = &field;
  }
  if (!found) {
    throw std::invalid_argument(std::string("Missing PointCloud2 field: ") + name);
  }
  return *found;
}

inline bool needs_byte_swap(const PointCloud2 & cloud)
{
  const std::uint16_t one = 1;
  const bool host_big_endian = *reinterpret_cast<const std::uint8_t *>(&one) == 0;
  return cloud.is_bigendian != host_big_endian;
}

template<typename T>
T read_scalar(const std::uint8_t * data, bool swap)
{
  T value;
  if (swap) {
    std::reverse_copy(data, data + sizeof(T), reinterpret_cast<std::uint8_t *>(&value));
  } else {
    std::memcpy(&value, data, sizeof(T));
  }
  return value;
}

template<typename T>
void write_scalar(std::uint8_t * data, T value, bool swap)
{
  const auto * bytes = reinterpret_cast<const std::uint8_t *>(&value);
  if (swap) {
    std::reverse_copy(bytes, bytes + sizeof(T), data);
  } else {
    std::memcpy(data, bytes, sizeof(T));
  }
}

inline double read_field(const std::uint8_t * record, const PointField & field, bool swap)
{
  const auto * data = record + field.offset;
  return field.datatype == PointField::FLOAT32 ?
         read_scalar<float>(data, swap) : read_scalar<double>(data, swap);
}

inline void write_field(std::uint8_t * record, const PointField & field, double value, bool swap)
{
  auto * data = record + field.offset;
  if (field.datatype == PointField::FLOAT32) {
    write_scalar(data, static_cast<float>(value), swap);
  } else {
    write_scalar(data, value, swap);
  }
}

class PackedRecords
{
public:
  explicit PackedRecords(PointCloud2 & cloud) : cloud_(cloud) {}

  void retain(std::uint8_t * record)
  {
    if (size_ > std::numeric_limits<std::uint32_t>::max() - cloud_.point_step) {
      throw std::invalid_argument("PointCloud2 exceeds the packed row_step limit");
    }
    auto * destination = cloud_.data.data() + size_;
    // The packed prefix never overtakes unread points, even across padded rows.
    if (destination != record) {
      std::memmove(destination, record, cloud_.point_step);
    }
    size_ += cloud_.point_step;
  }

  void finish()
  {
    cloud_.data.resize(size_);
    cloud_.height = 1;
    cloud_.row_step = static_cast<std::uint32_t>(size_);
    cloud_.width = cloud_.row_step / cloud_.point_step;
  }

private:
  PointCloud2 & cloud_;
  std::size_t size_ = 0;
};

}  // namespace date_adapter

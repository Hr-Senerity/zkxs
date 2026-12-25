#pragma once

#include <cstddef>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "aether_mola_grid/grid_data.hpp"

namespace aether_mola_grid
{
inline constexpr std::size_t bundle_transfer_limit = 32 * 1024 * 1024;

enum class BundleFailure { missing, invalid, too_large, conflict, io };

class BundleTransferError : public std::runtime_error
{
public:
  explicit BundleTransferError(BundleFailure reason);
  const BundleFailure reason;
};

std::string export_bundle(const std::filesystem::path & version, const std::string & frame);
bool import_bundle(const std::filesystem::path & version, const std::string & frame,
  std::string_view body);
std::filesystem::path version_path(
  const std::filesystem::path & root, const std::string & map_id, const std::string & version);
std::filesystem::path create_staging(const std::filesystem::path & parent);
void write_grid(const std::filesystem::path & directory, const Geometry & geometry, const Cells & cells);
void commit_bundle(
  const std::filesystem::path & staging, const std::filesystem::path & destination,
  const std::string & map_frame);
std::pair<Geometry, Cells> read_bundle(
  const std::filesystem::path & directory, const std::string & map_frame);
std::pair<Geometry, Cells> read_bundle(
  const std::filesystem::path & directory, const std::string & map_frame, std::string & map_digest);
}

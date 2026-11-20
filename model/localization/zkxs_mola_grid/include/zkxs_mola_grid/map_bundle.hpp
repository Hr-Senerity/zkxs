#pragma once

#include <filesystem>
#include <string>
#include <utility>

#include "zkxs_mola_grid/grid_data.hpp"

namespace zkxs_mola_grid
{
std::filesystem::path version_path(
  const std::filesystem::path & root, const std::string & map_id, const std::string & version);
std::filesystem::path create_staging(const std::filesystem::path & parent);
void write_grid(const std::filesystem::path & directory, const Geometry & geometry, const Cells & cells);
void commit_bundle(
  const std::filesystem::path & staging, const std::filesystem::path & destination,
  const std::string & map_frame);
std::pair<Geometry, Cells> read_bundle(
  const std::filesystem::path & directory, const std::string & map_frame);
}

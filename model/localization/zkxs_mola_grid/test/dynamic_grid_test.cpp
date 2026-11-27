#include "zkxs_mola_grid/grid_data.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

using namespace zkxs_mola_grid;

namespace
{
void require(bool value, const char * message)
{
  if (!value) {
    throw std::runtime_error(message);
  }
}

size_t cell_at(const Geometry & geometry, double x, double y)
{
  return std::llround((y - geometry.origin_y) / geometry.resolution) * geometry.width +
    std::llround((x - geometry.origin_x) / geometry.resolution);
}
}

int main()
{
  const ScanLimits limits{0.05, 0.50, 0.25, 6.0, 8.0, 30000, 2048};
  const Point origin{-0.50, -0.20, 0.0};
  require(!live_geometry({}, limits, origin, {}), "Empty scan established geometry");
  require(!live_geometry({}, limits, origin, {
      {-1.25, -0.20, 2.0}, {0.0, 200.0, 0.2}, {-0.51, -0.20, 0.2},
      {std::numeric_limits<double>::quiet_NaN(), -0.20, 0.2}}),
    "Filtered scan established geometry");

  const std::vector<Point> first_scan{{-1.25, -0.20, 0.2}};
  const auto first = live_geometry({}, limits, origin, first_scan).value();
  require(first.width == 56 && first.height == 41 && first.resolution == 0.05 &&
    first.origin_x == -2.25 && std::abs(first.origin_y + 1.20) < 1e-8,
    "Unexpected initial lattice");
  const auto evidence = scan_evidence(first, limits, origin, first_scan);
  const auto original_wall = cell_at(first, -1.25, -0.20);
  require(evidence.occupied == std::vector<size_t>{original_wall}, "Invalid occupied cell");
  require(!evidence.free.empty(), "Initial ray did not clear free cells");
  Cells first_cells(first.size(), unknown);
  first_cells[original_wall] = occupied;
  for (const auto i : evidence.free) {
    first_cells[i] = free_cell;
  }

  const std::vector<Point> second_scan{{-3.70, -2.80, 0.2}, {1.45, 2.70, 0.2}};
  const auto second = live_geometry(first, limits, origin, second_scan).value();
  require(second.width == first.width + 128 && second.height == first.height + 128,
    "Expected growth in 64-cell blocks on all four sides");
  require(second.origin_x < first.origin_x && second.origin_y < first.origin_y,
    "Negative sides did not grow");
  require(live_geometry(second, limits, origin, second_scan) == second,
    "Unchanged evidence expanded the grid twice");
  const auto grown_cells = retain_cells(first, first_cells, second);
  require(grown_cells[cell_at(second, -1.25, -0.20)] == occupied &&
    grown_cells[cell_at(second, -0.50, -0.20)] == free_cell,
    "Growth displaced established world cells");
  const auto clearing_only = live_geometry({}, limits, origin, {{7.00, -0.20, 0.2}}).value();
  const auto clearing = scan_evidence(clearing_only, limits, origin, {{7.00, -0.20, 0.2}});
  require(clearing.occupied.empty() && !clearing.free.empty(), "Lost clearing-only evidence");

  const Geometry edge{30, 6, 0.05, 0, 0};
  Cells edge_cells(edge.size(), unknown);
  edge_cells[0] = free_cell;
  edge_cells[29] = occupied;
  const auto [cropped, archived] = archive_grid(edge, edge_cells);
  require(cropped.width == 36 && cropped.height == 3 &&
    std::abs(cropped.origin_x + 0.15) < 1e-8 && cropped.origin_y == -0.05,
    "Missing archive padding outside the original raster");
  require(archived.front() == unknown && archived.back() == unknown &&
    archived[cell_at(cropped, 0, 0)] == free_cell &&
    archived[cell_at(cropped, 1.45, 0)] == occupied, "Archive displaced established cells");

  const Geometry full{2048, 1, 0.05, 0, 0};
  bool rejected_growth = false;
  try {
    live_geometry(full, limits, {-0.5, 0.0, 0.0}, {{-1.0, 0.0, 0.2}});
  } catch (const std::length_error &) {
    rejected_growth = true;
  }
  require(rejected_growth, "Grid accepted evidence past the extent limit");
  bool rejected_archive = false;
  try {
    archive_grid(full, Cells(full.size(), free_cell));
  } catch (const std::length_error &) {
    rejected_archive = true;
  }
  require(rejected_archive, "Archive exceeded the extent limit");
}

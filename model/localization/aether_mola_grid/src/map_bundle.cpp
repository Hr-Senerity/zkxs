#include "aether_mola_grid/map_bundle.hpp"

#include <array>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <linux/fs.h>
#include <memory>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <unistd.h>

#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <yaml-cpp/yaml.h>

namespace aether_mola_grid
{
namespace fs = std::filesystem;
using Json = nlohmann::json;

namespace
{
constexpr std::array bundle_files{"mola.mm", "mola.simplemap", "map.yaml", "map.pgm"};
constexpr std::array transfer_files{"manifest.json", "mola.mm", "mola.simplemap", "map.yaml", "map.pgm"};

struct StagingDirectory
{
  fs::path path;
  ~StagingDirectory()
  {
    std::error_code error;
    fs::remove_all(path, error);
  }
};

void sync_path(const fs::path & path, int flags = 0)
{
  const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW | flags);
  if (fd < 0) {
    throw std::system_error(errno, std::generic_category(), "open " + path.string());
  }
  const int status = fsync(fd);
  const int error = errno;
  close(fd);
  if (status != 0) {
    throw std::system_error(error, std::generic_category(), "fsync " + path.string());
  }
}

std::ifstream open_regular(const fs::path & path)
{
  if (fs::is_symlink(path) || !fs::is_regular_file(path) || fs::file_size(path) == 0) {
    throw std::runtime_error("Missing or empty bundle file: " + path.filename().string());
  }
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    throw std::runtime_error("Unable to open " + path.string());
  }
  return stream;
}

std::string read_metadata(const fs::path & path)
{
  auto stream = open_regular(path);
  std::array<char, 16385> bytes{};
  stream.read(bytes.data(), bytes.size());
  if (stream.gcount() == static_cast<std::streamsize>(bytes.size())) {
    throw std::runtime_error("Bundle metadata exceeds size limit: " + path.filename().string());
  }
  if (stream.bad()) {
    throw std::runtime_error("Unable to read " + path.string());
  }
  return {bytes.data(), static_cast<size_t>(stream.gcount())};
}

std::string digest(const fs::path & path, bool sync)
{
  auto stream = open_regular(path);
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> hash(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  if (!hash || EVP_DigestInit_ex(hash.get(), EVP_sha256(), nullptr) != 1) {
    throw std::runtime_error("Unable to initialize SHA-256");
  }
  std::array<char, 65536> data;
  while (stream.read(data.data(), data.size()) || stream.gcount() > 0) {
    if (EVP_DigestUpdate(hash.get(), data.data(), stream.gcount()) != 1) {
      throw std::runtime_error("Unable to update SHA-256");
    }
  }
  std::array<unsigned char, EVP_MAX_MD_SIZE> bytes;
  unsigned length = 0;
  if (!stream.eof() || stream.bad() || EVP_DigestFinal_ex(hash.get(), bytes.data(), &length) != 1) {
    throw std::runtime_error("Unable to hash " + path.string());
  }
  if (sync) {
    sync_path(path);
  }
  std::ostringstream hex;
  hex << std::hex << std::setfill('0');
  for (unsigned i = 0; i < length; ++i) {
    hex << std::setw(2) << static_cast<unsigned>(bytes[i]);
  }
  return hex.str();
}

Json checksums(const fs::path & directory, bool sync = false)
{
  Json files = Json::object();
  for (const auto * name : bundle_files) {
    files[name] = digest(directory / name, sync);
  }
  return files;
}

std::ofstream create_file(const fs::path & path)
{
  std::ofstream stream;
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream.open(path, std::ios::binary);
  return stream;
}
}

fs::path version_path(const fs::path & root, const std::string & map_id, const std::string & version)
{
  static const std::regex valid("[A-Za-z0-9][A-Za-z0-9_.-]{0,63}");
  if (!std::regex_match(map_id, valid) || !std::regex_match(version, valid)) {
    throw std::invalid_argument("map_id and version each require 1 to 64 letters, digits, _, - or .");
  }
  const auto folder = root / map_id / version;
  if (fs::is_symlink(folder.parent_path()) || fs::is_symlink(folder)) {
    throw std::invalid_argument("Map ID and version directories must not be symbolic links");
  }
  return folder;
}

fs::path create_staging(const fs::path & parent)
{
  fs::create_directories(parent);
  auto name = (parent / ".saving-XXXXXX").string();
  if (!mkdtemp(name.data())) {
    throw std::system_error(errno, std::generic_category(), "mkdtemp");
  }
  return name;
}

void write_grid(const fs::path & directory, const Geometry & geometry, const Cells & cells)
{
  auto image = create_file(directory / "map.pgm");
  image << "P5\n" << geometry.width << ' ' << geometry.height << "\n255\n";
  for (int64_t y = geometry.height - 1; y >= 0; --y) {
    for (int64_t x = 0; x < geometry.width; ++x) {
      const auto cell = cells[y * geometry.width + x];
      image.put(static_cast<char>(cell == unknown ? 205 : cell == free_cell ? 254 : 0));
    }
  }
  image.close();

  auto yaml = create_file(directory / "map.yaml");
  yaml << "image: map.pgm\nmode: trinary\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
  yaml << std::setprecision(17) << "resolution: " << geometry.resolution << "\norigin: ["
       << geometry.origin_x << ", " << geometry.origin_y << ", 0.0]\n";
  yaml.close();
}

void commit_bundle(const fs::path & staging, const fs::path & destination, const std::string & frame)
{
  const Json manifest{
    {"schema", 1}, {"map_id", destination.parent_path().filename().string()},
    {"version", destination.filename().string()}, {"frame_id", frame},
    {"sha256", checksums(staging, true)}};
  auto file = create_file(staging / "manifest.json");
  file << manifest.dump(2) << '\n';
  file.close();
  sync_path(staging / "manifest.json");
  sync_path(staging, O_DIRECTORY);
  // Commit the entire bundle atomically without overwriting any existing version.
  if (renameat2(AT_FDCWD, staging.c_str(), AT_FDCWD, destination.c_str(), RENAME_NOREPLACE) != 0) {
    if (errno == EEXIST) {
      throw std::runtime_error("This map version already exists");
    }
    throw std::system_error(errno, std::generic_category(), "commit map version");
  }
  sync_path(destination.parent_path(), O_DIRECTORY);
}

namespace
{
Json checked_manifest(const fs::path & directory, const fs::path & version,
  const std::string & frame, bool sync = false)
{
  const auto manifest = Json::parse(read_metadata(directory / "manifest.json"));
  if (!manifest.is_object() || manifest.value("schema", Json()) != 1 ||
    manifest.value("map_id", Json()) != version.parent_path().filename().string() ||
    manifest.value("version", Json()) != version.filename().string() ||
    manifest.value("frame_id", Json()) != frame)
  {
    throw std::runtime_error("Bundle manifest metadata does not match the requested map and frame");
  }
  if (checksums(directory, sync) != manifest.value("sha256", Json())) {
    throw std::runtime_error("Bundle file checksum mismatch");
  }
  return manifest;
}

std::pair<Geometry, Cells> read_grid(const fs::path & directory)
{
  const auto yaml = YAML::Load(read_metadata(directory / "map.yaml"));
  if (!yaml.IsMap() || yaml["image"].as<std::string>("") != "map.pgm" ||
    yaml["mode"].as<std::string>("") != "trinary" || yaml["negate"].as<int>(-1) != 0 ||
    yaml["occupied_thresh"].as<double>(-1) != 0.65 || yaml["free_thresh"].as<double>(-1) != 0.196)
  {
    throw std::runtime_error("Unsupported map YAML");
  }
  const auto origin = yaml["origin"];
  if (!origin.IsSequence() || origin.size() != 3 || origin[2].as<double>() != 0.0) {
    throw std::runtime_error("Invalid resolution or origin in map YAML");
  }

  auto image = open_regular(directory / "map.pgm");
  std::array<char, 32> size_line{};
  char magic[4]{}, max_value[5]{};
  image.getline(magic, sizeof(magic));
  image.getline(size_line.data(), size_line.size());
  image.getline(max_value, sizeof(max_value));
  static const std::regex dimensions("([0-9]{1,4}) ([0-9]{1,4})");
  std::cmatch match;
  if (!image || std::string_view(magic) != "P5" || std::string_view(max_value) != "255" ||
    !std::regex_match(size_line.data(), match, dimensions))
  {
    throw std::runtime_error("Unexpected PGM header");
  }
  Geometry geometry{std::stoi(match[1]), std::stoi(match[2]), yaml["resolution"].as<double>(),
    origin[0].as<double>(), origin[1].as<double>()};
  geometry.validate();
  Cells cells(geometry.size());
  for (int64_t row = geometry.height - 1; row >= 0; --row) {
    for (int64_t col = 0; col < geometry.width; ++col) {
      const int pixel = image.get();
      if (pixel != 205 && pixel != 254 && pixel != 0) {
        throw std::runtime_error("Unexpected pixel value or truncation in trinary PGM");
      }
      cells[row * geometry.width + col] = pixel == 205 ? unknown : pixel == 254 ? free_cell : occupied;
    }
  }
  if (image.peek() != std::char_traits<char>::eof() || image.bad()) {
    throw std::runtime_error("PGM data length does not match its dimensions");
  }
  return {geometry, std::move(cells)};
}

void validate_transfer(const fs::path & directory, const fs::path & version,
  const std::string & frame)
{
  try {
    checked_manifest(directory, version, frame);
    read_grid(directory);
  } catch (const std::system_error &) {
    throw BundleTransferError(BundleFailure::io);
  } catch (const std::exception &) {
    throw BundleTransferError(BundleFailure::invalid);
  }
}
}

std::pair<Geometry, Cells> read_bundle(const fs::path & directory, const std::string & frame)
{
  checked_manifest(directory, directory, frame);
  return read_grid(directory);
}

std::pair<Geometry, Cells> read_bundle(
  const fs::path & directory, const std::string & frame, std::string & map_digest)
{
  map_digest.clear();
  const auto manifest = checked_manifest(directory, directory, frame);
  auto grid = read_grid(directory);
  const auto material = Json::array({"zkxs-map-coordinate-v1", frame, manifest.at("sha256")}).dump();
  std::array<unsigned char, EVP_MAX_MD_SIZE> bytes;
  unsigned int length{};
  if (EVP_Digest(material.data(), material.size(), bytes.data(), &length, EVP_sha256(), nullptr) != 1) {
    throw std::runtime_error("Unable to hash verified map coordinate artifacts");
  }
  std::ostringstream hex;
  hex << std::hex << std::setfill('0');
  for (unsigned i = 0; i < length; ++i) {
    hex << std::setw(2) << static_cast<unsigned>(bytes[i]);
  }
  map_digest = hex.str();
  return grid;
}

BundleTransferError::BundleTransferError(BundleFailure failure)
: std::runtime_error("Map bundle transfer failed"), reason(failure) {}

std::string export_bundle(const fs::path & version, const std::string & frame)
{
  if (!fs::is_directory(version)) {
    throw BundleTransferError(BundleFailure::missing);
  }
  std::size_t total = transfer_files.size() * sizeof(uint64_t);
  std::array<std::uintmax_t, transfer_files.size()> sizes{};
  for (std::size_t i = 0; i < sizes.size(); ++i) {
    const auto file = version / transfer_files[i];
    if (fs::is_symlink(file) || !fs::is_regular_file(file)) {
      throw BundleTransferError(BundleFailure::invalid);
    }
    sizes[i] = fs::file_size(file);
    if (sizes[i] > bundle_transfer_limit - total) {
      throw BundleTransferError(BundleFailure::too_large);
    }
    total += sizes[i];
  }
  validate_transfer(version, version, frame);
  std::string body;
  body.reserve(total);
  for (std::size_t i = 0; i < sizes.size(); ++i) {
    for (int shift = 56; shift >= 0; shift -= 8) {
      body.push_back(static_cast<char>((sizes[i] >> shift) & 0xffu));
    }
    const auto begin = body.size();
    body.resize(begin + sizes[i]);
    auto file = open_regular(version / transfer_files[i]);
    if (!file.read(body.data() + begin, sizes[i]) || file.peek() != std::char_traits<char>::eof()) {
      throw BundleTransferError(BundleFailure::io);
    }
  }
  return body;
}

bool import_bundle(const fs::path & version, const std::string & frame, std::string_view body)
{
  if (body.size() > bundle_transfer_limit) {
    throw BundleTransferError(BundleFailure::too_large);
  }
  const auto original = body;
  std::array<std::string_view, transfer_files.size()> files;
  for (auto & file : files) {
    if (body.size() < sizeof(uint64_t)) {
      throw BundleTransferError(BundleFailure::invalid);
    }
    std::uint64_t size{};
    for (unsigned i = 0; i < sizeof(uint64_t); ++i) {
      size = (size << 8) | static_cast<unsigned char>(body[i]);
    }
    body.remove_prefix(sizeof(uint64_t));
    if (!size || size > body.size()) {
      throw BundleTransferError(BundleFailure::invalid);
    }
    file = body.substr(0, size);
    body.remove_prefix(size);
  }
  if (!body.empty() || files[0].size() > 16384 || files[3].size() > 16384) {
    throw BundleTransferError(BundleFailure::invalid);
  }
  const StagingDirectory staging{create_staging(version.parent_path())};
  for (std::size_t i = 0; i < files.size(); ++i) {
    const auto path = staging.path / transfer_files[i];
    auto file = create_file(path);
    file.write(files[i].data(), files[i].size());
    file.close();
    sync_path(path);
  }
  validate_transfer(staging.path, version, frame);
  sync_path(staging.path, O_DIRECTORY);
  if (renameat2(AT_FDCWD, staging.path.c_str(), AT_FDCWD, version.c_str(), RENAME_NOREPLACE) == 0) {
    sync_path(version.parent_path(), O_DIRECTORY);
    return true;
  }
  if (errno == EEXIST) {
    try {
      if (export_bundle(version, frame) == original) {
        return false;
      }
    } catch (const BundleTransferError & error) {
      if (error.reason == BundleFailure::io) {
        throw;
      }
    }
    throw BundleTransferError(BundleFailure::conflict);
  }
  throw BundleTransferError(BundleFailure::io);
}
}

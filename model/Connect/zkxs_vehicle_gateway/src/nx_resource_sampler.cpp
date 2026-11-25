#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <optional>
#include <string>
#include <thread>

namespace
{
using namespace std::chrono;
using Cpu = std::array<std::uint64_t, 8>;
using Value = std::optional<double>;
namespace fs = std::filesystem;

std::optional<Cpu> cpu_counters(const fs::path & proc)
{
  std::ifstream in(proc / "stat");
  std::string name;
  Cpu ticks{};
  if (!(in >> name) || name != "cpu") {
    return {};
  }
  for (auto & tick : ticks) {
    if (!(in >> tick)) {
      return {};
    }
  }
  return ticks;
}

Value cpu_pct(const std::optional<Cpu> & before, const std::optional<Cpu> & after)
{
  if (!before || !after) {
    return {};
  }
  Cpu elapsed{};
  for (std::size_t i = 0; i < elapsed.size(); ++i) {
    if ((*after)[i] < (*before)[i]) {
      return {};
    }
    elapsed[i] = (*after)[i] - (*before)[i];
  }
  const auto total = std::accumulate(elapsed.begin(), elapsed.end(), std::uint64_t{0});
  if (total == 0) {
    return {};
  }
  return 100.0 * (total - elapsed[3] - elapsed[4]) / total;
}

Value memory_pct(const fs::path & proc)
{
  std::ifstream in(proc / "meminfo");
  std::string name;
  std::uint64_t total = 0, available = 0;
  bool received = false;
  while (in >> name) {
    if (name == "MemTotal:") {
      in >> total;
    } else if (name == "MemAvailable:") {
      received = static_cast<bool>(in >> available);
    }
    in.ignore(4096, '\n');
  }
  if (!received || total == 0 || available > total) {
    return {};
  }
  return 100.0 * (total - available) / total;
}

Value gpu_pct(const fs::path & platform)
{
  for (const auto * device : {"17000000.gpu", "17000000.ga10b",
      "bus@0/17000000.gpu", "bus@0/17000000.ga10b"}) {
    std::ifstream input(platform / device / "load");
    int load;
    if (input >> load && load >= 0 && load <= 1000 && (input >> std::ws).eof()) {
      return load / 10.0;
    }
  }
  return {};
}

std::array<Value, 2> temperatures(const fs::path & thermal)
{
  std::array<Value, 2> values;
  std::error_code error;
  for (fs::directory_iterator it(thermal, error), end; !error && it != end; it.increment(error)) {
    const auto & path = it->path();
    if (!path.filename().string().starts_with("thermal_zone")) {
      continue;
    }
    std::string type;
    std::ifstream(path / "type") >> type;
    std::transform(type.begin(), type.end(), type.begin(), [](unsigned char c) {
      return c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c;
    });
    if (type == "cpu" || type == "cpu-thermal" || type == "gpu" || type == "gpu-thermal") {
      int milli_celsius;
      if (std::ifstream(path / "temp") >> milli_celsius &&
        milli_celsius >= -50000 && milli_celsius <= 200000)
      {
        values[type.starts_with("cpu") ? 0 : 1] = milli_celsius / 1000.0;
      }
    }
  }
  return values;
}

void write_value(std::ostream & out, const char * name, Value value)
{
  out << ",\"" << name << "\":";
  if (value) {
    out << *value;
  } else {
    out << "null";
  }
}
}

int main(int argc, char ** argv)
{
  if (argc != 3 || std::string(argv[1]).find_first_not_of(
      "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-") != std::string::npos)
  {
    return 2;
  }
  const fs::path output(argv[2]);
  const auto tmp = output.string() + ".tmp";
  auto next = steady_clock::now();
  std::optional<Cpu> previous;
  while (true) {
    const auto current = cpu_counters("/proc");
    const auto memory = memory_pct("/proc");
    const auto gpu = gpu_pct("/sys/devices/platform");
    const auto thermal = temperatures("/sys/class/thermal");
    const auto stamp = system_clock::to_time_t(system_clock::now());
    std::tm utc{};
    char utc_text[24]{};
    if (!gmtime_r(&stamp, &utc) ||
      !std::strftime(utc_text, sizeof(utc_text), "%Y-%m-%dT%H:%M:%SZ", &utc))
    {
      return 1;
    }
    std::ofstream out(tmp, std::ios::trunc);
    out << "{\"vehicle_id\":\"" << argv[1] << "\",\"sampled_at\":\"" << utc_text
        << "\"";
    write_value(out, "cpu_pct", cpu_pct(previous, current));
    write_value(out, "gpu_pct", gpu);
    write_value(out, "memory_pct", memory);
    write_value(out, "cpu_temp_c", thermal[0]);
    write_value(out, "gpu_temp_c", thermal[1]);
    out << "}\n";
    out.close();
    if (!out || std::rename(tmp.c_str(), output.c_str()) != 0) {
      std::cerr << "Cannot publish NX resource snapshot\n";
      return 1;
    }
    previous = current;
    next = std::max(next + seconds(1), steady_clock::now());
    std::this_thread::sleep_until(next);
  }
}

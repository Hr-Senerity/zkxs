#pragma once

#include <cstdint>
#include <filesystem>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <sqlite3.h>

namespace aether_vehicle_gateway
{
class Store
{
public:
  explicit Store(const std::filesystem::path & directory);
  ~Store();
  Store(const Store &) = delete;
  Store & operator=(const Store &) = delete;

  using Values = std::initializer_list<std::string_view>;
  using Row = std::vector<std::string>;

  void execute(const char * sql, Values parameters = {});
  std::optional<Row> one(const char * sql, Values parameters = {});
  int changes() const;

private:
  struct Lock;
  using Statement = std::unique_ptr<sqlite3_stmt, decltype(&sqlite3_finalize)>;
  Statement prepare(const char * sql, Values parameters);

  std::unique_ptr<Lock> lock_;
  std::unique_ptr<sqlite3, decltype(&sqlite3_close)> db_{nullptr, sqlite3_close};
};

class Transaction
{
public:
  explicit Transaction(Store & store);
  ~Transaction();
  void commit();

private:
  Store & store_;
  bool done_{false};
};

std::string random_hex(std::size_t bytes);
std::string uuid();
std::string sha256(std::string_view bytes);
std::string tls_fingerprint(const std::filesystem::path & certificate);
void check_private_file(const std::filesystem::path & path);
}

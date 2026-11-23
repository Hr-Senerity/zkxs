#include "zkxs_vehicle_gateway/store.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <memory>
#include <stdexcept>

#include <openssl/pem.h>
#include <openssl/rand.h>
#include <openssl/sha.h>

namespace zkxs_vehicle_gateway
{
namespace
{
std::string hex(const unsigned char * bytes, std::size_t size)
{
  static constexpr char digits[] = "0123456789abcdef";
  std::string result;
  result.reserve(size * 2);
  for (std::size_t index = 0; index < size; ++index) {
    result += digits[bytes[index] >> 4];
    result += digits[bytes[index] & 15];
  }
  return result;
}
}

struct Store::Lock
{
  explicit Lock(const std::filesystem::path & directory)
  {
    struct stat info {};
    if (lstat(directory.c_str(), &info) != 0 || !S_ISDIR(info.st_mode) ||
      info.st_uid != geteuid() || (info.st_mode & 0077) != 0)
    {
      throw std::runtime_error("Gateway identity requires an owner-only directory");
    }
    const auto path = directory / "gateway.lock";
    fd = open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0 || flock(fd, LOCK_EX | LOCK_NB) != 0) {
      if (fd >= 0) {
        close(fd);
      }
      throw std::runtime_error("Gateway identity already in use or inaccessible");
    }
  }

  ~Lock() {close(fd);}
  int fd;
};

Store::Store(const std::filesystem::path & directory)
: lock_(std::make_unique<Lock>(directory))
{
  const auto path = directory / "gateway.sqlite3";
  sqlite3 * connection = nullptr;
  const auto rc = sqlite3_open_v2(path.c_str(), &connection,
    SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_NOFOLLOW, nullptr);
  db_.reset(connection);
  if (rc != SQLITE_OK) {
    throw std::runtime_error("Cannot open gateway database");
  }
  sqlite3_busy_timeout(db_.get(), 400);
  execute("PRAGMA journal_mode=DELETE");
  execute("PRAGMA synchronous=FULL");
  execute("PRAGMA foreign_keys=ON");
  execute("CREATE TABLE IF NOT EXISTS config (key TEXT PRIMARY KEY, value TEXT NOT NULL)");
  execute("CREATE TABLE IF NOT EXISTS tickets (digest TEXT PRIMARY KEY, terminal TEXT NOT NULL, "
    "role TEXT NOT NULL, expires INTEGER NOT NULL)");
  execute("CREATE TABLE IF NOT EXISTS pairings (principal TEXT PRIMARY KEY, terminal TEXT NOT NULL UNIQUE, "
    "role TEXT NOT NULL)");
  // Existing pairings and outstanding tickets never acquire this new permission implicitly.
  if (!one("SELECT 1 FROM pragma_table_info('tickets') WHERE name='estop_reset'")) {
    execute("ALTER TABLE tickets ADD COLUMN estop_reset INTEGER NOT NULL DEFAULT 0");
  }
  if (!one("SELECT 1 FROM pragma_table_info('pairings') WHERE name='estop_reset'")) {
    execute("ALTER TABLE pairings ADD COLUMN estop_reset INTEGER NOT NULL DEFAULT 0");
  }
  if (!one("SELECT 1 FROM pragma_table_info('pairings') WHERE name='code_pair'")) {
    execute("ALTER TABLE pairings ADD COLUMN code_pair INTEGER NOT NULL DEFAULT 0");
  }
  execute("CREATE TABLE IF NOT EXISTS sessions (principal TEXT PRIMARY KEY REFERENCES pairings ON DELETE CASCADE, "
    "access TEXT UNIQUE NOT NULL, refresh TEXT UNIQUE NOT NULL, access_until INTEGER NOT NULL, "
    "refresh_until INTEGER NOT NULL)");
  execute("CREATE TABLE IF NOT EXISTS requests (principal TEXT NOT NULL, id TEXT NOT NULL, "
    "digest TEXT NOT NULL, intent TEXT NOT NULL, status INTEGER NOT NULL, response TEXT NOT NULL, "
    "created INTEGER NOT NULL, PRIMARY KEY(principal,id))");
  execute("CREATE TABLE IF NOT EXISTS jobs (id TEXT PRIMARY KEY, body TEXT NOT NULL, "
    "created INTEGER NOT NULL)");
}

Store::~Store() = default;

Store::Statement Store::prepare(const char * sql, Values parameters)
{
  sqlite3_stmt * raw = nullptr;
  auto rc = sqlite3_prepare_v2(db_.get(), sql, -1, &raw, nullptr);
  Statement statement(raw, sqlite3_finalize);
  if (rc != SQLITE_OK || sqlite3_bind_parameter_count(raw) != static_cast<int>(parameters.size())) {
    throw std::runtime_error("Cannot prepare gateway database operation");
  }
  int index = 1;
  for (const auto value : parameters) {
    rc = sqlite3_bind_text(raw, index++, value.empty() ? "" : value.data(),
      static_cast<int>(value.size()), SQLITE_TRANSIENT);
    if (rc != SQLITE_OK) {
      throw std::runtime_error("Cannot bind gateway database operation");
    }
  }
  return statement;
}

std::optional<Store::Row> Store::one(const char * sql, Values parameters)
{
  auto statement = prepare(sql, parameters);
  const auto rc = sqlite3_step(statement.get());
  if (rc == SQLITE_DONE) {
    return std::nullopt;
  }
  if (rc != SQLITE_ROW) {
    throw std::runtime_error("Cannot read gateway database");
  }
  Row row;
  const auto count = sqlite3_column_count(statement.get());
  for (int index = 0; index < count; ++index) {
    const auto * value = sqlite3_column_text(statement.get(), index);
    row.emplace_back(value ? reinterpret_cast<const char *>(value) : "");
  }
  return row;
}

void Store::execute(const char * sql, Values parameters)
{
  auto statement = prepare(sql, parameters);
  int rc = sqlite3_step(statement.get());
  while (rc == SQLITE_ROW) {
    rc = sqlite3_step(statement.get());
  }
  if (rc != SQLITE_DONE) {
    throw std::runtime_error("Cannot update gateway database");
  }
}

int Store::changes() const {return sqlite3_changes(db_.get());}

Transaction::Transaction(Store & store) : store_(store) {store_.execute("BEGIN IMMEDIATE");}
Transaction::~Transaction()
{
  if (!done_) {
    try {
      store_.execute("ROLLBACK");
    } catch (...) {
    }
  }
}

void Transaction::commit()
{
  store_.execute("COMMIT");
  done_ = true;
}

std::string random_hex(std::size_t count)
{
  std::vector<unsigned char> bytes(count);
  if (RAND_bytes(bytes.data(), static_cast<int>(count)) != 1) {
    throw std::runtime_error("Cannot generate a secure random value");
  }
  return hex(bytes.data(), bytes.size());
}

std::string uuid()
{
  std::array<unsigned char, 16> bytes{};
  if (RAND_bytes(bytes.data(), static_cast<int>(bytes.size())) != 1) {
    throw std::runtime_error("Cannot generate a secure UUID");
  }
  bytes[6] = (bytes[6] & 15) | 0x40;
  bytes[8] = (bytes[8] & 63) | 0x80;
  const auto value = hex(bytes.data(), bytes.size());
  return value.substr(0, 8) + "-" + value.substr(8, 4) + "-" + value.substr(12, 4) +
         "-" + value.substr(16, 4) + "-" + value.substr(20);
}

std::string sha256(std::string_view bytes)
{
  std::array<unsigned char, SHA256_DIGEST_LENGTH> digest{};
  SHA256(reinterpret_cast<const unsigned char *>(bytes.data()), bytes.size(), digest.data());
  return hex(digest.data(), digest.size());
}

std::string tls_fingerprint(const std::filesystem::path & certificate)
{
  using Bio = std::unique_ptr<BIO, decltype(&BIO_free)>;
  using Cert = std::unique_ptr<X509, decltype(&X509_free)>;
  Bio file(BIO_new_file(certificate.c_str(), "r"), BIO_free);
  Cert leaf(file ? PEM_read_bio_X509(file.get(), nullptr, nullptr, nullptr) : nullptr, X509_free);
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned int size = 0;
  if (!leaf || X509_digest(leaf.get(), EVP_sha256(), digest.data(), &size) != 1) {
    throw std::runtime_error("Cannot read gateway TLS certificate");
  }
  return hex(digest.data(), size);
}

void check_private_file(const std::filesystem::path & path)
{
  struct stat info {};
  if (lstat(path.c_str(), &info) != 0 || !S_ISREG(info.st_mode) ||
    info.st_uid != geteuid() || (info.st_mode & 0077) != 0)
  {
    throw std::runtime_error("Gateway TLS private key must be owner-only");
  }
}
}

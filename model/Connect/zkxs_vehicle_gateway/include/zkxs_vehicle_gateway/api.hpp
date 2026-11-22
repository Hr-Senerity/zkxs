#pragma once

#include <chrono>
#include <deque>
#include <mutex>
#include <string>

#include <nlohmann/json.hpp>

#include "zkxs_vehicle_gateway/ros_adapter.hpp"
#include "zkxs_vehicle_gateway/store.hpp"

namespace zkxs_vehicle_gateway
{
using Json = nlohmann::json;

struct Reply
{
  unsigned status;
  Json body;
};

class Api
{
public:
  Api(RosAdapter & ros, const std::filesystem::path & directory,
    std::string vehicle, std::string name, std::string fingerprint);

  Reply http(std::string_view method, const std::string & path,
    std::string_view authorization, std::string_view body);

  struct Stream
  {
    std::string token_hash;
    std::string epoch;
    std::uint64_t revision{};
    std::optional<std::uint64_t> pose_seq, speed_seq;
  };

  Json open(Stream & stream, const Json & object);
  std::vector<Json> events(Stream & stream);
  bool valid(const Stream & stream);
  std::string server_time() const;
  void tick();

  const std::string vehicle_id;

private:
  using Clock = std::chrono::steady_clock;

  struct Actor
  {
    std::string principal, terminal, role;
    bool estop_reset;
  };
  struct Lease
  {
    Actor holder;
    std::string id;
    Clock::time_point expires;
  };
  struct Change
  {
    Clock::time_point at;
    Json event;
  };

  Reply dispatch(std::string_view method, const std::string & path,
    std::string_view authorization, const Json & body);
  Reply error(const std::string & code, const std::string & id = {}, Json details = Json::object());
  Reply pair(const Json & body);
  Reply refresh(const Json & body);
  Reply install_session(const Actor & actor);
  std::optional<Actor> authenticate(const std::string & token_hash);
  Reply write(const std::string & path, const Json & body, const std::string & token);
  Reply lease_write(const std::string & path, const Json & body, const Actor & actor,
    const std::string & id, const std::string & digest, std::uint64_t expected);
  Reply task_write(std::unique_lock<std::mutex> & lock, const std::string & path,
    const Json & body, const Actor & actor, const std::string & id,
    const std::string & digest, std::uint64_t expected, const std::optional<Store::Row> & prior);
  Reply get_task(const std::string & id);
  Reply reset_write(std::unique_lock<std::mutex> & lock, const Json & body, const Actor & actor,
    const std::string & id, const std::string & digest, std::uint64_t expected,
    const std::optional<Store::Row> & prior);

  void read_binding(const RosAdapter::State & state);
  void expire();
  bool held(const Actor & actor, const Json & body) const;
  void set_counter(const char * key, std::uint64_t value);
  std::uint64_t counter(const char * key);
  void publish_lease();
  void reconcile();
  Json update_safety(const RosAdapter::State & sample);
  void delta(Json replace, Json task = nullptr);
  Json control() const;
  Json snapshot() const;
  Json current_binding() const;
  Json resync() const;
  bool cursor_ok(const Stream & stream);

  RosAdapter & ros_;
  Store store_;
  const std::string name_, fingerprint_;
  std::mutex mutex_, writes_;
  std::optional<Lease> lease_;
  std::optional<RosAdapter::Binding> binding_;
  std::uint64_t control_revision_{}, lease_epoch_{}, safety_revision_{};
  std::uint64_t safety_generation_{};
  std::uint64_t revision_{}, pose_seq_{}, speed_seq_{};
  std::string epoch_;
  std::deque<Change> history_;
  Json state_ = Json::object();
  Json latest_task_;
  Json pose_, speed_;
  Clock::time_point next_lease_{}, next_samples_{};
  bool fault_{false};
  bool binding_changed_{false};
};
}

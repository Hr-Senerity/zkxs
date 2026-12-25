#pragma once

#include "aether_vehicle_gateway/pairing.hpp"

#include <chrono>
#include <deque>
#include <mutex>
#include <set>
#include <string>
#include <array>
#include <unordered_map>

#include <nlohmann/json.hpp>

#include "aether_vehicle_gateway/ros_adapter.hpp"
#include "aether_vehicle_gateway/store.hpp"
#include "aether_vehicle_gateway/maps.hpp"
#include "aether_vehicle_gateway/media.hpp"
#include "aether_vehicle_gateway/parameters.hpp"

namespace aether_vehicle_gateway
{
using Json = nlohmann::json;

struct Reply
{
  unsigned status;
  Json body;
  std::string etag{};
  std::optional<std::string> binary{};
};

class Api
{
public:
  Api(RosAdapter & ros, const std::filesystem::path & directory,
    std::string vehicle, std::string name, std::string fingerprint);

  Reply http(std::string_view method, const std::string & path,
    std::string_view authorization, std::string_view body, std::string_view etag = {});
  static bool bundle_route(std::string_view target);
  std::optional<Reply> bundle_access(std::string_view authorization, bool write);
  Reply bundle_http_error(const std::string & code);
  std::optional<Reply> fleet_publish_access(std::string_view authorization);
  static constexpr std::size_t fleet_view_limit = 8 * 1024 * 1024;

  struct Stream
  {
    struct Subscription
    {
      std::string id;
      std::uint64_t last{}, sequence{};
      std::size_t profile{};
      std::uint64_t encoder{}, au_seq{};
      bool recognition{}, waiting_idr{true};
      std::chrono::steady_clock::time_point seen;
      std::deque<Json> sent;
    };
    std::string token_hash;
    std::string epoch;
    std::uint64_t revision{};
    std::uint64_t unpair_generation{};
    std::optional<std::uint64_t> pose_seq, speed_seq;
    std::string media_principal;
    std::string map_principal;
    std::array<Subscription,3> media_subscriptions;
    std::size_t next_media{};
  };

  Json open(Stream & stream, const Json & object);
  Json open_media(Stream & stream, const Json & object, bool map = false);
  struct MapFrame { std::string revision, payload; };
  MapFrame prepare_map(const std::string & after_revision);
  std::uint64_t map_generation() const {return maps_.preview_generation();}
  bool allow_map(const Stream & stream, std::size_t bytes);
  void close_map(Stream & stream);
  Json media_command(Stream & stream, const Json & object);
  std::string media_frame(Stream & stream, bool & text);
  void close_media(Stream & stream);
  std::vector<Json> events(Stream & stream);
  std::optional<Json> heartbeat(const Stream & stream);
  void tick();

  const std::string vehicle_id;

private:
  using Clock = std::chrono::steady_clock;

  struct Actor
  {
    std::string principal, terminal, role;
    bool code_pair{false};
  };
  struct LeaseReceipt
  {
    std::string request_id, digest;
    Reply reply;
  };
  struct Lease
  {
    Actor holder;
    std::string id;
    Clock::time_point expires;
    std::uint64_t renew_seq{};
    std::optional<LeaseReceipt> renewal;
  };
  struct Change
  {
    Clock::time_point at;
    Json event;
  };

  Reply dispatch(std::string_view method, const std::string & path,
    std::string_view authorization, const Json & body, std::string_view etag);
  Reply error(const std::string & code, const std::string & id = {}, Json details = Json::object());
  Reply pair_code(const Json & body, bool finish);
  Reply refresh(const Json & body);
  Reply self_unpair(const Json & body, const std::string & token);
  bool stream_valid_after_unpair(Stream & stream);
  Reply install_session(const Actor & actor);
  Json session_permissions(const Actor & actor) const;
  Json nx_resources() const;
  std::optional<Actor> authenticate(const std::string & token_hash);
  Reply write(const std::string & path, const Json & body, const std::string & token);
  Reply parameter_read(const std::string & path, const Actor & actor);
  Reply parameter_write(const Json & body, const Actor & actor, const std::string & id);
  Reply lease_write(const std::string & path, const Json & body, const Actor & actor,
    const std::string & id, const std::string & digest, std::uint64_t expected);
  Reply renew_lease(const std::string & path, const Json & body, const Actor & actor,
    const std::string & id, const std::string & digest, std::uint64_t expected);
  bool business_quota_full();
  Reply task_write(std::unique_lock<std::mutex> & lock, const std::string & path,
    const Json & body, const Actor & actor, const std::string & id,
    const std::string & digest, std::uint64_t expected, const std::optional<Store::Row> & prior);
  Reply get_task(const std::string & id);
  Reply program_write(std::unique_lock<std::mutex> & lock, const Json & body, const Actor & actor,
    const std::string & id, const std::string & digest, std::uint64_t expected,
    const std::optional<Store::Row> & prior);
  Reply teleop_write(std::unique_lock<std::mutex> & lock, const std::string & path,
    const Json & body, const Actor & actor, const std::string & id, std::uint64_t expected,
    const std::string & digest = {}, const std::optional<Store::Row> & prior = {});
  Reply vision_write(std::unique_lock<std::mutex> & lock, const Json & body,
    const Actor & actor, const std::string & id, std::uint64_t expected,
    const std::string & digest, const std::optional<Store::Row> & prior);
  Reply map_write(std::unique_lock<std::mutex> & lock, const std::string & path,
    const Json & body, const Actor & actor, const std::string & id, const std::string & digest,
    std::uint64_t expected, const std::optional<Store::Row> & prior);
  Reply map_preview(const Actor & actor, std::string_view etag);
  bool fleet_reader(const std::string & terminal) const;
  bool fleet_writer(const Actor & actor) const;
  Reply fleet_publish(std::string_view authorization, Json snapshot, const std::string & grid_vehicle);
  Reply fleet_read(std::string_view etag, bool refs);
  Reply fleet_grid_read(const std::string & path, std::string_view etag, bool reference_only = false);
  Json fleet_store_grid(const std::string & id, const Json & grid);
  const Json * fleet_grid(const Json & reference) const;
  bool fleet_context_matches(const Actor & actor, const Json & context, const Json & binding,
    bool allow_private_follow = false) const;
  Reply fleet_follow_write(std::unique_lock<std::mutex> & lock, const std::string & path,
    const Json & body, const Actor & actor, const std::string & id, const std::string & digest,
    const std::optional<Store::Row> & prior);
  Reply transfer_bundle(std::string_view method, std::string_view target,
    std::string_view authorization, std::string_view body);
  void sync_job();
  bool consume_media(const std::string & principal, std::size_t bytes, bool video = false);
  Reply reset_write(std::unique_lock<std::mutex> & lock, const Json & body, const Actor & actor,
    const std::string & id, const std::string & digest, std::uint64_t expected,
    const std::optional<Store::Row> & prior, bool soft);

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
  Pairing pairing_;
  VehicleMaps maps_;
  VehicleMedia media_;
  const std::string name_, fingerprint_;
  const std::string nx_snapshot_path_;
  const std::string fleet_session_, fleet_publisher_;
  const std::vector<std::string> fleet_readers_;
  Json fleet_view_;
  std::unordered_map<std::string, std::deque<Json>> fleet_grids_;
  std::string fleet_digest_, fleet_control_terminal_;
  std::uint64_t fleet_leader_{}, fleet_revision_{};
  Clock::time_point fleet_seen_{};
  std::mutex mutex_, writes_;
  struct Joystick
  {
    std::string id, chassis_type;
    std::uint64_t driver, lease_epoch;
    uint8_t mode, modes;
  };
  std::optional<Joystick> joystick_;
  std::optional<Lease> lease_;
  std::optional<RosAdapter::Binding> binding_;
  std::uint64_t control_revision_{}, lease_epoch_{}, safety_revision_{};
  std::uint64_t safety_generation_{};
  struct SoftWindow {
    Clock::time_point until;
    std::uint64_t lease_epoch, control_revision, execution_epoch;
    std::string task_id;
  };
  std::optional<SoftWindow> soft_window_;
  std::uint64_t revision_{}, pose_seq_{}, speed_seq_{};
  std::uint64_t unpair_generation_{};
  std::string epoch_;
  std::deque<Change> history_;
  Json state_ = Json::object();
  Json latest_task_;
  Json pose_, speed_;
  Clock::time_point next_lease_{}, next_samples_{};
  bool fault_{false};
  bool binding_changed_{false};
  struct Budget
  {
    Clock::time_point since{}, map_request{}, archive_request{};
    double bytes{};
  };
  std::mutex archive_encoder_;
  Budget vehicle_budget_;
  std::unordered_map<std::string,Budget> budgets_;
  std::unordered_map<std::string,bool> media_peers_;
  std::unordered_map<std::string,bool> map_peers_;
  Json last_job_;
  std::set<std::pair<std::string, std::string>> parameter_operations_;
  std::unique_ptr<VehicleParameters> parameters_;
};
}

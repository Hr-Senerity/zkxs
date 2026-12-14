#include "zkxs_vehicle_gateway/server.hpp"

#include <atomic>
#include <chrono>
#include <deque>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <thread>
#include <utility>

#include <boost/asio.hpp>
#include <boost/asio/ssl.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/ssl.hpp>
#include <boost/beast/websocket.hpp>
#include <boost/beast/websocket/ssl.hpp>
#include <openssl/ssl.h>
#include <sys/socket.h>
#include <zkxs_mola_grid/map_bundle.hpp>

#include "zkxs_vehicle_gateway/api.hpp"
#include "zkxs_vehicle_gateway/network_addresses.hpp"

namespace zkxs_vehicle_gateway
{
namespace
{
using namespace std::chrono_literals;
namespace net = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace ws = beast::websocket;
namespace ssl = net::ssl;
using tcp = net::ip::tcp;
using Local = net::local::stream_protocol;
using Tls = beast::ssl_stream<beast::tcp_stream>;
using Timer = net::steady_timer;
using Error = boost::system::error_code;
using Response = http::response<http::string_body>;
using Request = http::request<http::string_body>;

struct Admission
{
  explicit Admission(std::atomic_uint & counter) : counter(counter) {++counter;}
  ~Admission() {--counter;}
  std::atomic_uint & counter;
};

struct Wss : std::enable_shared_from_this<Wss>
{
  Wss(Tls stream, std::unique_ptr<Admission> slot, Api & api, net::thread_pool & workers,
    bool media, bool map)
  : socket(std::move(stream)), timer(socket.get_executor()), slot(std::move(slot)), api(api),
    workers(workers), media(media), map(map) {}

  ~Wss()
  {
    if (media) {api.close_media(cursor);}
    if (map) {api.close_map(cursor);}
  }

  void start(Request message)
  {
    beast::get_lowest_layer(socket).expires_never();
    auto limits = ws::stream_base::timeout::suggested(beast::role_type::server);
    limits.handshake_timeout = 3s;
    limits.idle_timeout = ws::stream_base::none();
    limits.keep_alive_pings = false;
    socket.set_option(limits);
    socket.read_message_max(8192);
    socket.text(true);
    request = std::move(message);
    socket.async_accept(request, [self = shared_from_this()](Error error) {
        if (error) {
          self->abort();
          return;
        }
        self->request = {};
        const auto now = std::chrono::steady_clock::now();
        self->pong_at = now;
        self->next_heartbeat = now + 1s;
        self->read();
        self->schedule();
      });
  }

  void read()
  {
    socket.async_read(input, [self = shared_from_this()](Error error, std::size_t) {
        if (error || !self->socket.got_text()) {
          self->abort();
          return;
        }
        auto data = Json::parse(beast::buffers_to_string(self->input.data()), nullptr, false);
        self->input.consume(self->input.size());
        if (!self->authenticated) {
          auto reply = self->media || self->map ? self->api.open_media(self->cursor, data, self->map) :
            self->api.open(self->cursor, data);
          self->authenticated = reply.value("type", "") == "ready";
          self->finish = !self->authenticated;
          self->enqueue(std::move(reply));
          self->pong_at = std::chrono::steady_clock::now();
        } else if (data.is_object() && data.contains("type") && data.at("type") == "pong") {
          self->pong_at = std::chrono::steady_clock::now();
        } else if (self->media) {
          self->enqueue(self->api.media_command(self->cursor, data));
        } else {
          self->abort();
          return;
        }
        if (!self->finish) {
          self->read();
        }
      });
  }

  void schedule()
  {
    timer.expires_after(media && (!cursor.media_subscriptions[0].id.empty() ||
      !cursor.media_subscriptions[2].id.empty()) ? 8ms : (media && !cursor.media_subscriptions[1].id.empty() ? 20ms : 80ms));
    timer.async_wait([self = shared_from_this()](Error error) {
        if (!error) {
          self->tick();
        }
      });
  }

  void tick()
  {
    const auto now = std::chrono::steady_clock::now();
    if (now - pong_at >= 3s || (writing && now - write_at >= 3s)) {
      abort();
      return;
    }
    if (authenticated && !finish) {
      if (now >= next_heartbeat) {
        if (!api.valid(cursor)) {
          abort();
          return;
        }
        static constexpr auto period = 1s;
        next_heartbeat = now + period;
        // The application clock snapshot is the authoritative RFC3339 source.
        Json heartbeat{{"type", "heartbeat"}, {"vehicle_id", api.vehicle_id},
          {"server_at", api.server_time()}};
        if (!media && !map) {
          heartbeat["nx_resources"] = api.nx_resources();
        }
        enqueue(std::move(heartbeat));
      }
      if (media && queue.empty()) {
        bool text = false;
        auto frame = api.media_frame(cursor, text);
        if (!frame.empty()) {
          queue.emplace_back(std::move(frame), text);
          write();
        }
      } else if (map && queue.empty()) {
        poll_map(now);
      } else if (!media && !map && queue.size() <= 32) {
        for (auto & event : api.events(cursor)) {
          if (event.at("type") == "resync_required") {
            finish = true;
          }
          enqueue(std::move(event));
        }
      }
    }
    if (!closed) {
      schedule();
    }
  }

  void invalidate_map()
  {
    if (map_invalid) {return;}
    map_invalid = true;
    map_revision.clear();
    enqueue({{"type","invalidate"},{"vehicle_id",api.vehicle_id}});
  }

  void poll_map(std::chrono::steady_clock::time_point now)
  {
    const auto generation = api.map_generation();
    if (generation != map_generation) {
      if (map_generation) {invalidate_map();}
      map_generation = generation;
    }
    if (!generation) {invalidate_map(); return;}
    if (!queue.empty() || map_pending || now < next_map) {return;}
    map_pending = true;
    auto executor = socket.get_executor();
    net::post(workers, [self = shared_from_this(), executor, generation, after = map_revision] {
        Api::MapFrame frame;
        try {frame = self->api.prepare_map(after);} catch (const std::exception &) {}
        net::post(executor, [self, generation, frame = std::move(frame)]() mutable {
            self->map_pending = false;
            if (self->closed || !self->queue.empty() ||
              self->api.map_generation() != generation) {return;}
            if (frame.revision.empty()) {self->invalidate_map(); return;}
            // An unchanged snapshot must not consume the next 2 Hz send slot.
            if (frame.payload.empty()) {return;}
            self->next_map = std::chrono::steady_clock::now() + 500ms;
            if (!self->api.allow_map(self->cursor, frame.payload.size())) {return;}
            self->map_generation = generation;
            self->map_revision = std::move(frame.revision);
            self->map_invalid = false;
            self->queue.emplace_back(std::move(frame.payload), true);
            self->write();
          });
      });
  }

  void enqueue(Json event)
  {
    if (closed) {
      return;
    }
    if (queue.size() >= 70) {
      abort();
      return;
    }
    queue.emplace_back(event.dump(), true);
    if (!writing) {
      write();
    }
  }

  void write()
  {
    writing = true;
    write_at = std::chrono::steady_clock::now();
    socket.text(queue.front().second);
    socket.async_write(net::buffer(queue.front().first),
      [self = shared_from_this()](Error error, std::size_t) {
        if (error) {
          self->abort();
          return;
        }
        self->queue.pop_front();
        self->writing = false;
        if (!self->queue.empty()) {
          self->write();
        } else if (self->finish) {
          self->socket.async_close(ws::close_code::policy_error,
            [self](Error) {self->abort();});
        }
      });
  }

  void abort()
  {
    if (!std::exchange(closed, true)) {
      if (media) {
        api.close_media(cursor);
      }
      if (map) {api.close_map(cursor);}
      timer.cancel();
      Error ignored;
      beast::get_lowest_layer(socket).socket().close(ignored);
    }
  }

  ws::stream<Tls> socket;
  Timer timer;
  std::unique_ptr<Admission> slot;
  Api & api;
  Request request;
  Api::Stream cursor;
  beast::flat_buffer input;
  std::deque<std::pair<std::string,bool>> queue;
  std::chrono::steady_clock::time_point pong_at, next_heartbeat, write_at;
  bool writing{}, authenticated{}, finish{}, closed{};
  net::thread_pool & workers;
  const bool media, map;
  bool map_pending{}, map_invalid{};
  std::uint64_t map_generation{};
  std::string map_revision;
  std::chrono::steady_clock::time_point next_map{};
};

struct Https : std::enable_shared_from_this<Https>
{
  Https(tcp::socket socket, ssl::context & tls, net::thread_pool & workers,
    std::unique_ptr<Admission> slot, std::atomic_uint & transfers, Api & api)
  : stream(std::move(socket), tls), workers(workers), slot(std::move(slot)), transfers(transfers),
    api(api) {}

  void start()
  {
    beast::get_lowest_layer(stream).expires_after(4s);
    stream.async_handshake(ssl::stream_base::server, [self = shared_from_this()](Error error) {
        if (!error) {
          self->read();
        }
      });
  }

  void read()
  {
    beast::get_lowest_layer(stream).expires_after(8s);
    parser.emplace();
    parser->body_limit(zkxs_mola_grid::bundle_transfer_limit);
    parser->header_limit(8192);
    http::async_read_header(stream, input, *parser,
      [self = shared_from_this()](Error error, std::size_t) {
        if (!error) {
          self->read_body();
        } else if (error == http::error::body_limit) {
          self->respond(self->api.bundle_http_error("MAP_BUNDLE_TOO_LARGE"), false, 11);
        }
      });
  }

  void read_body()
  {
    const auto & message = parser->get();
    const auto method = message.method();
    const auto target = message.target();
    const bool transfer = (method == http::verb::get || method == http::verb::put) &&
      Api::bundle_route(std::string_view(target.data(), target.size()));
    const auto size = parser->content_length();
    if (transfer) {
      const auto auth = message[http::field::authorization];
      try {
        if (auto denied = api.bundle_access({auth.data(), auth.size()}, method == http::verb::put)) {
          respond(std::move(*denied), false, message.version());
          return;
        }
      } catch (const std::exception &) {
        respond(api.bundle_http_error("UPSTREAM_FAILED"), false, message.version());
        return;
      }
      if (message.chunked() ||
        (method == http::verb::put && (!size || message[http::field::content_type] != "application/octet-stream")) ||
        (method == http::verb::get && size && *size != 0))
      {
        respond(api.bundle_http_error("MAP_BUNDLE_INVALID"), false, message.version());
        return;
      }
      if (transfers.load() >= 2) {
        respond(api.bundle_http_error("QUOTA_EXCEEDED"), false, message.version());
        return;
      }
      transfer_slot = std::make_unique<Admission>(transfers);
      beast::get_lowest_layer(stream).expires_after(60s);
    } else {
      const bool fleet = method == http::verb::put && (target == "/api/v1/fleet/view" ||
        std::string_view(target.data(),target.size()).starts_with("/api/v1/fleet/grids/"));
      if (fleet) {
        const auto auth = message[http::field::authorization];
        if (auto denied = api.fleet_publish_access({auth.data(), auth.size()})) {
          respond(*denied, false, message.version());
          return;
        }
      }
      const auto limit = fleet ? Api::fleet_view_limit :
        (method == http::verb::post && target == "/api/v1/tasks" ? 65536u : 16384u);
      if (size && *size > limit) {
        respond(api.bundle_http_error("INVALID_ARGUMENT"), false, message.version());
        return;
      }
      parser->body_limit(limit);
    }
    if (parser->is_done()) {
      request(parser->release());
      return;
    }
    http::async_read(stream, input, *parser,
      [self = shared_from_this()](Error error, std::size_t) {
        if (!error) {
          self->request(self->parser->release());
        }
      });
  }

  void request(Request message)
  {
    const bool media = message.target() == "/api/v1/media";
    const bool map = message.target() == "/api/v1/map/stream";
    if (ws::is_upgrade(message) && (message.target() == "/api/v1/events" || media || map)) {
      if (input.size() == 0) {
        std::make_shared<Wss>(std::move(stream), std::move(slot), api, workers, media, map)->start(std::move(message));
      }
      return;
    }
    auto executor = stream.get_executor();
    net::post(workers, [self = shared_from_this(), executor, message = std::move(message)] {
        const auto method = message.method_string();
        const auto auth = message[http::field::authorization];
        const auto etag = message[http::field::if_none_match];
        auto response = self->api.http(std::string_view(method.data(), method.size()),
          std::string(message.target()), std::string_view(auth.data(), auth.size()), message.body(),
          std::string_view(etag.data(),etag.size()));
        net::post(executor,
          [self, response = std::move(response),
          keep = message.keep_alive() && !self->transfer_slot, version = message.version()]() mutable {
            self->respond(std::move(response), keep, version);
          });
      });
  }

  void respond(Reply reply, bool keep, unsigned version)
  {
    response.emplace(static_cast<http::status>(reply.status), version);
    response->set(http::field::content_type, reply.binary ? "application/octet-stream" : "application/json");
    response->set(http::field::cache_control, "no-store");
    response->set(http::field::server, "zkxs-vehicle-gateway");
    if (!reply.etag.empty()) {
      response->set(http::field::etag, reply.etag);
    }
    if (reply.status == 401) {
      response->set(http::field::www_authenticate, "Bearer");
    }
    response->keep_alive(keep);
    if (reply.status != 204 && reply.status != 304) {
      response->body() = reply.binary ? std::move(*reply.binary) : reply.body.dump();
    }
    response->prepare_payload();
    beast::get_lowest_layer(stream).expires_after(transfer_slot ? 60s : 4s);
    http::async_write(stream, *response, [self = shared_from_this(), keep](Error error, std::size_t) {
        if (error) {
          return;
        }
        if (keep) {
          self->read();
        } else {
          beast::get_lowest_layer(self->stream).expires_after(2s);
          self->stream.async_shutdown([self](Error) {});
        }
      });
  }

  Tls stream;
  net::thread_pool & workers;
  std::unique_ptr<Admission> slot;
  std::atomic_uint & transfers;
  std::unique_ptr<Admission> transfer_slot;
  Api & api;
  beast::flat_buffer input{32768};
  std::optional<http::request_parser<http::string_body>> parser;
  std::optional<Response> response;
};
}

struct Server::Impl
{
  Impl(Api & api, const std::vector<std::string> & addresses, std::uint16_t port,
    const std::filesystem::path & directory, const std::vector<std::string> & interfaces,
    bool automatic, bool publish_discovery)
  : api(api), port(port), interfaces(interfaces), automatic(automatic), timer(io),
    rescan(io), monitor(io), discovery(io), workers(4)
  {
    if (!automatic && (addresses.empty() || addresses.size() > 8)) {
      throw std::invalid_argument("Configure one to eight gateway bind addresses");
    }
    const auto key = directory / "private-key.pem";
    check_private_file(key);
    tls.use_certificate_chain_file((directory / "certificate.pem").string());
    tls.use_private_key_file(key.string(), ssl::context::pem);
    if (!SSL_CTX_set_min_proto_version(tls.native_handle(), TLS1_2_VERSION) ||
      !SSL_CTX_check_private_key(tls.native_handle()))
    {
      throw std::runtime_error("Invalid gateway TLS configuration");
    }
    for (const auto & value : automatic ? std::vector<std::string>{"127.0.0.1"} : addresses) {
      const auto address = net::ip::make_address(value);
      if (address.is_unspecified() || address.is_multicast()) {
        throw std::invalid_argument("Configure a specific unicast bind address");
      }
      listen(address);
    }
    if (publish_discovery) {
      start_discovery(directory / "discovery.sock");
    }
    if (automatic || publish_discovery) {
      refresh_addresses();
      if (const int descriptor = open_address_monitor(); descriptor >= 0) {
        monitor.assign(descriptor);
        watch_addresses();
      } else {
        std::cerr << "Gateway netlink unavailable; checking addresses periodically\n";
      }
      retry_addresses();
    }
    tick();
    thread = std::thread([this] {io.run();});
  }

  ~Impl()
  {
    io.stop();
    thread.join();
    workers.join();
    if (!discovery_path.empty()) {
      std::error_code ignored;
      std::filesystem::remove(discovery_path, ignored);
    }
  }

  void listen(const net::ip::address & address)
  {
    if (listeners.contains(address)) {
      return;
    }
    const tcp::endpoint endpoint(address, port);
    auto listener = std::make_shared<tcp::acceptor>(io);
    listener->open(endpoint.protocol());
    listener->set_option(tcp::acceptor::reuse_address(true));
    listener->bind(endpoint);
    listener->listen(32);
    listeners.emplace(address, listener);
    accept(listener);
  }

  void accept(const std::shared_ptr<tcp::acceptor> & listener)
  {
    listener->async_accept([this, listener](Error error, tcp::socket socket) {
        if (!error && connections.load() < 24) {
          std::make_shared<Https>(std::move(socket), tls, workers,
            std::make_unique<Admission>(connections), transfers, api)->start();
        }
        if (listener->is_open()) {
          accept(listener);
        }
      });
  }

  void refresh_addresses()
  {
    try {
      const auto local = ready_ipv4(automatic ? interfaces : std::vector<std::string>{}, automatic);
      if (automatic) {
        std::set<net::ip::address> wanted{net::ip::address_v4::loopback()};
        for (const auto & entry : local) {
          wanted.insert(net::ip::make_address(entry.address));
        }
        for (auto it = listeners.begin(); it != listeners.end();) {
          if (wanted.contains(it->first)) {
            ++it;
          } else {
            Error ignored;
            it->second->close(ignored);
            it = listeners.erase(it);
          }
        }
        for (const auto & address : wanted) {
          try {
            listen(address);
            blocked.erase(address);
          } catch (const boost::system::system_error & error) {
            if (blocked.insert(address).second) {
              std::cerr << "Gateway address " << address << " unavailable: " << error.what() << '\n';
            }
          }
        }
        std::erase_if(blocked, [&](const auto & address) {return !wanted.contains(address);});
      }
      discovery_addresses = nlohmann::json::array();
      for (const auto & entry : local) {
        if (listeners.contains(net::ip::make_address(entry.address))) {
          discovery_addresses.push_back({{"interface", entry.index}, {"address", entry.address}});
        }
      }
    } catch (const std::exception & error) {
      discovery_addresses = nlohmann::json::array();
      std::cerr << "Gateway address enumeration failed: " << error.what() << '\n';
    }
  }

  void watch_addresses()
  {
    monitor.async_wait(net::posix::stream_descriptor::wait_read, [this](Error error) {
        if (error) {
          return;
        }
        // Treat notifications as invalidation; a fresh dump also handles dropped messages.
        char packet[8192];
        for (unsigned n = 0; n < 64; ++n) {
          if (recv(monitor.native_handle(), packet, sizeof(packet), MSG_DONTWAIT) <= 0) {
            break;
          }
        }
        refresh_addresses();
        watch_addresses();
      });
  }

  void retry_addresses()
  {
    // Repair missed notifications and retry an address that was busy at the last event.
    rescan.expires_after(2s);
    rescan.async_wait([this](Error error) {
        if (!error) {
          refresh_addresses();
          retry_addresses();
        }
      });
  }

  void start_discovery(const std::filesystem::path & path)
  {
    try {
      const Local::endpoint endpoint(path.string());
      if (std::filesystem::is_socket(std::filesystem::symlink_status(path))) {
        Local::socket probe(io);
        Error error;
        probe.connect(endpoint, error);
        if (error == net::error::connection_refused) {
          std::filesystem::remove(path);
        }
      }
      discovery.open();
      discovery.bind(endpoint);
      discovery_path = path;
      discovery.listen(4);
      serve_discovery();
    } catch (const std::exception & error) {
      std::cerr << "Gateway discovery status unavailable: " << error.what() << '\n';
    }
  }

  void serve_discovery()
  {
    discovery.async_accept([this](Error error, Local::socket socket) {
        if (!error) {
          auto connection = std::make_shared<Local::socket>(std::move(socket));
          auto reply = std::make_shared<std::string>(
            nlohmann::json{{"port", port}, {"addresses", discovery_addresses}}.dump() + "\n");
          net::async_write(*connection, net::buffer(*reply),
            [connection, reply](Error, std::size_t) {});
          serve_discovery();
        }
      });
  }

  void tick()
  {
    timer.expires_after(40ms);
    timer.async_wait([this](Error error) {
        if (!error) {
          api.tick();
          tick();
        }
      });
  }

  Api & api;
  std::uint16_t port;
  std::vector<std::string> interfaces;
  bool automatic;
  std::atomic_uint connections{};
  std::atomic_uint transfers{};
  ssl::context tls{ssl::context::tls_server};
  net::io_context io{1};
  Timer timer;
  Timer rescan;
  net::posix::stream_descriptor monitor;
  Local::acceptor discovery;
  std::filesystem::path discovery_path;
  nlohmann::json discovery_addresses = nlohmann::json::array();
  net::thread_pool workers;
  std::map<net::ip::address, std::shared_ptr<tcp::acceptor>> listeners;
  std::set<net::ip::address> blocked;
  std::thread thread;
};

Server::Server(Api & api, const std::vector<std::string> & addresses, std::uint16_t port,
  const std::filesystem::path & directory, const std::vector<std::string> & interfaces,
  bool automatic, bool publish_discovery)
: impl_(std::make_unique<Impl>(api, addresses, port, directory, interfaces, automatic,
    publish_discovery)) {}

Server::~Server() = default;
}

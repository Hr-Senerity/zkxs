#include "zkxs_vehicle_gateway/server.hpp"

#include <atomic>
#include <chrono>
#include <deque>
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

#include "zkxs_vehicle_gateway/api.hpp"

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
  Wss(Tls stream, std::unique_ptr<Admission> slot, Api & api)
  : socket(std::move(stream)), timer(socket.get_executor()), slot(std::move(slot)), api(api) {}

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
          auto reply = self->api.open(self->cursor, data);
          self->authenticated = reply.value("type", "") == "ready";
          self->finish = !self->authenticated;
          self->enqueue(std::move(reply));
          self->pong_at = std::chrono::steady_clock::now();
        } else if (data.is_object() && data.contains("type") && data.at("type") == "pong") {
          self->pong_at = std::chrono::steady_clock::now();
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
    timer.expires_after(80ms);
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
        enqueue({{"type", "heartbeat"}, {"vehicle_id", api.vehicle_id},
          {"server_at", api.server_time()}});
      }
      if (queue.size() <= 32) {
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

  void enqueue(Json event)
  {
    if (closed) {
      return;
    }
    if (queue.size() >= 70) {
      abort();
      return;
    }
    queue.push_back(event.dump());
    if (!writing) {
      write();
    }
  }

  void write()
  {
    writing = true;
    write_at = std::chrono::steady_clock::now();
    socket.async_write(net::buffer(queue.front()),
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
  std::deque<std::string> queue;
  std::chrono::steady_clock::time_point pong_at, next_heartbeat, write_at;
  bool writing{}, authenticated{}, finish{}, closed{};
};

struct Https : std::enable_shared_from_this<Https>
{
  Https(tcp::socket socket, ssl::context & tls, net::thread_pool & workers,
    std::unique_ptr<Admission> slot, Api & api)
  : stream(std::move(socket), tls), workers(workers), slot(std::move(slot)), api(api) {}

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
    parser->body_limit(16384);
    parser->header_limit(8192);
    http::async_read(stream, input, *parser,
      [self = shared_from_this()](Error error, std::size_t) {
        if (!error) {
          self->request(self->parser->release());
        }
      });
  }

  void request(Request message)
  {
    if (ws::is_upgrade(message) && message.target() == "/api/v1/events") {
      if (input.size() == 0) {
        std::make_shared<Wss>(std::move(stream), std::move(slot), api)->start(std::move(message));
      }
      return;
    }
    auto executor = stream.get_executor();
    net::post(workers, [self = shared_from_this(), executor, message = std::move(message)] {
        const auto method = message.method_string();
        const auto auth = message[http::field::authorization];
        auto response = self->api.http(std::string_view(method.data(), method.size()),
          std::string(message.target()), std::string_view(auth.data(), auth.size()), message.body());
        net::post(executor,
          [self, status = response.status, body = std::move(response.body),
          keep = message.keep_alive(), version = message.version()]() mutable {
            self->respond(status, std::move(body), keep, version);
          });
      });
  }

  void respond(unsigned status, Json body, bool keep, unsigned version)
  {
    response.emplace(static_cast<http::status>(status), version);
    response->set(http::field::content_type, "application/json");
    response->set(http::field::cache_control, "no-store");
    response->set(http::field::server, "zkxs-vehicle-gateway");
    if (status == 401) {
      response->set(http::field::www_authenticate, "Bearer");
    }
    response->keep_alive(keep);
    response->body() = body.dump();
    response->prepare_payload();
    beast::get_lowest_layer(stream).expires_after(4s);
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
  Api & api;
  beast::flat_buffer input{32768};
  std::optional<http::request_parser<http::string_body>> parser;
  std::optional<Response> response;
};
}

struct Server::Impl
{
  Impl(Api & api, const std::vector<std::string> & addresses, std::uint16_t port,
    const std::filesystem::path & directory)
  : api(api), timer(io), workers(4)
  {
    if (addresses.empty() || addresses.size() > 8) {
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
    for (const auto & address_string : addresses) {
      const auto address = net::ip::make_address(address_string);
      if (address.is_unspecified() || address.is_multicast()) {
        throw std::invalid_argument("Configure a specific unicast bind address");
      }
      const tcp::endpoint endpoint(address, port);
      auto listener = std::make_unique<tcp::acceptor>(io);
      listener->open(endpoint.protocol());
      listener->set_option(tcp::acceptor::reuse_address(true));
      listener->bind(endpoint);
      listener->listen(32);
      listeners.push_back(std::move(listener));
    }
    for (const auto & listener : listeners) {
      accept(*listener);
    }
    tick();
    thread = std::thread([this] {io.run();});
  }

  ~Impl()
  {
    io.stop();
    thread.join();
    workers.join();
  }

  void accept(tcp::acceptor & listener)
  {
    listener.async_accept([this, &listener](Error error, tcp::socket socket) {
        if (!error && connections.load() < 24) {
          std::make_shared<Https>(std::move(socket), tls, workers,
            std::make_unique<Admission>(connections), api)->start();
        }
        if (listener.is_open()) {
          accept(listener);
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
  std::atomic_uint connections{};
  ssl::context tls{ssl::context::tls_server};
  net::io_context io{1};
  Timer timer;
  net::thread_pool workers;
  std::vector<std::unique_ptr<tcp::acceptor>> listeners;
  std::thread thread;
};

Server::Server(Api & api, const std::vector<std::string> & addresses, std::uint16_t port,
  const std::filesystem::path & directory)
: impl_(std::make_unique<Impl>(api, addresses, port, directory)) {}

Server::~Server() = default;
}
